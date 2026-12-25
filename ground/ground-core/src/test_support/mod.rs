//! A fake telescope for unit tests: accepts one session's TCP connection and answers its
//! requests the way the test tells it to.

pub mod geometry;
pub mod relay;

use crate::session::{
    LiveViewBind, LogBind, Session, SessionConfig, SessionError, SessionState, TelemetryBind,
};
use starfinder_proto::{
    Accepted, Axis, AxisState, Config, ConfigGetReply, FaultReason, GpsFix, HelloReply, ImuState,
    LogLine, ManualMove, Message, Mode, RejectReason, Rejected, Request, Response, Telemetry,
    Vec3 as ProtoVec3, fault_reason, manual_move, request, response,
};
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::time::timeout;

/// The commands a queued stop sends after a redial, in order: the session's stop for
/// az/el, then the focus stop.
pub fn queued_stop_commands() -> Vec<request::Command> {
    vec![
        request::Command::TrajectoryAbort(starfinder_proto::TrajectoryAbort {}),
        request::Command::ManualMove(ManualMove {
            r#move: Some(manual_move::Move::Stop(manual_move::Stop {})),
        }),
        request::Command::Focus(starfinder_proto::Focus {
            r#move: Some(starfinder_proto::focus::Move::JogDeg(0.0)),
        }),
    ]
}

pub const FIRMWARE: &str = "test-fw";

pub fn test_config(telescope: SocketAddr) -> SessionConfig {
    SessionConfig {
        telescope,
        telemetry: TelemetryBind::Addr("127.0.0.1:0".parse().unwrap()),
        logs: local_logs(),
        live_view: local_live_view(),
        idle_ping: Duration::from_millis(100),
        request_timeout: Duration::from_millis(300),
        reconnect_period: Duration::from_millis(50),
    }
}

/// A log socket of its own on loopback, for tests that do not look at logs.
pub fn local_logs() -> LogBind {
    LogBind::Addr("127.0.0.1:0".parse().unwrap())
}

/// A live-view socket of its own on loopback, for tests that do not look at live view.
pub fn local_live_view() -> LiveViewBind {
    LiveViewBind::Addr("127.0.0.1:0".parse().unwrap())
}

/// The fake telescope's side of one connection.
pub struct Fake {
    pub stream: TcpStream,
    /// The `telescope_time_us` of the last reply.
    pub clock_us: u64,
    /// The clock at `booted`: the stamps run on from here in real time.
    boot_clock_us: u64,
    booted: Instant,
    /// When set, `ConfigGet` is answered with this on the way, like a Ping.
    pub config_reply: Option<Config>,
}

/// The fake's clock at boot.
const BOOT_CLOCK_US: u64 = 1_000_000;

impl Fake {
    pub async fn read_request(&mut self) -> Option<Request> {
        let mut length_bytes = Vec::new();
        loop {
            let byte = self.stream.read_u8().await.ok()?;
            length_bytes.push(byte);
            if byte & 0x80 == 0 {
                break;
            }
        }
        let length = prost::encoding::decode_varint(&mut length_bytes.as_slice()).unwrap();
        let mut body = vec![0; length as usize];
        self.stream.read_exact(&mut body).await.ok()?;
        Some(Request::decode(body.as_slice()).unwrap())
    }

    /// Stamps the reply with the real time since boot, like a telescope whose clock runs
    /// at the laptop's rate, so time sync estimates it to within a round trip. Stamps
    /// strictly increase, by 1 µs at least: a larger floor would run the clock ahead of
    /// real time when replies come quickly. A test may set `clock_us` ahead to pick the
    /// next stamp (`clock_us + 1`).
    pub async fn reply(&mut self, result: response::Result) {
        let since_boot = u64::try_from(self.booted.elapsed().as_micros()).unwrap();
        self.clock_us = (self.clock_us + 1).max(self.boot_clock_us + since_boot);
        let response = Response {
            telescope_time_us: self.clock_us,
            result: Some(result),
        };
        self.stream
            .write_all(&response.encode_length_delimited_to_vec())
            .await
            .unwrap();
    }

    pub async fn accept(&mut self) {
        self.reply(response::Result::Accepted(Accepted {})).await;
    }

    pub async fn reject(&mut self, reason: RejectReason) {
        self.reply(response::Result::Rejected(Rejected {
            reason: reason as i32,
            detail: String::new(),
        }))
        .await;
    }

    /// The next request that is not an idle Ping (nor a `ConfigGet` while `config_reply` is
    /// set); those are answered on the way. `None`
    /// once the session has closed the connection.
    pub async fn try_next_command(&mut self) -> Option<request::Command> {
        loop {
            let command = self.read_request().await?.command.unwrap();
            match (&command, &self.config_reply) {
                (request::Command::Ping(_), _) => self.accept().await,
                (request::Command::ConfigGet(_), Some(config)) => {
                    let config = Some(*config);
                    self.reply(response::Result::ConfigGet(ConfigGetReply { config }))
                        .await;
                }
                _ => return Some(command),
            }
        }
    }

    /// The next request that is not an idle Ping; Pings are answered on the way.
    pub async fn next_command(&mut self) -> request::Command {
        self.try_next_command().await.unwrap()
    }

    /// Answers Pings for `within` and fails if any other request arrives.
    pub async fn expect_no_command(&mut self, within: Duration) {
        if let Ok(command) = timeout(within, self.try_next_command()).await {
            panic!("the fake telescope received {command:?}");
        }
    }
}

/// Connects a session to a fake telescope that answers Hello with `version`.
pub async fn connect_fake(
    config: impl FnOnce(SocketAddr) -> SessionConfig,
    version: u32,
) -> (Result<Session, SessionError>, Fake, Request) {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let config = config(listener.local_addr().unwrap());
    let (session, (fake, hello)) =
        tokio::join!(Session::connect(config), accept_fake(&listener, version));
    (session, fake, hello)
}

/// Accepts the next connection on `listener` as a fake telescope that answers Hello
/// with `version`; for tests where something else calls `Session::connect`.
pub async fn accept_fake(listener: &TcpListener, version: u32) -> (Fake, Request) {
    accept_fake_at(listener, version, BOOT_CLOCK_US).await
}

/// [`accept_fake`] with the fake's clock starting at `clock_us`, so a test can pick how far
/// the clock moved while the link was down.
pub async fn accept_fake_at(
    listener: &TcpListener,
    version: u32,
    clock_us: u64,
) -> (Fake, Request) {
    let (stream, _) = listener.accept().await.unwrap();
    let mut fake = Fake {
        stream,
        clock_us,
        boot_clock_us: clock_us,
        booted: Instant::now(),
        config_reply: None,
    };
    let hello = fake.read_request().await.unwrap();
    fake.reply(response::Result::Hello(HelloReply {
        protocol_version: version,
        firmware_version: FIRMWARE.into(),
    }))
    .await;
    (fake, hello)
}

pub async fn connected() -> (Session, Fake) {
    let (session, fake, _) = connect_fake(test_config, 1).await;
    (session.unwrap(), fake)
}

pub async fn wait_state(
    session: &Session,
    within: Duration,
    f: impl FnMut(&SessionState) -> bool,
) -> SessionState {
    let mut state = session.state();
    let result = timeout(within, state.wait_for(f)).await;
    match result {
        Ok(Ok(state)) => state.clone(),
        _ => panic!("state never matched; last: {:?}", *session.state().borrow()),
    }
}

/// Sends `telemetry` to the session's telemetry socket from the telescope's address.
pub async fn send_telemetry(session: &Session, telemetry: Telemetry) {
    send_telemetry_to(session.telemetry_addr().port(), telemetry).await;
}

/// Sends `telemetry` to `127.0.0.1:port` from the telescope's address.
pub async fn send_telemetry_to(port: u16, telemetry: Telemetry) {
    let to = SocketAddr::from(([127, 0, 0, 1], port));
    let socket = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
    socket
        .send_to(&telemetry.encode_to_vec(), to)
        .await
        .unwrap();
}

/// Sends `line` to `127.0.0.1:port` from the address `source` (another loopback address
/// stands for another host).
pub async fn send_log_to(port: u16, source: &str, line: LogLine) {
    let to = SocketAddr::from(([127, 0, 0, 1], port));
    let socket = tokio::net::UdpSocket::bind((source, 0)).await.unwrap();
    socket.send_to(&line.encode_to_vec(), to).await.unwrap();
}

/// How often the fake mount publishes telemetry.
const MOUNT_TICK: Duration = Duration::from_millis(5);

/// Mount time simulated per telemetry tick: a manual rate moves the fake's axis this many
/// seconds' worth per tick, so a 39 s spin at 10°/s takes well under a second of test time.
const MOUNT_TICK_SIM_S: f64 = 0.5;

/// Ticks between an accepted manual stop and Hold, with the azimuth output still on.
const MOUNT_STOP_TICKS: u32 = 3;

/// What the fake mount is doing and what its telemetry shows; tests may change it at any time.
pub struct MountState {
    pub mode: Mode,
    /// Set with `Mode::Fault`.
    pub fault: Option<FaultReason>,
    /// Reported azimuth axis angle; it is also the true one (no encoder offset).
    pub az_deg: f64,
    /// Reported elevation axis angle.
    pub el_deg: f64,
    /// True base-frame elevation minus the reported elevation axis angle.
    pub el_offset_deg: f64,
    /// The manual azimuth rate being run, in degrees per (simulated) second.
    pub rate_az_dps: f64,
    pub base: geometry::Base,
    /// Hard-iron bias added to every magnetometer reading, tube frame, µT.
    pub bias_ut: geometry::Vec3,
    /// Noise source and per-component sigmas for accel (g) and mag (µT); `None`: noise-free.
    pub noise: Option<(geometry::Gaussian, f64, f64)>,
    pub gps: Option<GpsFix>,
    pub epochs: (u32, u32),
    /// An azimuth output that stays on in Hold (a hold-band correction that never ends).
    pub hold_az_output_us: Option<u32>,
    /// Magnitude of a magnetometer x offset that alternates sign every sample in Hold.
    pub hold_mag_jitter_ut: f64,
    /// Enter Fault once a manual move has turned the azimuth this far.
    pub fault_after_turn_deg: Option<f64>,
    /// Turn the azimuth output on for one tick after this many ticks in Hold (once).
    pub hold_pulse_after_ticks: Option<u32>,
    /// When that pulse was sent.
    pub hold_pulse_at: Option<Instant>,
    hold_ticks: u32,
    turned_deg: f64,
    stopping_ticks: u32,
    jitter_sign: f64,
}

impl MountState {
    /// In Hold at azimuth 0 and elevation axis 30, with a GPS fix, noise-free.
    pub fn new(base: geometry::Base, bias_ut: geometry::Vec3, gps: Option<GpsFix>) -> Self {
        Self {
            mode: Mode::Hold,
            fault: None,
            az_deg: 0.0,
            el_deg: 30.0,
            el_offset_deg: 0.0,
            rate_az_dps: 0.0,
            base,
            bias_ut,
            noise: None,
            gps,
            epochs: (1, 1),
            hold_az_output_us: None,
            hold_mag_jitter_ut: 0.0,
            fault_after_turn_deg: None,
            hold_pulse_after_ticks: None,
            hold_pulse_at: None,
            hold_ticks: 0,
            turned_deg: 0.0,
            stopping_ticks: 0,
            jitter_sign: 1.0,
        }
    }

    fn az_output_us(&self) -> Option<u32> {
        match self.mode {
            Mode::Manual if self.rate_az_dps != 0.0 || self.stopping_ticks > 0 => Some(1600),
            Mode::Hold => self.hold_az_output_us,
            _ => None,
        }
    }

    /// Advances one tick and gives the telemetry for it.
    fn tick(&mut self, telescope_time_us: u64) -> Telemetry {
        if self.mode == Mode::Manual {
            let step = self.rate_az_dps * MOUNT_TICK_SIM_S;
            self.az_deg += step;
            self.turned_deg += step.abs();
            if self.stopping_ticks > 0 {
                self.stopping_ticks -= 1;
                if self.stopping_ticks == 0 {
                    self.mode = Mode::Hold;
                }
            }
            if self
                .fault_after_turn_deg
                .is_some_and(|limit| self.turned_deg >= limit)
            {
                self.mode = Mode::Fault;
                self.rate_az_dps = 0.0;
                self.fault = Some(FaultReason {
                    kind: fault_reason::Kind::FeedbackLost as i32,
                    axis: Axis::Az as i32,
                });
            }
        }
        let pulse = self.mode == Mode::Hold
            && self.hold_pulse_at.is_none()
            && self.hold_pulse_after_ticks == Some(self.hold_ticks);
        if pulse {
            self.hold_pulse_at = Some(Instant::now());
        }
        self.hold_ticks = if self.mode == Mode::Hold {
            self.hold_ticks + 1
        } else {
            0
        };
        let truth = geometry::truth(&self.base, self.az_deg, self.el_deg + self.el_offset_deg);
        let mut accel = truth.accel_g;
        let mut mag = [
            truth.mag_ut[0] + self.bias_ut[0],
            truth.mag_ut[1] + self.bias_ut[1],
            truth.mag_ut[2] + self.bias_ut[2],
        ];
        if let Some((g, accel_sigma, mag_sigma)) = &mut self.noise {
            accel = g.perturb(accel, *accel_sigma);
            mag = g.perturb(mag, *mag_sigma);
        }
        if self.mode == Mode::Hold {
            mag[0] += self.jitter_sign * self.hold_mag_jitter_ut;
            self.jitter_sign = -self.jitter_sign;
        }
        let vec3 = |v: geometry::Vec3| ProtoVec3 {
            x: v[0] as f32,
            y: v[1] as f32,
            z: v[2] as f32,
        };
        Telemetry {
            telescope_time_us,
            mode: self.mode as i32,
            fault: self.fault,
            az: Some(AxisState {
                angle_deg: self.az_deg as f32,
                epoch: self.epochs.0,
                output_pulse_us: self.az_output_us().or(pulse.then_some(1500)),
                feedback_ok: true,
                ..Default::default()
            }),
            el: Some(AxisState {
                angle_deg: self.el_deg as f32,
                epoch: self.epochs.1,
                feedback_ok: true,
                ..Default::default()
            }),
            focus: Some(AxisState {
                feedback_ok: true,
                ..Default::default()
            }),
            gps: self.gps,
            imu: Some(ImuState {
                mag_ut: Some(vec3(mag)),
                accel_g: Some(vec3(accel)),
                tube_elevation_deg: 0.0,
                plausible: true,
            }),
            ..Default::default()
        }
    }

    /// Answers one command the way the telescope's manual control would.
    fn command(&mut self, command: &request::Command) -> response::Result {
        let accepted = response::Result::Accepted(Accepted {});
        let request::Command::ManualMove(ManualMove { r#move: Some(m) }) = command else {
            return accepted;
        };
        if self.mode == Mode::Fault {
            return response::Result::Rejected(Rejected {
                reason: RejectReason::WrongMode as i32,
                detail: String::new(),
            });
        }
        match m {
            manual_move::Move::Rate(rate) => {
                self.mode = Mode::Manual;
                self.rate_az_dps = f64::from(rate.az_deg_s);
                self.stopping_ticks = 0;
            }
            manual_move::Move::Stop(_) => {
                self.rate_az_dps = 0.0;
                if self.mode == Mode::Manual {
                    self.stopping_ticks = MOUNT_STOP_TICKS;
                }
            }
            manual_move::Move::GoTo(_) => {}
        }
        accepted
    }
}

/// A fake telescope with a mount: answers every request (logging all but Pings), runs manual
/// azimuth rates on a sped-up clock, and publishes telemetry with IMU vectors from `geometry`.
pub struct FakeMount {
    pub state: Arc<Mutex<MountState>>,
    log: Arc<Mutex<Vec<request::Command>>>,
    tasks: Vec<tokio::task::JoinHandle<()>>,
}

impl FakeMount {
    /// Takes over `fake`'s connection and publishes telemetry to `session`.
    pub fn start(fake: Fake, session: &Session, state: MountState) -> Self {
        let state = Arc::new(Mutex::new(state));
        let log = Arc::new(Mutex::new(Vec::new()));
        let commands = {
            let (state, log) = (state.clone(), log.clone());
            let mut fake = fake;
            tokio::spawn(async move {
                while let Some(request) = fake.read_request().await {
                    let command = request.command.unwrap();
                    let result = if matches!(command, request::Command::Ping(_)) {
                        response::Result::Accepted(Accepted {})
                    } else {
                        let result = state.lock().unwrap().command(&command);
                        log.lock().unwrap().push(command);
                        result
                    };
                    fake.reply(result).await;
                }
            })
        };
        let telemetry = {
            let state = state.clone();
            let to = SocketAddr::from(([127, 0, 0, 1], session.telemetry_addr().port()));
            tokio::spawn(async move {
                let socket = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
                let booted = Instant::now();
                let mut interval = tokio::time::interval(MOUNT_TICK);
                let mut last_us = 0;
                loop {
                    interval.tick().await;
                    let since_boot = u64::try_from(booted.elapsed().as_micros()).unwrap();
                    last_us = (last_us + 1).max(BOOT_CLOCK_US + since_boot);
                    let telemetry = state.lock().unwrap().tick(last_us);
                    let _ = socket.send_to(&telemetry.encode_to_vec(), to).await;
                }
            })
        };
        Self {
            state,
            log,
            tasks: vec![commands, telemetry],
        }
    }

    /// Every request received but Pings, in order.
    pub fn commands(&self) -> Vec<request::Command> {
        self.log.lock().unwrap().clone()
    }

    /// Waits until the commands received satisfy `f`; fails after `within`.
    pub async fn wait_commands(
        &self,
        within: Duration,
        mut f: impl FnMut(&[request::Command]) -> bool,
    ) -> Vec<request::Command> {
        let deadline = Instant::now() + within;
        loop {
            let commands = self.commands();
            if f(&commands) {
                return commands;
            }
            assert!(
                Instant::now() < deadline,
                "commands never matched; got {commands:?}"
            );
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }
}

impl Drop for FakeMount {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
    }
}

/// An ESP app image with valid headers for the OTA client: image magic `0xE9`, the app
/// descriptor magic at offset 32, `version` at 48 and project name `telescope` at 80.
/// `len` is the total size (at least 288 bytes); the rest is a repeating byte pattern.
pub fn synthetic_image(version: &str, len: usize) -> Vec<u8> {
    assert!(len >= 288, "an app image is at least 288 bytes");
    let mut bytes: Vec<u8> = (0..len).map(|i| (i % 251) as u8).collect();
    bytes[0] = 0xE9;
    bytes[32..36].copy_from_slice(&0xABCD_5432u32.to_le_bytes());
    for (at, text) in [(48, version), (80, "telescope")] {
        bytes[at..at + 32].fill(0);
        bytes[at..at + text.len()].copy_from_slice(text.as_bytes());
    }
    bytes
}
