//! A fake telescope for unit tests: accepts one session's TCP connection and answers its
//! requests the way the test tells it to.

pub mod geometry;

use crate::session::{Session, SessionConfig, SessionError, SessionState, TelemetryBind};
use starfinder_proto::{
    Accepted, HelloReply, Message, RejectReason, Rejected, Request, Response, Telemetry, request,
    response,
};
use std::net::SocketAddr;
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::time::timeout;

pub const FIRMWARE: &str = "test-fw";

pub fn test_config(telescope: SocketAddr) -> SessionConfig {
    SessionConfig {
        telescope,
        telemetry: TelemetryBind::Addr("127.0.0.1:0".parse().unwrap()),
        idle_ping: Duration::from_millis(100),
        request_timeout: Duration::from_millis(300),
    }
}

/// The fake telescope's side of one connection.
pub struct Fake {
    pub stream: TcpStream,
    /// The `telescope_time_us` of the last reply.
    pub clock_us: u64,
    booted: Instant,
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
        self.clock_us = (self.clock_us + 1).max(BOOT_CLOCK_US + since_boot);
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

    /// The next request that is not an idle Ping; Pings are answered on the way. `None`
    /// once the session has closed the connection.
    pub async fn try_next_command(&mut self) -> Option<request::Command> {
        loop {
            let command = self.read_request().await?.command.unwrap();
            if matches!(command, request::Command::Ping(_)) {
                self.accept().await;
            } else {
                return Some(command);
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
    let (stream, _) = listener.accept().await.unwrap();
    let mut fake = Fake {
        stream,
        clock_us: BOOT_CLOCK_US,
        booted: Instant::now(),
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
