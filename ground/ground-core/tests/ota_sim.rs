//! End-to-end checks of over-the-air updates against `telescope-sim`, which re-executes
//! itself to reboot into the "new" image.

mod common;

use common::{SimProcess, wait_for};
use ground_core::config_fields::{Value, partial_config};
use ground_core::ota::{FirmwareImage, OtaProgress, update};
use ground_core::session::{Session, SessionConfig, SessionError, SessionState, TelemetryBind};
use ground_core::test_support::{local_live_view, local_logs, synthetic_image};
use ground_core::time_sync::REBOOT_TOLERANCE;
use ground_core::tracker::path::{AxisTarget, Sweep};
use ground_core::tracker::plan::TrackerConfig;
use starfinder_proto::{
    Config, ConfigGet, ConfigSave, ConfigSet, Mode, OtaBegin, OtaFailure, RejectReason, Telemetry,
    request, response,
};
use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::io::AsyncWriteExt;
use tokio::net::TcpStream;
use tokio::sync::{broadcast, watch};

/// The simulator's largest accepted image: the ESP32 OTA slot size.
const SLOT_BYTES: u32 = 0x1A_9000;
/// The telescope's OTA inactivity timeout.
const INACTIVITY_TIMEOUT: Duration = Duration::from_secs(5);

async fn start() -> (SimProcess, Session) {
    let (sim, telemetry) = SimProcess::start();
    let session = Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim");
    wait_for(
        &mut session.state(),
        Duration::from_secs(2),
        in_mode(Mode::Hold),
    )
    .await;
    (sim, session)
}

fn latest(state: &SessionState) -> Option<&Telemetry> {
    state.telemetry.as_ref().map(|t| &t.message)
}

fn in_mode(mode: Mode) -> impl Fn(&SessionState) -> bool {
    move |s| latest(s).is_some_and(|t| t.mode() == mode)
}

fn last_failure(state: &SessionState) -> Option<OtaFailure> {
    latest(state)
        .and_then(|t| t.system.as_ref())
        .map(|s| s.last_ota_failure())
}

/// A synthetic image that claims the version the simulator runs: the simulator keeps its own
/// build version across its re-exec, so only that version reads as a successful update.
fn image_for(session: &Session, len: usize) -> FirmwareImage {
    let version = session.state().borrow().hello.firmware_version.clone();
    assert!(!version.is_empty(), "the simulator reported no version");
    FirmwareImage::parse(PathBuf::from("sim.bin"), synthetic_image(&version, len)).unwrap()
}

/// Waits until the simulator has run longer than the session's reboot tolerance. The session
/// tells a reboot from the telescope clock falling short of the laptop's advance across the
/// drop by more than `REBOOT_TOLERANCE`; a boot younger than that when it drops can come back
/// with a clock that is still ahead, and the reconnect would not read as a reboot. A real
/// telescope is never updated that soon after it boots.
async fn wait_past_reboot_tolerance(session: &Session) {
    let uptime_us = (REBOOT_TOLERANCE + Duration::from_secs(1)).as_micros() as u64;
    wait_for(&mut session.state(), Duration::from_secs(5), |s| {
        latest(s).is_some_and(|t| t.telescope_time_us > uptime_us)
    })
    .await;
}

/// Sends `OtaBegin` itself, past `update`'s checks; the reply's OTA port on success.
async fn ota_begin(
    session: &Session,
    size_bytes: u32,
    sha256: [u8; 32],
) -> Result<u16, SessionError> {
    let response = session
        .request(request::Command::OtaBegin(OtaBegin {
            size_bytes,
            sha256: sha256.to_vec(),
        }))
        .await?;
    match response.result {
        Some(response::Result::OtaBegin(reply)) => Ok(u16::try_from(reply.port).unwrap()),
        other => panic!("not an OtaBeginReply: {other:?}"),
    }
}

async fn open_ota(sim: &SimProcess, port: u16) -> TcpStream {
    TcpStream::connect(SocketAddr::new(sim.command.ip(), port))
        .await
        .expect("connect to the OTA port")
}

/// Waits for telemetry in Hold that names `failure`.
async fn wait_failure(session: &Session, timeout: Duration, failure: OtaFailure) {
    wait_for(&mut session.state(), timeout, |s| {
        in_mode(Mode::Hold)(s) && last_failure(s) == Some(failure)
    })
    .await;
}

/// Panics if the session reconnects within `duration`: the telescope did not reboot.
async fn assert_no_reconnect(session: &Session, duration: Duration) {
    let mut state = session.state();
    let reconnected = tokio::time::timeout(duration, state.wait_for(|s| s.reconnects > 0))
        .await
        .is_ok();
    assert!(
        !reconnected,
        "the telescope rebooted: {:#?}",
        *state.borrow()
    );
}

async fn config_get(session: &Session) -> Config {
    let response = session
        .request(request::Command::ConfigGet(ConfigGet {}))
        .await
        .expect("ConfigGet");
    let Some(response::Result::ConfigGet(reply)) = response.result else {
        panic!("not a ConfigGetReply: {response:?}");
    };
    reply.config.expect("config in the reply")
}

fn az_kp(config: &Config) -> f64 {
    config
        .az
        .as_ref()
        .unwrap()
        .pid
        .as_ref()
        .unwrap()
        .kp
        .unwrap()
}

/// One telemetry sample's OTA confirmation fields.
#[derive(Clone, Copy, Debug)]
struct Confirmation {
    booted_pending_verify: bool,
    confirmed: bool,
}

/// Every telemetry sample the session takes from now on, recorded on a task of its own from
/// the session's sample stream: the state watch coalesces samples and a reconnect clears
/// its telemetry, so it can miss the one sample a new boot sends before it confirms.
/// The samples recorded, and how many the recorder fell too far behind to see.
#[derive(Clone, Debug, Default)]
struct Recorded {
    samples: Vec<Confirmation>,
    missed: u64,
}

fn record_confirmations(session: &Session) -> Arc<Mutex<Recorded>> {
    let seen = Arc::new(Mutex::new(Recorded::default()));
    let mut samples = session.telemetry_samples();
    let record = seen.clone();
    tokio::spawn(async move {
        loop {
            match samples.recv().await {
                Ok(sample) => {
                    if let Some(system) = sample.message.system {
                        record.lock().unwrap().samples.push(Confirmation {
                            booted_pending_verify: system.booted_pending_verify,
                            confirmed: system.ota_confirmed,
                        });
                    }
                }
                Err(broadcast::error::RecvError::Lagged(missed)) => {
                    record.lock().unwrap().missed += missed;
                }
                Err(broadcast::error::RecvError::Closed) => break,
            }
        }
    });
    seen
}

#[tokio::test(flavor = "multi_thread")]
async fn update_reboots_and_confirms() {
    let (sim, session) = start().await;
    let kp = az_kp(&config_get(&session).await) + 0.1;
    let edits = BTreeMap::from([("az.pid.kp", Value::F64(kp))]);
    session
        .request(request::Command::ConfigSet(ConfigSet {
            config: Some(partial_config(&edits)),
        }))
        .await
        .expect("ConfigSet");
    session
        .request(request::Command::ConfigSave(ConfigSave {}))
        .await
        .expect("ConfigSave");

    let image = image_for(&session, 64 * 1024);
    wait_past_reboot_tolerance(&session).await;
    let booted_confirmed = latest(&session.state().borrow())
        .and_then(|t| t.system.as_ref())
        .is_some_and(|s| s.ota_confirmed);
    assert!(booted_confirmed, "a fresh simulator runs a confirmed image");
    let seen = record_confirmations(&session);
    let (progress, _progress) = watch::channel(OtaProgress::Rebooting);
    let version = update(&session, sim.command, &image, progress)
        .await
        .expect("the update succeeds");
    assert_eq!(version, image.version);

    let state = wait_for(
        &mut session.state(),
        Duration::from_secs(2),
        in_mode(Mode::Hold),
    )
    .await;
    assert_eq!(state.reconnects, 1, "{state:#?}");
    assert!(state.last_reconnect.unwrap().rebooted, "{state:#?}");

    // The fresh boot was confirmed and not pending. The new boot was pending at boot and
    // starts unconfirmed; it confirms once the command link connects.
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry_count > state.telemetry_count
    })
    .await;
    let Recorded {
        samples: seen,
        missed,
    } = seen.lock().unwrap().clone();
    assert_eq!(missed, 0, "the recorder fell behind");
    let unconfirmed = seen
        .iter()
        .position(|c| c.booted_pending_verify && !c.confirmed)
        .unwrap_or_else(|| panic!("no unconfirmed telemetry from the new boot: {seen:?}"));
    assert!(
        seen[..unconfirmed]
            .iter()
            .all(|c| !c.booted_pending_verify && c.confirmed),
        "the fresh boot was not confirmed: {seen:?}"
    );
    assert!(
        seen.last()
            .is_some_and(|c| c.booted_pending_verify && c.confirmed),
        "the new boot never confirmed: {seen:?}"
    );

    assert_eq!(az_kp(&config_get(&session).await), kp);
}

#[tokio::test(flavor = "multi_thread")]
async fn hash_mismatch_then_retry_succeeds() {
    let (sim, session) = start().await;
    let image = image_for(&session, 64 * 1024);
    let mut wrong = image.sha256;
    wrong[0] ^= 0xFF;
    let port = ota_begin(&session, image.bytes.len() as u32, wrong)
        .await
        .expect("OtaBegin");
    let mut stream = open_ota(&sim, port).await;
    stream.write_all(&image.bytes).await.unwrap();
    stream.shutdown().await.unwrap();
    drop(stream);

    wait_failure(&session, Duration::from_secs(5), OtaFailure::Hash).await;
    assert_no_reconnect(&session, Duration::from_secs(3)).await;

    wait_past_reboot_tolerance(&session).await;
    let (progress, _progress) = watch::channel(OtaProgress::Rebooting);
    let version = update(&session, sim.command, &image, progress)
        .await
        .expect("the retry succeeds");
    assert_eq!(version, image.version);
}

#[tokio::test(flavor = "multi_thread")]
async fn cut_stream_returns_to_hold() {
    let (sim, session) = start().await;
    let image = image_for(&session, 64 * 1024);
    let port = ota_begin(&session, image.bytes.len() as u32, image.sha256)
        .await
        .expect("OtaBegin");
    let mut stream = open_ota(&sim, port).await;
    stream
        .write_all(&image.bytes[..image.bytes.len() / 2])
        .await
        .unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(2),
        in_mode(Mode::Updating),
    )
    .await;
    drop(stream);

    wait_failure(
        &session,
        INACTIVITY_TIMEOUT + Duration::from_secs(2),
        OtaFailure::Timeout,
    )
    .await;
    assert_no_reconnect(&session, Duration::from_secs(2)).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn ota_begin_in_trajectory_is_refused() {
    let (_sim, session) = start().await;
    let state = session.state().borrow().clone();
    let t = latest(&state).unwrap();
    let start = AxisTarget {
        az_deg: f64::from(t.az.as_ref().unwrap().angle_deg),
        el_deg: f64::from(t.el.as_ref().unwrap().angle_deg),
    };
    let path = Sweep {
        start_utc: SystemTime::now(),
        start,
        az_rate_dps: 2.0,
        el_rate_dps: 0.0,
        end: Some(SystemTime::now() + Duration::from_secs(20)),
    };
    let config = TrackerConfig {
        step: Duration::from_millis(500),
        lead: Duration::from_secs(6),
        refill_below: Duration::from_secs(3),
        ..TrackerConfig::default()
    };
    let tracker = session.track(Arc::new(path), config).await.unwrap();
    wait_for(
        &mut session.state(),
        Duration::from_secs(2),
        in_mode(Mode::Trajectory),
    )
    .await;

    let result = ota_begin(&session, 64 * 1024, [0; 32]).await;
    assert!(
        matches!(
            result,
            Err(SessionError::Rejected {
                reason: RejectReason::StopMotionFirst,
                ..
            })
        ),
        "{result:?}"
    );
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn oversize_is_refused() {
    let (_sim, session) = start().await;
    let result = ota_begin(&session, SLOT_BYTES + 1, [0; 32]).await;
    assert!(
        matches!(
            result,
            Err(SessionError::Rejected {
                reason: RejectReason::OtaFailed,
                ..
            })
        ),
        "{result:?}"
    );
    // The supervisor entered Updating for the request; the refused start must bring it back.
    wait_failure(&session, Duration::from_secs(2), OtaFailure::Begin).await;
    assert_no_reconnect(&session, Duration::from_secs(1)).await;
}
