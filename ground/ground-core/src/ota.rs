//! Over-the-air firmware update: loads an ESP32 app image, asks the telescope to begin an
//! update, streams the image over the OTA connection, and watches the session for the
//! outcome (a reboot that comes back confirmed, or a failure reported in telemetry).

use crate::session::{LinkState, Session, SessionError, refusal_text};
use sha2::{Digest, Sha256};
use starfinder_proto::{Mode, OtaBegin, OtaFailure, RejectReason, request, response};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;
use tokio::io::AsyncWriteExt;
use tokio::net::TcpStream;
use tokio::sync::watch;
use tokio::time::{Instant, timeout, timeout_at};

/// Bytes written to the OTA connection at a time.
const CHUNK_BYTES: usize = 16 * 1024;

/// How long after the last byte the update may take to show an outcome: a reboot that comes
/// back confirmed, or a failure in telemetry. The ESP32 is the Wi-Fi access point, so this
/// covers its reboot, the AP starting again and the laptop re-associating.
pub const OTA_OUTCOME_TIMEOUT: Duration = Duration::from_secs(60);

/// How long to wait for the telescope's reason after it closed the OTA connection early.
const FAILURE_REASON_GRACE: Duration = Duration::from_secs(2);

/// How long the OTA connection may take to open or to take a chunk.
const OTA_IO_TIMEOUT: Duration = Duration::from_secs(10);

/// The first byte of an ESP app image.
const IMAGE_MAGIC: u8 = 0xE9;
/// The app descriptor magic, at offset 32 (after the 24-byte header and the 8-byte segment header).
const APP_DESC_MAGIC: u32 = 0xABCD_5432;
const APP_DESC_OFFSET: usize = 32;
/// The app descriptor is 256 bytes.
const APP_DESC_BYTES: usize = 256;
const VERSION_RANGE: std::ops::Range<usize> = 48..80;
const PROJECT_RANGE: std::ops::Range<usize> = 80..112;

#[derive(Debug, thiserror::Error)]
pub enum ImageError {
    #[error("cannot read the image: {0}")]
    Io(String),
    #[error("not an ESP32 app image (bad image or app descriptor magic)")]
    NotAnAppImage,
    #[error("the image is too short to hold an app descriptor")]
    Truncated,
}

/// A firmware image read and checked, ready to send.
#[derive(Clone, Debug)]
pub struct FirmwareImage {
    pub path: PathBuf,
    pub bytes: Arc<[u8]>,
    pub sha256: [u8; 32],
    pub version: String,
    pub project: String,
}

fn text_field(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).into_owned()
}

impl FirmwareImage {
    pub fn load(path: &Path) -> Result<Self, ImageError> {
        let bytes = std::fs::read(path).map_err(|error| ImageError::Io(error.to_string()))?;
        Self::parse(path.to_path_buf(), bytes)
    }

    pub fn parse(path: PathBuf, bytes: Vec<u8>) -> Result<Self, ImageError> {
        if bytes.first() != Some(&IMAGE_MAGIC) {
            return Err(ImageError::NotAnAppImage);
        }
        if bytes.len() < APP_DESC_OFFSET + APP_DESC_BYTES {
            return Err(ImageError::Truncated);
        }
        let magic = u32::from_le_bytes(
            bytes[APP_DESC_OFFSET..APP_DESC_OFFSET + 4]
                .try_into()
                .unwrap(),
        );
        if magic != APP_DESC_MAGIC {
            return Err(ImageError::NotAnAppImage);
        }
        Ok(FirmwareImage {
            path,
            sha256: Sha256::digest(&bytes).into(),
            version: text_field(&bytes[VERSION_RANGE]),
            project: text_field(&bytes[PROJECT_RANGE]),
            bytes: bytes.into(),
        })
    }
}

/// How an update is going, for display.
#[derive(Clone, Debug)]
pub enum OtaProgress {
    Sending {
        sent: usize,
        total: usize,
    },
    /// Every byte is sent; waiting for the telescope to reboot or report a failure.
    Rebooting,
    Done {
        version: String,
    },
    Failed(OtaError),
}

#[derive(Debug, thiserror::Error)]
pub enum OtaError {
    #[error("the telescope must be in Hold to update")]
    NotInHold,
    #[error("the telescope refused the update: {}", refusal_text(*reason, detail))]
    Refused {
        reason: RejectReason,
        detail: String,
    },
    #[error("cannot open the OTA connection: {0}")]
    Connect(String),
    #[error("sending the image failed: {0}")]
    Send(String),
    #[error("{}", failure_text(*.0))]
    Telescope(OtaFailure),
    #[error("the telescope reported no outcome in time")]
    Timeout,
    #[error("rolled back: telescope still runs {running}")]
    RolledBack { running: String },
    #[error("{0}")]
    Session(SessionError),
}

/// What a failure reported by the telescope means; the telescope is back in Hold after any.
fn failure_text(failure: OtaFailure) -> String {
    match failure {
        OtaFailure::Hash => "hash mismatch (telescope back in Hold)".into(),
        OtaFailure::Timeout => "the telescope got no data in time (back in Hold)".into(),
        OtaFailure::TooLong => "more bytes arrived than announced (telescope back in Hold)".into(),
        other => format!("{other:?} failed on the telescope (back in Hold)"),
    }
}

/// The outcome of a reboot that came back confirmed. The new image boots pending
/// verification; a rollback boots the old image, already valid, so `booted_pending_verify`
/// tells them apart even when both carry the same version (a bench build). A pending image
/// of another version than `image` is a rollback too.
fn outcome_after_reboot(
    running: &str,
    booted_pending_verify: bool,
    image: &FirmwareImage,
) -> Result<String, OtaError> {
    if booted_pending_verify && running == image.version {
        Ok(running.to_string())
    } else {
        Err(OtaError::RolledBack {
            running: running.to_string(),
        })
    }
}

/// A copy for display: a session error is kept as its text (`SessionError::Closed`), since
/// the session's errors cannot be cloned.
impl Clone for OtaError {
    fn clone(&self) -> Self {
        match self {
            OtaError::NotInHold => OtaError::NotInHold,
            OtaError::Refused { reason, detail } => OtaError::Refused {
                reason: *reason,
                detail: detail.clone(),
            },
            OtaError::Connect(text) => OtaError::Connect(text.clone()),
            OtaError::Send(text) => OtaError::Send(text.clone()),
            OtaError::Telescope(reason) => OtaError::Telescope(*reason),
            OtaError::Timeout => OtaError::Timeout,
            OtaError::RolledBack { running } => OtaError::RolledBack {
                running: running.clone(),
            },
            OtaError::Session(error) => OtaError::Session(SessionError::Closed {
                reason: error.to_string(),
            }),
        }
    }
}

impl From<SessionError> for OtaError {
    fn from(error: SessionError) -> Self {
        match error {
            SessionError::Rejected { reason, detail } => OtaError::Refused { reason, detail },
            other => OtaError::Session(other),
        }
    }
}

/// Updates the telescope's firmware and returns the version it runs afterwards.
///
/// `telescope` is the session's command address: the OTA connection goes to its IP and the
/// port from the `OtaBegin` reply. Success is a reboot that comes back confirmed, booted
/// pending verification and running `image`'s version; a confirmed reboot into an image
/// that was not pending, or into another version, is `RolledBack`. Progress is published
/// on `progress`; the final state (`Done` or `Failed`) is published before returning.
pub async fn update(
    session: &Session,
    telescope: SocketAddr,
    image: &FirmwareImage,
    progress: watch::Sender<OtaProgress>,
) -> Result<String, OtaError> {
    let result = run(session, telescope, image, &progress).await;
    match &result {
        Ok(version) => progress.send_replace(OtaProgress::Done {
            version: version.clone(),
        }),
        Err(error) => progress.send_replace(OtaProgress::Failed(error.clone())),
    };
    result
}

fn in_hold(session: &Session) -> bool {
    session
        .state()
        .borrow()
        .telemetry
        .as_ref()
        .is_some_and(|t| t.message.mode() == Mode::Hold)
}

async fn run(
    session: &Session,
    telescope: SocketAddr,
    image: &FirmwareImage,
    progress: &watch::Sender<OtaProgress>,
) -> Result<String, OtaError> {
    if !in_hold(session) {
        return Err(OtaError::NotInHold);
    }
    let total = image.bytes.len();
    let clock_resets = session.state().borrow().clock_resets;
    let response = session
        .request(request::Command::OtaBegin(OtaBegin {
            size_bytes: u32::try_from(total)
                .map_err(|_| OtaError::Send("image too large".into()))?,
            sha256: image.sha256.to_vec(),
        }))
        .await?;
    let port = match response.result {
        Some(response::Result::OtaBegin(reply)) => u16::try_from(reply.port)
            .map_err(|_| OtaError::Session(SessionError::UnexpectedReply))?,
        _ => return Err(OtaError::Session(SessionError::UnexpectedReply)),
    };
    let accepted_at_us = response.telescope_time_us;

    let mut stream = timeout(
        OTA_IO_TIMEOUT,
        TcpStream::connect(SocketAddr::new(telescope.ip(), port)),
    )
    .await
    .map_err(|_| OtaError::Connect("timed out".into()))?
    .map_err(|error| OtaError::Connect(error.to_string()))?;

    progress.send_replace(OtaProgress::Sending { sent: 0, total });
    let mut sent = 0;
    let mut send_error = None;
    for chunk in image.bytes.chunks(CHUNK_BYTES) {
        let written = timeout(OTA_IO_TIMEOUT, stream.write_all(chunk))
            .await
            .map_err(|_| "timed out".to_string())
            .and_then(|r| r.map_err(|error| error.to_string()));
        if let Err(error) = written {
            send_error = Some(error);
            break;
        }
        sent += chunk.len();
        progress.send_replace(OtaProgress::Sending { sent, total });
    }
    if send_error.is_none()
        && let Err(error) = stream.shutdown().await
    {
        send_error = Some(error.to_string());
    }
    if let Some(error) = send_error {
        // The telescope closes the connection when it gives up; its telemetry says why.
        let outcome = wait_outcome(
            session,
            image,
            clock_resets,
            accepted_at_us,
            Instant::now() + FAILURE_REASON_GRACE,
        )
        .await;
        return match outcome {
            Err(OtaError::Timeout) => Err(OtaError::Send(error)),
            other => other,
        };
    }
    progress.send_replace(OtaProgress::Rebooting);
    wait_outcome(
        session,
        image,
        clock_resets,
        accepted_at_us,
        Instant::now() + OTA_OUTCOME_TIMEOUT,
    )
    .await
}

/// Waits for a reboot that comes back confirmed (judged by [`outcome_after_reboot`]), or a
/// failure shown by telemetry in Hold without a reboot, also after a reconnect: a dropped
/// command link fails the update. `clock_resets` is the session's count of telescope reboots
/// from before the update. Telemetry stamped before the telescope took `OtaBegin` is ignored
/// on the failure path, so an earlier update's failure does not count.
async fn wait_outcome(
    session: &Session,
    image: &FirmwareImage,
    clock_resets: u32,
    accepted_at_us: u64,
    deadline: Instant,
) -> Result<String, OtaError> {
    let mut state = session.state();
    loop {
        {
            let state = state.borrow_and_update();
            // Counted during the redial; `hello` is the new boot's once the link is up.
            let rebooted = state.clock_resets > clock_resets && state.link == LinkState::Connected;
            if let Some(telemetry) = state.telemetry.as_ref().map(|t| &t.message) {
                let system = telemetry.system.as_ref();
                if rebooted {
                    if let Some(system) = system.filter(|s| s.ota_confirmed) {
                        return outcome_after_reboot(
                            &state.hello.firmware_version,
                            system.booted_pending_verify,
                            image,
                        );
                    }
                } else if telemetry.mode() == Mode::Hold
                    && telemetry.telescope_time_us >= accepted_at_us
                    && let Some(system) = system
                    && system.last_ota_failure() != OtaFailure::None
                {
                    return Err(OtaError::Telescope(system.last_ota_failure()));
                }
            }
        }
        match timeout_at(deadline, state.changed()).await {
            Err(_) => return Err(OtaError::Timeout),
            Ok(Err(_)) => {
                return Err(OtaError::Session(SessionError::Closed {
                    reason: "the session ended".into(),
                }));
            }
            Ok(Ok(())) => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{
        FIRMWARE, Fake, accept_fake, accept_fake_at, connected, send_telemetry, synthetic_image,
        test_config, wait_state,
    };
    use starfinder_proto::{ClearFault, SystemState, Telemetry};
    use tokio::net::TcpListener;

    fn parse(bytes: Vec<u8>) -> Result<FirmwareImage, ImageError> {
        FirmwareImage::parse(PathBuf::from("t.bin"), bytes)
    }

    #[test]
    fn parse_reads_version_and_project() {
        let bytes = synthetic_image("v9.9.9-test", 4096);
        let image = parse(bytes.clone()).unwrap();
        assert_eq!(image.version, "v9.9.9-test");
        assert_eq!(image.project, "telescope");
        assert_eq!(image.bytes.len(), 4096);
        let expected: [u8; 32] = Sha256::digest(&bytes).into();
        assert_eq!(image.sha256, expected);
    }

    #[test]
    fn load_refuses_bootloader_and_truncated() {
        let mut bootloader = synthetic_image("v1", 4096);
        bootloader[32..36].fill(0);
        assert!(matches!(parse(bootloader), Err(ImageError::NotAnAppImage)));
        assert!(matches!(
            parse(synthetic_image("v1", 4096)[..100].to_vec()),
            Err(ImageError::Truncated)
        ));
        let mut elf = vec![0u8; 4096];
        elf[..4].copy_from_slice(b"\x7fELF");
        assert!(matches!(parse(elf), Err(ImageError::NotAnAppImage)));
    }

    #[test]
    fn outcome_timeout_covers_an_esp32_reboot() {
        // The ESP32 is the Wi-Fi access point: reboot, AP start and the laptop's
        // re-association can take longer than 30 s.
        assert!(OTA_OUTCOME_TIMEOUT >= Duration::from_secs(60));
    }

    #[test]
    fn load_reports_a_missing_file() {
        let error = FirmwareImage::load(Path::new("/nonexistent/telescope.bin")).unwrap_err();
        assert!(matches!(error, ImageError::Io(_)), "{error:?}");
    }

    #[test]
    fn reboot_outcome_detects_a_rollback() {
        let image = parse(synthetic_image("v2", 4096)).unwrap();
        assert_eq!(outcome_after_reboot("v2", true, &image).unwrap(), "v2");
        let error = outcome_after_reboot("v1", true, &image).unwrap_err();
        assert!(
            matches!(&error, OtaError::RolledBack { running } if running == "v1"),
            "{error:?}"
        );
        let error = outcome_after_reboot("v2", false, &image).unwrap_err();
        assert!(
            matches!(&error, OtaError::RolledBack { running } if running == "v2"),
            "{error:?}"
        );
    }

    /// A session connected to a fake telescope, and the listener its redial reaches.
    async fn connected_with_listener() -> (Session, Fake, TcpListener) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let config = test_config(listener.local_addr().unwrap());
        let (session, (fake, _)) =
            tokio::join!(Session::connect(config), accept_fake(&listener, 1));
        (session.unwrap(), fake, listener)
    }

    /// Runs `wait_outcome` for `image` on its own task, as `run` does after the last byte,
    /// with the update accepted at `accepted_at_us` and no reboot before it.
    fn spawn_wait(
        session: &Session,
        image: FirmwareImage,
        accepted_at_us: u64,
        within: Duration,
    ) -> tokio::task::JoinHandle<Result<String, OtaError>> {
        let session = session.clone();
        tokio::spawn(async move {
            wait_outcome(&session, &image, 0, accepted_at_us, Instant::now() + within).await
        })
    }

    fn hold_with(time_us: u64, system: SystemState) -> Telemetry {
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            system: Some(system),
            ..Default::default()
        }
    }

    fn failed(reason: OtaFailure) -> SystemState {
        let mut system = SystemState::default();
        system.set_last_ota_failure(reason);
        system
    }

    /// Drops the fake telescope and answers the redial as a telescope that rebooted (its
    /// clock restarted below the old one's), then sends the new boot's telemetry.
    async fn reboot_into(
        session: &Session,
        mut fake: Fake,
        listener: &TcpListener,
        system: SystemState,
    ) -> Fake {
        // Move the old boot's clock well past a fresh boot's, so the redial reads as a reboot.
        fake.clock_us = 100_000_000 - 1;
        let telescope = async {
            fake.next_command().await;
            fake.accept().await;
        };
        let (result, ()) = tokio::join!(
            session.request(request::Command::ClearFault(ClearFault {})),
            telescope
        );
        result.unwrap();
        drop(fake);
        let (fake, _) = timeout(
            Duration::from_secs(2),
            accept_fake_at(listener, 1, 1_000_000),
        )
        .await
        .expect("no redial");
        let state = wait_state(session, Duration::from_secs(2), |s| s.reconnects == 1).await;
        assert!(state.last_reconnect.unwrap().rebooted);
        send_telemetry(session, hold_with(1_100_000, system)).await;
        fake
    }

    #[tokio::test]
    async fn a_failure_stamped_before_the_accept_is_ignored() {
        let (session, _fake) = connected().await;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 5_000_000, Duration::from_millis(300));
        send_telemetry(&session, hold_with(4_000_000, failed(OtaFailure::Hash))).await;
        let error = wait.await.unwrap().unwrap_err();
        assert!(matches!(error, OtaError::Timeout), "{error:?}");
    }

    #[tokio::test]
    async fn a_failure_in_hold_after_the_accept_is_the_telescopes_reason() {
        let (session, _fake) = connected().await;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 5_000_000, Duration::from_secs(2));
        send_telemetry(&session, hold_with(6_000_000, failed(OtaFailure::Hash))).await;
        let error = wait.await.unwrap().unwrap_err();
        assert!(
            matches!(error, OtaError::Telescope(OtaFailure::Hash)),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn a_reboot_into_the_pending_image_confirmed_is_done() {
        let (session, fake, listener) = connected_with_listener().await;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 0, Duration::from_secs(5));
        let system = SystemState {
            ota_confirmed: true,
            booted_pending_verify: true,
            ..Default::default()
        };
        let _fake = reboot_into(&session, fake, &listener, system).await;
        assert_eq!(wait.await.unwrap().unwrap(), FIRMWARE);
    }

    #[tokio::test]
    async fn a_reboot_into_an_image_that_was_not_pending_is_a_rollback() {
        // A rollback boots the old, already valid image; with the same version (a bench
        // build) only `booted_pending_verify` tells it from the new one.
        let (session, fake, listener) = connected_with_listener().await;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 0, Duration::from_secs(5));
        let system = SystemState {
            ota_confirmed: true,
            ..Default::default()
        };
        let _fake = reboot_into(&session, fake, &listener, system).await;
        let error = wait.await.unwrap().unwrap_err();
        assert!(
            matches!(&error, OtaError::RolledBack { running } if running == FIRMWARE),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn update_requires_hold() {
        let (session, mut fake) = connected().await;
        send_telemetry(
            &session,
            Telemetry {
                mode: Mode::Trajectory as i32,
                system: Some(SystemState::default()),
                ..Default::default()
            },
        )
        .await;
        wait_state(&session, Duration::from_secs(1), |s| s.telemetry.is_some()).await;
        let image = parse(synthetic_image("v2", 4096)).unwrap();
        let (progress, _watch) = watch::channel(OtaProgress::Rebooting);
        let error = update(&session, ([127, 0, 0, 1], 1).into(), &image, progress)
            .await
            .unwrap_err();
        assert!(matches!(error, OtaError::NotInHold), "{error:?}");
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn a_failure_after_a_reconnect_without_a_reboot_is_the_telescopes_reason() {
        // A dropped command link fails the update on the telescope, which stays up.
        let (session, mut fake, listener) = connected_with_listener().await;
        fake.clock_us = 5_000_000;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 5_000_000, Duration::from_secs(4));
        drop(fake);
        let (_fake, _) = timeout(
            Duration::from_secs(2),
            accept_fake_at(&listener, 1, 8_000_000),
        )
        .await
        .expect("no redial");
        let state = wait_state(&session, Duration::from_secs(2), |s| s.reconnects == 1).await;
        assert!(!state.last_reconnect.unwrap().rebooted);
        send_telemetry(&session, hold_with(9_000_000, failed(OtaFailure::Link))).await;
        let error = wait.await.unwrap().unwrap_err();
        assert!(
            matches!(error, OtaError::Telescope(OtaFailure::Link)),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn a_drop_after_the_reboot_does_not_hide_the_outcome() {
        let (session, fake, listener) = connected_with_listener().await;
        let image = parse(synthetic_image(FIRMWARE, 4096)).unwrap();
        let wait = spawn_wait(&session, image, 0, Duration::from_secs(5));
        // Rebooted, but not confirmed yet when the link drops again.
        let pending = SystemState {
            booted_pending_verify: true,
            ..Default::default()
        };
        let fake = reboot_into(&session, fake, &listener, pending.clone()).await;
        drop(fake);
        let (_fake, _) = timeout(
            Duration::from_secs(2),
            accept_fake_at(&listener, 1, 3_000_000),
        )
        .await
        .expect("no redial");
        let state = wait_state(&session, Duration::from_secs(2), |s| s.reconnects == 2).await;
        assert!(!state.last_reconnect.unwrap().rebooted);
        let confirmed = SystemState {
            ota_confirmed: true,
            ..pending
        };
        send_telemetry(&session, hold_with(3_100_000, confirmed)).await;
        assert_eq!(wait.await.unwrap().unwrap(), FIRMWARE);
    }
}
