//! The camera: live view, exposure and gain, photos and saving them.
//!
//! [`configure`], [`live_view`] and [`capture`] each act on a session. Live-view frames
//! arrive through `Session::live_view_frames`; a photo comes over a TCP connection of its
//! own, to the port the telescope names.

pub mod live_view;
pub(crate) mod picture;
mod save;

pub use save::{PhotoMeta, SaveError, save};

use crate::session::{Session, SessionError, expect_accepted, refusal_text};
use starfinder_proto::{
    CameraConfig, CameraConfigReply, Capture, CaptureHeader, LiveView, Message, RejectReason,
    request, response,
};
use std::net::SocketAddr;
use std::time::Duration;
use tokio::io::{AsyncRead, AsyncReadExt};
use tokio::net::TcpStream;
use tokio::time::{Instant, timeout_at};

/// How long a photo may take from the telescope's reply to its last byte. The telescope
/// gives up on its side after 5 s without a connection or without progress.
const CAPTURE_TIMEOUT: Duration = Duration::from_secs(15);

/// Longest `CaptureHeader` accepted, in bytes.
const MAX_HEADER_BYTES: usize = 64;

/// Exposure and gain, for live view and photos alike.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraSettings {
    /// The sensor sets exposure and gain itself; the manual values are ignored.
    pub auto_exposure: bool,
    pub exposure_us: u32,
    /// Multiplier, at least 1.
    pub gain: f32,
}

/// Auto exposure, as the telescope boots, and a manual start for bright targets.
impl Default for CameraSettings {
    fn default() -> Self {
        CameraSettings {
            auto_exposure: true,
            exposure_us: 2_000,
            gain: 1.0,
        }
    }
}

/// A complete photo, as the camera made it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Photo {
    pub capture_id: u32,
    pub jpeg: Vec<u8>,
}

#[derive(Debug, thiserror::Error)]
pub enum CameraError {
    #[error("the telescope refused: {}", refusal_text(*reason, detail))]
    Refused {
        reason: RejectReason,
        detail: String,
    },
    #[error("{0}")]
    Session(SessionError),
    #[error("cannot open the photo connection: {0}")]
    Connect(String),
    #[error("reading the photo failed: {0}")]
    Read(String),
    #[error("the photo was cut short: {got} of {want} bytes")]
    Incomplete { got: usize, want: usize },
    #[error("the photo did not arrive in time")]
    Timeout,
    #[error("the telescope sent photo {got} instead of {want}")]
    WrongCapture { got: u32, want: u32 },
}

impl From<SessionError> for CameraError {
    fn from(error: SessionError) -> Self {
        match error {
            SessionError::Rejected { reason, detail } => CameraError::Refused { reason, detail },
            other => CameraError::Session(other),
        }
    }
}

/// Sets exposure and gain; returns the values applied and the sensor's limits.
pub async fn configure(
    session: &Session,
    settings: CameraSettings,
) -> Result<CameraConfigReply, CameraError> {
    let response = session
        .request(request::Command::CameraConfig(CameraConfig {
            auto_exposure: settings.auto_exposure,
            exposure_us: settings.exposure_us,
            gain: settings.gain,
        }))
        .await?;
    match response.result {
        Some(response::Result::CameraConfig(reply)) => Ok(reply),
        _ => Err(CameraError::Session(SessionError::UnexpectedReply)),
    }
}

/// Turns live view on at `rate_hz` frames per second (1 to 10), or off.
pub async fn live_view(session: &Session, on: bool, rate_hz: f32) -> Result<(), CameraError> {
    let response = session
        .request(request::Command::LiveView(LiveView {
            enabled: on,
            rate_hz,
        }))
        .await?;
    Ok(expect_accepted(response)?)
}

/// Takes one full-resolution photo and fetches it. Live view pauses meanwhile.
///
/// `telescope` is the session's command address: the photo connection goes to its IP and
/// the port from the reply. A photo that does not arrive whole is an error.
pub async fn capture(session: &Session, telescope: SocketAddr) -> Result<Photo, CameraError> {
    let response = session
        .request(request::Command::Capture(Capture {}))
        .await?;
    let Some(response::Result::Capture(reply)) = response.result else {
        return Err(CameraError::Session(SessionError::UnexpectedReply));
    };
    let port = u16::try_from(reply.port)
        .map_err(|_| CameraError::Session(SessionError::UnexpectedReply))?;
    let deadline = Instant::now() + CAPTURE_TIMEOUT;
    timeout_at(
        deadline,
        fetch(SocketAddr::new(telescope.ip(), port), reply.capture_id),
    )
    .await
    .map_err(|_| CameraError::Timeout)?
}

async fn fetch(from: SocketAddr, capture_id: u32) -> Result<Photo, CameraError> {
    let mut stream = TcpStream::connect(from)
        .await
        .map_err(|error| CameraError::Connect(error.to_string()))?;
    let header = read_header(&mut stream)
        .await
        .map_err(|error| CameraError::Read(error.to_string()))?;
    if header.capture_id != capture_id {
        return Err(CameraError::WrongCapture {
            got: header.capture_id,
            want: capture_id,
        });
    }
    let want = header.size_bytes as usize;
    // Grows as bytes arrive, so a corrupt size reserves nothing.
    let mut jpeg = Vec::new();
    let read = stream
        .take(u64::from(header.size_bytes))
        .read_to_end(&mut jpeg)
        .await;
    if jpeg.len() < want {
        // A connection reset part-way is a short photo too.
        return Err(CameraError::Incomplete {
            got: jpeg.len(),
            want,
        });
    }
    read.map_err(|error| CameraError::Read(error.to_string()))?;
    Ok(Photo { capture_id, jpeg })
}

/// Reads one length-delimited `CaptureHeader`, whose length fits one byte.
async fn read_header(stream: &mut (impl AsyncRead + Unpin)) -> std::io::Result<CaptureHeader> {
    let length = usize::from(stream.read_u8().await?);
    if length > MAX_HEADER_BYTES {
        return Err(std::io::Error::other("bad photo header"));
    }
    let mut bytes = vec![0; length];
    stream.read_exact(&mut bytes).await?;
    CaptureHeader::decode(bytes.as_slice()).map_err(std::io::Error::other)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{Fake, connected};
    use starfinder_proto::CaptureReply;
    use tokio::io::AsyncWriteExt;
    use tokio::net::TcpListener;

    /// Fails a test whose two sides wait for each other.
    async fn bounded<T>(work: impl Future<Output = T>) -> T {
        tokio::time::timeout(Duration::from_secs(5), work)
            .await
            .expect("the exchange never finished")
    }

    /// Answers the next command as `Capture` with photo 9 on `listener`'s port, then sends
    /// a header for `header` and `body` to whoever connects.
    async fn serve_capture(
        fake: &mut Fake,
        listener: &TcpListener,
        header: CaptureHeader,
        body: &[u8],
    ) {
        assert!(matches!(
            fake.next_command().await,
            request::Command::Capture(_)
        ));
        let port = u32::from(listener.local_addr().unwrap().port());
        fake.reply(response::Result::Capture(CaptureReply {
            capture_id: 9,
            port,
        }))
        .await;
        let (mut stream, _) = listener.accept().await.unwrap();
        let mut bytes = header.encode_length_delimited_to_vec();
        bytes.extend_from_slice(body);
        stream.write_all(&bytes).await.unwrap();
    }

    /// Takes a photo from a fake telescope that sends `header` and `body`.
    async fn capture_from(header: CaptureHeader, body: &[u8]) -> Result<Photo, CameraError> {
        let (session, mut fake) = connected().await;
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        // The port comes from the reply, not from the command address.
        let (photo, ()) = bounded(async {
            tokio::join!(
                capture(&session, ([127, 0, 0, 1], 1).into()),
                serve_capture(&mut fake, &listener, header, body)
            )
        })
        .await;
        photo
    }

    #[tokio::test]
    async fn capture_reads_header_then_bytes() {
        let body: Vec<u8> = (0..100_000u32).map(|i| (i % 251) as u8).collect();
        let header = CaptureHeader {
            capture_id: 9,
            size_bytes: 100_000,
        };
        let photo = capture_from(header, &body).await.unwrap();
        assert_eq!(photo.capture_id, 9);
        assert!(photo.jpeg == body);
    }

    #[tokio::test]
    async fn capture_short_stream_is_incomplete() {
        let header = CaptureHeader {
            capture_id: 9,
            size_bytes: 5000,
        };
        let error = capture_from(header, &[1; 1234]).await.unwrap_err();
        assert!(
            matches!(
                error,
                CameraError::Incomplete {
                    got: 1234,
                    want: 5000
                }
            ),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn capture_of_another_id_is_refused() {
        let header = CaptureHeader {
            capture_id: 8,
            size_bytes: 1,
        };
        let error = capture_from(header, &[1]).await.unwrap_err();
        assert!(
            matches!(error, CameraError::WrongCapture { got: 8, want: 9 }),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn capture_refusal_names_the_reason() {
        let (session, mut fake) = connected().await;
        let telescope = async {
            fake.next_command().await;
            fake.reject(RejectReason::CameraBusy).await;
        };
        let (photo, ()) = bounded(async {
            tokio::join!(capture(&session, ([127, 0, 0, 1], 1).into()), telescope)
        })
        .await;
        let error = photo.unwrap_err();
        assert!(
            matches!(
                error,
                CameraError::Refused {
                    reason: RejectReason::CameraBusy,
                    ..
                }
            ),
            "{error:?}"
        );
    }

    #[tokio::test]
    async fn settings_and_live_view_are_requested() {
        let (session, mut fake) = connected().await;
        let settings = CameraSettings {
            auto_exposure: false,
            exposure_us: 1500,
            gain: 2.0,
        };
        let applied = CameraConfigReply {
            exposure_us: 1400,
            gain_max: 31.0,
            ..Default::default()
        };
        let telescope = async {
            let command = fake.next_command().await;
            fake.reply(response::Result::CameraConfig(applied)).await;
            command
        };
        let (reply, command) =
            bounded(async { tokio::join!(configure(&session, settings), telescope) }).await;
        assert_eq!(reply.unwrap(), applied);
        let sent = CameraConfig {
            auto_exposure: false,
            exposure_us: 1500,
            gain: 2.0,
        };
        assert_eq!(command, request::Command::CameraConfig(sent));

        let telescope = async {
            let command = fake.next_command().await;
            fake.accept().await;
            command
        };
        let (reply, command) =
            bounded(async { tokio::join!(super::live_view(&session, true, 5.0), telescope) }).await;
        reply.unwrap();
        let sent = LiveView {
            enabled: true,
            rate_hz: 5.0,
        };
        assert_eq!(command, request::Command::LiveView(sent));
    }
}
