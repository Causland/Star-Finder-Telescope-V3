//! End-to-end checks of live view and photos against `telescope-sim`, whose camera shows a
//! disk on black that brightens with exposure and gain.

mod common;

use common::{SimOptions, SimProcess, wait_for};
use ground_core::camera::{CameraError, CameraSettings, capture, configure, live_view};
use ground_core::session::{Session, SessionConfig, SessionState, UdpBind};
use ground_core::test_support::local_logs;
use starfinder_proto::{
    CameraState, Capture, Mode, OtaBegin, RejectReason, camera_state, request, response,
};
use std::time::Duration;
use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::bytestream::ZCursor;

/// The telescope drops a photo nobody fetches after 5 s.
const UNCLAIMED_PHOTO: Duration = Duration::from_secs(8);

async fn start() -> (SimProcess, Session) {
    let live_view = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let (sim, telemetry) = SimProcess::start_with(SimOptions {
        live_view_port: Some(live_view.local_addr().unwrap().port()),
        ..SimOptions::default()
    });
    let session = Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry: UdpBind::Socket(telemetry),
        logs: local_logs(),
        live_view: UdpBind::Socket(live_view),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim");
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        camera(s).is_some()
    })
    .await;
    (sim, session)
}

fn camera(state: &SessionState) -> Option<&CameraState> {
    state.telemetry.as_ref()?.message.camera.as_ref()
}

/// Width, height and the brightness of the centre pixel; panics unless `jpeg` decodes.
fn decode(jpeg: &[u8]) -> (usize, usize, u8) {
    let mut decoder = JpegDecoder::new(ZCursor::new(jpeg));
    let pixels = decoder.decode().expect("a valid JPEG");
    let (width, height) = decoder.dimensions().unwrap();
    let channels = pixels.len() / (width * height);
    let centre = (height / 2 * width + width / 2) * channels;
    (width, height, pixels[centre])
}

/// Waits for `count` more live-view frames, checking that each is a whole VGA JPEG.
async fn expect_frames(session: &Session, count: usize, within: Duration) {
    let mut frames = session.live_view_frames();
    frames.mark_unchanged();
    tokio::time::timeout(within, async {
        for _ in 0..count {
            frames.changed().await.unwrap();
            let frame = frames.borrow_and_update().clone().unwrap();
            let (width, height, _) = decode(&frame.jpeg);
            assert_eq!((width, height), (640, 480));
        }
    })
    .await
    .expect("too few live-view frames");
}

#[tokio::test(flavor = "multi_thread")]
async fn live_view_frames_arrive_and_decode() {
    let (_sim, session) = start().await;
    live_view(&session, true, 5.0).await.unwrap();
    expect_frames(&session, 5, Duration::from_secs(3)).await;

    live_view(&session, false, 5.0).await.unwrap();
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        camera(s).is_some_and(|c| c.state() == camera_state::State::Idle)
    })
    .await;
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn photo_during_live_view_arrives_and_live_view_resumes() {
    let (sim, session) = start().await;
    live_view(&session, true, 5.0).await.unwrap();
    expect_frames(&session, 1, Duration::from_secs(3)).await;

    let photo = capture(&session, sim.command).await.unwrap();
    let (width, height, _) = decode(&photo.jpeg);
    assert_eq!((width, height), (1600, 1200));

    expect_frames(&session, 3, Duration::from_secs(3)).await;
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn manual_exposure_changes_frame_brightness() {
    let (sim, session) = start().await;
    let mut centres = Vec::new();
    for (exposure_us, gain) in [(1_000, 1.0), (20_000, 4.0)] {
        let settings = CameraSettings {
            auto_exposure: false,
            exposure_us,
            gain,
        };
        let applied = configure(&session, settings).await.unwrap();
        assert!(!applied.auto_exposure);
        assert_eq!((applied.exposure_us, applied.gain), (exposure_us, gain));
        assert!(applied.exposure_min_us < 1_000 && applied.exposure_max_us > 20_000);
        assert!(applied.gain_max > 4.0);
        let photo = capture(&session, sim.command).await.unwrap();
        centres.push(decode(&photo.jpeg).2);
    }
    assert!(
        centres[1] > centres[0].saturating_add(50),
        "centre brightness dark, bright: {centres:?}"
    );
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn unclaimed_photo_fails_and_next_succeeds() {
    let (sim, session) = start().await;
    let response = session
        .request(request::Command::Capture(Capture {}))
        .await
        .unwrap();
    let Some(response::Result::Capture(reply)) = response.result else {
        panic!("not a CaptureReply: {response:?}");
    };
    assert_eq!(reply.port, u32::from(sim.capture_port()));
    let error = capture(&session, sim.command).await.unwrap_err();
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

    wait_for(&mut session.state(), UNCLAIMED_PHOTO, |s| {
        camera(s).is_some_and(|c| c.photos_failed == 1 && c.state() == camera_state::State::Idle)
    })
    .await;
    let photo = capture(&session, sim.command).await.unwrap();
    assert_ne!(photo.capture_id, reply.capture_id);
    decode(&photo.jpeg);
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn camera_refused_while_updating() {
    let (sim, session) = start().await;
    live_view(&session, true, 5.0).await.unwrap();
    session
        .request(request::Command::OtaBegin(OtaBegin {
            size_bytes: 100_000,
            sha256: vec![0; 32],
        }))
        .await
        .unwrap();
    // Live view stops by itself; the camera refuses commands from the same step on.
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry
            .as_ref()
            .is_some_and(|t| t.message.mode() == Mode::Updating)
            && camera(s).is_some_and(|c| c.state() == camera_state::State::Idle)
    })
    .await;
    for error in [
        live_view(&session, true, 5.0).await.unwrap_err(),
        capture(&session, sim.command).await.unwrap_err(),
        configure(&session, CameraSettings::default())
            .await
            .unwrap_err(),
    ] {
        assert!(
            matches!(
                error,
                CameraError::Refused {
                    reason: RejectReason::WrongMode,
                    ..
                }
            ),
            "{error:?}"
        );
    }
    session.close().await;
}
