//! End-to-end checks of autofocus against `telescope-sim`, whose picture blurs away from a best
//! focus the scenario sets. The simulator's truth channel gives the real focus angle.

mod common;

use common::{SimOptions, SimProcess, wait_for};
use ground_core::autofocus::search::SearchError;
use ground_core::autofocus::{AutofocusError, Focused, autofocus};
use ground_core::camera::{CameraSettings, configure, live_view};
use ground_core::focus::Focuser;
use ground_core::session::{Session, SessionConfig, UdpBind};
use ground_core::test_support::local_logs;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

/// The telescope ends a focus move within 3° of its target; 1° more for the peak found.
const FOCUS_BAND_DEG: f64 = 4.0;

/// A simulator with this `scenario`, live view on at 5 Hz.
async fn start(scenario: &str) -> (SimProcess, Session, Focuser) {
    let frames = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let (sim, telemetry) = SimProcess::start_with(SimOptions {
        live_view_port: Some(frames.local_addr().unwrap().port()),
        scenario: Some(scenario.into()),
        ..SimOptions::default()
    });
    let session = Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry: UdpBind::Socket(telemetry),
        logs: local_logs(),
        live_view: UdpBind::Socket(frames),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim");
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry.is_some()
    })
    .await;
    live_view(&session, true, 5.0).await.unwrap();
    let focuser = Focuser::new(session.clone());
    (sim, session, focuser)
}

/// Runs autofocus and returns its result and how many angles it measured.
async fn run(session: &Session, focuser: &Focuser) -> (Result<Focused, AutofocusError>, u32) {
    let measured = AtomicU32::new(0);
    let result = autofocus(session, focuser, |progress| {
        measured.store(progress.measured, Ordering::Relaxed);
    })
    .await;
    (result, measured.into_inner())
}

/// Focuses in `scenario` and checks the true angle against its best focus.
async fn expect_focus(scenario: &str, best_deg: f64) {
    let (sim, session, focuser) = start(scenario).await;
    let (result, measured) = run(&session, &focuser).await;
    let focused = result.unwrap_or_else(|error| panic!("{error} after {measured} angles"));
    tokio::time::sleep(Duration::from_millis(300)).await;
    let truth = sim.truth().expect("truth").focus_axis_deg;
    println!(
        "best {best_deg}: true {truth:.2}, measured {:.2}, {measured} angles",
        focused.angle_deg
    );
    assert!((truth - best_deg).abs() <= FOCUS_BAND_DEG, "{truth}");
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn finds_a_focus_further_out_through_noise() {
    expect_focus("[camera]\nbest_focus_deg = 40\nnoise_levels = 4\n", 40.0).await;
}

/// The knob's play is not in the feedback; arriving from one side cancels it.
#[tokio::test(flavor = "multi_thread")]
async fn finds_a_focus_further_in_with_play_in_the_knob() {
    expect_focus(
        "[camera]\nbest_focus_deg = -40\nnoise_levels = 4\n[focus]\nbacklash_deg = 8\n",
        -40.0,
    )
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn finds_a_focus_near_the_end_of_the_travel() {
    expect_focus(
        "[camera]\nbest_focus_deg = 110\n[focus]\nhigh_switch_deg = 130\nhigh_stop_deg = 140\n",
        110.0,
    )
    .await;
}

/// Where focus is after a run that failed with nothing found: back at the start.
fn assert_back(sim: &SimProcess) {
    let truth = sim.truth().expect("truth").focus_axis_deg;
    assert!(truth.abs() <= FOCUS_BAND_DEG, "{truth}");
}

/// Too short an exposure for anything to show.
const DARK: CameraSettings = CameraSettings {
    auto_exposure: false,
    exposure_us: 100,
    gain: 1.0,
};

/// Also runs into both limit switches: the search goes on looking until the travel ends.
#[tokio::test(flavor = "multi_thread")]
async fn a_dark_picture_is_no_target() {
    let (sim, session, focuser) = start(
        "[focus]\nlow_stop_deg = -90\nlow_switch_deg = -80\nhigh_switch_deg = 80\nhigh_stop_deg = 90\n",
    )
    .await;
    configure(&session, DARK).await.unwrap();
    let (result, _) = run(&session, &focuser).await;
    assert!(
        matches!(result, Err(AutofocusError::Search(SearchError::NoTarget))),
        "{result:?}"
    );
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert_back(&sim);
    session.close().await;
}

/// The target is lost once the first pass has found the peak: a cloud.
#[tokio::test(flavor = "multi_thread")]
async fn a_target_lost_during_the_run_is_not_a_success() {
    let (sim, session, focuser) = start("[camera]\nbest_focus_deg = 5\n").await;
    let result = autofocus(&session, &focuser, |progress| {
        if progress.measured == 11 {
            let session = session.clone();
            tokio::spawn(async move { configure(&session, DARK).await.unwrap() });
        }
    })
    .await;
    assert!(
        matches!(result, Err(AutofocusError::NotReached)),
        "{result:?}"
    );
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert_back(&sim);
    session.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn without_live_view_the_run_ends() {
    let (sim, session, focuser) = start("").await;
    live_view(&session, false, 5.0).await.unwrap();
    let (result, measured) = run(&session, &focuser).await;
    assert!(
        matches!(result, Err(AutofocusError::NoFrames)),
        "{result:?}"
    );
    assert_eq!(measured, 0);
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert_back(&sim);
    session.close().await;
}
