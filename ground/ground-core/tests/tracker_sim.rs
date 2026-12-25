//! End-to-end checks of the trajectory tracker against `telescope-sim`.

mod common;

use common::{SimOptions, SimProcess, wait_for};
use ground_core::session::{
    LinkState, Session, SessionConfig, SessionError, SessionState, TelemetryBind,
};
use ground_core::test_support::relay::Relay;
use ground_core::test_support::{local_live_view, local_logs};
use ground_core::time_sync::TimeSyncEstimate;
use ground_core::tracker::path::{AxisTarget, Path, Point, Sweep};
use ground_core::tracker::plan::TrackerConfig;
use ground_core::tracker::{TrackEnd, TrackPhase, Tracker, TrackerStatus};
use starfinder_proto::{
    Mode, RejectReason, Response, Telemetry, TrajectoryAbort, TrajectoryAppend, TrajectoryPoint,
    request, response,
};
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::sync::watch;
use tokio::time::{Instant, timeout};

/// How far measured angles may sit from the target: hold band (3°) plus catch-up
/// overshoot. The axis holds until the error exceeds the band (`Axis::updateHold`), so
/// measured error briefly passes 3° by design.
const MEASURED_BAND_DEG: f64 = 4.0;
/// How far the telescope's own setpoint may sit from the path once the shaper follows it
/// (outside the catch-up after a start or a splice). Seen: about 1e-4°, from float32
/// angles and the time mapping; this proves the tracker uploads the path's points. The
/// slack covers the time mapping drifting as the smallest round trip shifts on a loaded
/// machine: 0.05° is 25 ms at 2°/s.
const SETPOINT_TOLERANCE_DEG: f64 = 0.05;
/// Time for the axes to catch up with a path after a start or a splice.
const CATCH_UP: Duration = Duration::from_secs(2);
/// The telescope's settle timeout after the last trajectory point.
const SETTLE: Duration = Duration::from_secs(5);

fn config() -> TrackerConfig {
    TrackerConfig {
        step: Duration::from_millis(500),
        lead: Duration::from_secs(6),
        refill_below: Duration::from_secs(3),
        ..TrackerConfig::default()
    }
}

async fn connect(sim: &SimProcess, telemetry: TelemetryBind) -> Session {
    Session::connect(SessionConfig {
        telescope: sim.command,
        telemetry,
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect to telescope-sim")
}

async fn start() -> (SimProcess, Session) {
    let (sim, telemetry) = SimProcess::start();
    let session = connect(&sim, TelemetryBind::Socket(telemetry)).await;
    (sim, session)
}

fn latest(state: &SessionState) -> Option<&Telemetry> {
    state.telemetry.as_ref().map(|t| &t.message)
}

fn in_mode(mode: Mode) -> impl Fn(&SessionState) -> bool {
    move |s| latest(s).is_some_and(|t| t.mode() == mode)
}

fn angles(t: &Telemetry) -> AxisTarget {
    AxisTarget {
        az_deg: t.az.as_ref().map_or(f64::NAN, |a| f64::from(a.angle_deg)),
        el_deg: t.el.as_ref().map_or(f64::NAN, |a| f64::from(a.angle_deg)),
    }
}

/// The measured angles once telemetry has arrived.
async fn current_angles(session: &Session) -> AxisTarget {
    let state = wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry.is_some()
    })
    .await;
    angles(latest(&state).unwrap())
}

fn sweep(start: AxisTarget, az_rate_dps: f64, end: Option<SystemTime>) -> Sweep {
    Sweep {
        start_utc: SystemTime::now(),
        start,
        az_rate_dps,
        el_rate_dps: 0.0,
        end,
    }
}

/// One telemetry message as the session received it.
struct Sample {
    telemetry: Telemetry,
    /// Its telescope time mapped to UTC by the session's time sync.
    utc: SystemTime,
    angles: AxisTarget,
}

/// Calls `f` for every new telemetry message over `duration`; returns how many there were.
/// Panics if far fewer arrive than the 10 Hz stream should give, so a check never passes
/// on an empty stream.
async fn observe(session: &Session, duration: Duration, mut f: impl FnMut(&Sample)) -> u64 {
    let mut rx = session.state();
    let mut last_count = rx.borrow_and_update().telemetry_count;
    let deadline = Instant::now() + duration;
    let mut seen = 0;
    while let Ok(changed) = tokio::time::timeout_at(deadline, rx.changed()).await {
        changed.expect("session state channel closed");
        let state = rx.borrow_and_update().clone();
        if state.telemetry_count == last_count {
            continue;
        }
        last_count = state.telemetry_count;
        let received = state.telemetry.expect("telemetry with a count");
        let estimate: TimeSyncEstimate = state.time_sync.expect("a time sync estimate");
        let sample = Sample {
            utc: estimate.to_utc(received.message.telescope_time_us),
            angles: angles(&received.message),
            telemetry: received.message,
        };
        f(&sample);
        seen += 1;
    }
    let expected = (duration.as_secs_f64() * 10.0 * 0.7) as u64;
    assert!(
        seen >= expected,
        "only {seen} telemetry messages in {duration:?}"
    );
    seen
}

/// Asserts the telescope's setpoint is on `path` at the sample's time, and the measured
/// az within the measured band of it.
fn assert_on_path(path: &dyn Path, sample: &Sample) {
    let target = path.at(sample.utc);
    let setpoint = |axis: &Option<starfinder_proto::AxisState>| {
        axis.as_ref()
            .and_then(|a| a.setpoint_deg)
            .map_or(f64::NAN, f64::from)
    };
    for (name, setpoint, target) in [
        ("az", setpoint(&sample.telemetry.az), target.az_deg),
        ("el", setpoint(&sample.telemetry.el), target.el_deg),
    ] {
        let error = setpoint - target;
        assert!(
            error.abs() <= SETPOINT_TOLERANCE_DEG,
            "{name} setpoint {setpoint:.4} is {error:.4}° from the path's {target:.4}"
        );
    }
    let error = sample.angles.az_deg - target.az_deg;
    assert!(
        error.abs() <= MEASURED_BAND_DEG,
        "az {:.2} is {error:.2}° from the path's {:.2} (mode {:?})",
        sample.angles.az_deg,
        target.az_deg,
        sample.telemetry.mode()
    );
}

async fn wait_trajectory(session: &Session) {
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Trajectory),
    )
    .await;
}

async fn wait_phase(
    status: &mut watch::Receiver<TrackerStatus>,
    within: Duration,
    f: impl Fn(&TrackPhase) -> bool,
) -> TrackerStatus {
    let matched = timeout(within, status.wait_for(|s| f(&s.phase)))
        .await
        .map(|result| result.map(|s| s.clone()));
    match matched {
        Ok(Ok(s)) => s,
        _ => panic!(
            "tracker phase did not match within {within:?}; last: {:#?}",
            *status.borrow()
        ),
    }
}

async fn finished_within(tracker: &Tracker, within: Duration) -> TrackEnd {
    match timeout(within, tracker.finished()).await {
        Ok(end) => end,
        Err(_) => panic!(
            "track did not end within {within:?}; last: {:#?}",
            *tracker.status().borrow()
        ),
    }
}

fn is_accepted(response: &Response) -> bool {
    matches!(response.result, Some(response::Result::Accepted(_)))
}

#[tokio::test(flavor = "multi_thread")]
async fn rolling_top_up_keeps_tracking() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let path = Arc::new(sweep(start, 2.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    let started = Instant::now();
    wait_trajectory(&session).await;

    observe(&session, Duration::from_secs(15), |sample| {
        assert_eq!(sample.telemetry.mode(), Mode::Trajectory);
        if started.elapsed() >= CATCH_UP {
            assert_on_path(path.as_ref(), sample);
        }
    })
    .await;

    let status = tracker.status().borrow().clone();
    assert_eq!(status.phase, TrackPhase::Tracking);
    assert!(status.uploads > 1, "{status:#?}");
    assert_eq!(status.retries, 0, "{status:#?}");
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn finite_path_ends_in_hold() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let end = SystemTime::now() + Duration::from_secs(4);
    let path = sweep(start, 2.0, Some(end));
    let tracker = session.track(Arc::new(path), config()).await.unwrap();

    let ended = finished_within(&tracker, Duration::from_secs(4) + SETTLE + CATCH_UP).await;
    assert_eq!(ended, TrackEnd::Completed);
    let measured = session.state().borrow().telemetry.clone().unwrap().message;
    assert_eq!(measured.mode(), Mode::Hold);
    let error = angles(&measured).az_deg - path.at(end).az_deg;
    assert!(
        error.abs() <= MEASURED_BAND_DEG,
        "az {error:.2}° from the end"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn go_to_point_completes() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let at = SystemTime::now() + Duration::from_secs(3);
    let target = AxisTarget {
        az_deg: start.az_deg + 15.0,
        el_deg: start.el_deg,
    };
    let tracker = session
        .track(Arc::new(Point { target, at }), config())
        .await
        .unwrap();

    let ended = finished_within(&tracker, Duration::from_secs(3) + SETTLE + CATCH_UP).await;
    assert_eq!(ended, TrackEnd::Completed);
    let measured = angles(latest(&session.state().borrow()).unwrap());
    let error = measured.az_deg - target.az_deg;
    assert!(
        error.abs() <= MEASURED_BAND_DEG,
        "az {error:.2}° from the target"
    );
    assert!((measured.el_deg - target.el_deg).abs() <= MEASURED_BAND_DEG);
}

#[tokio::test(flavor = "multi_thread")]
async fn replace_path_turns_around_without_stopping() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(Duration::from_secs(3)).await;

    let here = current_angles(&session).await;
    let back = Arc::new(sweep(here, -2.0, None));
    tracker.replace_path(back.clone()).await.unwrap();
    let replaced = Instant::now();

    let mut last = f64::NAN;
    observe(&session, Duration::from_secs(5), |sample| {
        assert_eq!(sample.telemetry.mode(), Mode::Trajectory);
        if replaced.elapsed() >= CATCH_UP {
            assert_on_path(back.as_ref(), sample);
        }
        last = sample.angles.az_deg;
    })
    .await;
    // The axis moves in bursts, so samples a moment apart need not fall; over 5 s at
    // −2°/s the az ends about 10° below where it turned.
    assert!(
        last < here.az_deg - 6.0,
        "az went from {:.2} to {last:.2}",
        here.az_deg
    );
    assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn stop_aborts_to_hold() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(Duration::from_secs(1)).await;

    let status = tracker.status();
    let stopping = Instant::now();
    tracker.stop().await.unwrap();
    assert_eq!(status.borrow().phase, TrackPhase::Ended(TrackEnd::Stopped));
    let remaining = Duration::from_secs(1).saturating_sub(stopping.elapsed());
    wait_for(&mut session.state(), remaining, in_mode(Mode::Hold)).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn link_loss_runs_out_the_buffer() {
    let (sim, telemetry) = SimProcess::start();
    let port = telemetry.local_addr().unwrap().port();
    let session = connect(&sim, TelemetryBind::Socket(telemetry)).await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(Duration::from_secs(1)).await;
    let estimate = session.state().borrow().time_sync.unwrap();
    let mut status = tracker.status();

    session.close().await;
    let ended = wait_phase(&mut status, Duration::from_secs(1), |p| {
        matches!(p, TrackPhase::Ended(_))
    })
    .await;
    assert!(
        matches!(ended.phase, TrackPhase::Ended(TrackEnd::LinkClosed { .. })),
        "{ended:#?}"
    );

    // Nothing tops the buffer up any more: the telescope plays out the last point, then
    // gives up after its settle timeout.
    let last_point = estimate.to_utc(ended.last_point_us.expect("points were uploaded"));
    let deadline = last_point + SETTLE + Duration::from_secs(1);
    if let Ok(wait) = deadline.duration_since(SystemTime::now()) {
        tokio::time::sleep(wait).await;
    }

    let telemetry = TelemetryBind::Addr(SocketAddr::from(([127, 0, 0, 1], port)));
    let session = connect(&sim, telemetry).await;
    let state = wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry.is_some()
    })
    .await;
    assert_eq!(latest(&state).unwrap().mode(), Mode::Hold);
}

#[tokio::test(flavor = "multi_thread")]
async fn telescope_abort_ends_the_track() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(Duration::from_secs(1)).await;

    let response = session
        .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
        .await
        .unwrap();
    assert!(is_accepted(&response), "{response:?}");
    let ended = finished_within(&tracker, Duration::from_secs(2)).await;
    assert_eq!(ended, TrackEnd::TelescopeEnded { mode: Mode::Hold });

    // The tracker does not start the trajectory again.
    wait_for(
        &mut session.state(),
        Duration::from_secs(1),
        in_mode(Mode::Hold),
    )
    .await;
    observe(&session, Duration::from_secs(2), |sample| {
        assert_eq!(sample.telemetry.mode(), Mode::Hold);
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn stale_points_are_cleared_before_tracking() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let state = session.state().borrow().clone();
    assert_eq!(latest(&state).unwrap().mode(), Mode::Hold);
    let now_us = state.time_sync.unwrap().to_telescope_us(SystemTime::now());

    // Buffered but never started: ends 90° away in 2 s.
    let points = (1..=4u64)
        .map(|i| TrajectoryPoint {
            t_us: now_us + i * 500_000,
            az_deg: (start.az_deg + 90.0 * i as f64 / 4.0) as f32,
            el_deg: start.el_deg as f32,
        })
        .collect();
    let response = session
        .request(request::Command::TrajectoryAppend(TrajectoryAppend {
            trajectory_id: 999,
            points,
        }))
        .await
        .unwrap();
    assert!(is_accepted(&response), "{response:?}");

    let path = Arc::new(sweep(start, 1.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    observe(&session, Duration::from_secs(5), |sample| {
        let ahead = sample.angles.az_deg - path.at(sample.utc).az_deg;
        assert!(
            ahead <= MEASURED_BAND_DEG,
            "az {:.2} is {ahead:.2}° ahead of the sweep",
            sample.angles.az_deg
        );
    })
    .await;
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn manual_move_during_track_is_refused_and_tracking_continues() {
    let (_sim, session) = start().await;
    let start = current_angles(&session).await;
    let path = Arc::new(sweep(start, 2.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(CATCH_UP).await;

    let result = session.manual_rate(10.0, 0.0).await;
    assert!(
        matches!(
            result,
            Err(SessionError::Rejected {
                reason: RejectReason::AbortTrajectoryFirst,
                ..
            })
        ),
        "{result:?}"
    );

    observe(&session, Duration::from_secs(2), |sample| {
        assert_eq!(sample.telemetry.mode(), Mode::Trajectory);
        assert_on_path(path.as_ref(), sample);
    })
    .await;
    assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    assert_eq!(session.state().borrow().link, LinkState::Connected);
    tracker.stop().await.unwrap();
}

/// A session to a fresh simulator through a relay that a test can cut.
async fn start_relayed() -> (SimProcess, u16, Relay, Session) {
    let (sim, telemetry) = SimProcess::start();
    let telemetry_port = telemetry.local_addr().unwrap().port();
    let relay = Relay::start(sim.command).await;
    let session = Session::connect(SessionConfig {
        telescope: relay.addr(),
        telemetry: TelemetryBind::Socket(telemetry),
        logs: local_logs(),
        live_view: local_live_view(),
        ..SessionConfig::default()
    })
    .await
    .expect("connect through the relay");
    wait_for(&mut session.state(), Duration::from_secs(2), |s| {
        s.telemetry_count >= 3
    })
    .await;
    (sim, telemetry_port, relay, session)
}

/// Every telemetry sample's mode from now on, in order.
fn record_modes(session: &Session) -> Arc<Mutex<Vec<Mode>>> {
    let modes = Arc::new(Mutex::new(Vec::new()));
    let mut samples = session.telemetry_samples();
    let recorded = modes.clone();
    tokio::spawn(async move {
        loop {
            match samples.recv().await {
                Ok(sample) => recorded.lock().unwrap().push(sample.message.mode()),
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(_) => return,
            }
        }
    });
    modes
}

/// Cuts the command link and keeps it down for `down`.
async fn cut_for(relay: &Relay, down: Duration) {
    relay.refuse(true);
    relay.sever();
    tokio::time::sleep(down).await;
    relay.refuse(false);
}

async fn wait_reconnects(session: &Session, count: u32) {
    wait_for(&mut session.state(), Duration::from_secs(15), |s| {
        s.reconnects >= count && s.link == LinkState::Connected
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn short_drop_keeps_trajectory_running() {
    let (_sim, _port, relay, session) = start_relayed().await;
    let start = current_angles(&session).await;
    let path = Arc::new(sweep(start, 2.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(CATCH_UP).await;
    let modes = record_modes(&session);
    let mut status = tracker.status();

    relay.refuse(true);
    relay.sever();
    wait_phase(&mut status, Duration::from_secs(5), |p| {
        *p == TrackPhase::Waiting
    })
    .await;
    tokio::time::sleep(Duration::from_secs(2)).await;
    relay.refuse(false);
    wait_phase(&mut status, Duration::from_secs(10), |p| {
        *p == TrackPhase::Tracking
    })
    .await;
    let resumed = Instant::now();

    observe(&session, Duration::from_secs(8), |sample| {
        if resumed.elapsed() >= CATCH_UP {
            assert_on_path(path.as_ref(), sample);
        }
    })
    .await;
    let seen = modes.lock().unwrap().clone();
    assert!(seen.len() > 50, "only {} samples", seen.len());
    assert!(
        seen.iter().all(|m| *m == Mode::Trajectory),
        "mode left Trajectory across the drop: {seen:?}"
    );
    assert_eq!(session.state().borrow().reconnects, 1);
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn long_drop_restarts_from_hold() {
    let (_sim, _port, relay, session) = start_relayed().await;
    let start = current_angles(&session).await;
    let path = Arc::new(sweep(start, 2.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(CATCH_UP).await;
    let modes = record_modes(&session);
    let mut status = tracker.status();

    cut_for(&relay, Duration::from_secs(15)).await;
    wait_phase(&mut status, Duration::from_secs(10), |p| {
        *p == TrackPhase::Tracking
    })
    .await;
    wait_trajectory(&session).await;
    // The simulator sends telemetry only while a command link is up, so the first sample
    // after the reconnect shows what the telescope did during the drop: it ran out its
    // buffer into Hold, and the track restarted from there.
    let seen = modes.lock().unwrap().clone();
    assert_eq!(seen.first(), Some(&Mode::Hold), "{seen:?}");
    let resumed = Instant::now();
    observe(&session, Duration::from_secs(8), |sample| {
        if resumed.elapsed() >= CATCH_UP {
            assert_eq!(sample.telemetry.mode(), Mode::Trajectory);
            assert_on_path(path.as_ref(), sample);
        }
    })
    .await;
    assert_eq!(session.state().borrow().reconnects, 1);
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn stop_during_drop_wins() {
    let (sim, _port, relay, session) = start_relayed().await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(CATCH_UP).await;
    let status = tracker.status();
    let mut watching = tracker.status();

    relay.refuse(true);
    relay.sever();
    wait_phase(&mut watching, Duration::from_secs(5), |p| {
        *p == TrackPhase::Waiting
    })
    .await;
    timeout(Duration::from_secs(3), tracker.stop())
        .await
        .expect("stop waited for the link")
        .unwrap();
    assert_eq!(status.borrow().phase, TrackPhase::Ended(TrackEnd::Stopped));
    // Still sending: the buffered points would play for seconds more.
    relay.refuse(false);
    wait_reconnects(&session, 1).await;
    let modes = record_modes(&session);
    wait_for(
        &mut session.state(),
        Duration::from_secs(2),
        in_mode(Mode::Hold),
    )
    .await;
    tokio::time::sleep(Duration::from_secs(3)).await;
    let seen = modes.lock().unwrap().clone();
    // Telemetry sent before the stop took effect may still show Trajectory; once Hold is
    // seen, Trajectory never comes back.
    assert!(seen.contains(&Mode::Hold), "{seen:?}");
    assert!(
        seen.iter()
            .skip_while(|m| **m != Mode::Hold)
            .all(|m| *m != Mode::Trajectory),
        "{seen:?}"
    );
    assert!(
        seen.iter().rev().take(20).all(|m| *m == Mode::Hold),
        "{seen:?}"
    );
    // The axes come to rest. Judged on the simulator's true axis angles: the measured
    // angle steps by a feedback count (about 0.35°) and dithers by one at rest.
    let mut moved = f64::INFINITY;
    for _ in 0..10 {
        let before = sim.truth().expect("truth datagrams");
        tokio::time::sleep(Duration::from_secs(1)).await;
        let after = sim.truth().expect("truth datagrams");
        moved = (after.az_axis_deg - before.az_axis_deg)
            .abs()
            .max((after.el_axis_deg - before.el_axis_deg).abs());
        if moved < 0.1 {
            break;
        }
    }
    assert!(moved < 0.1, "the axes still move: {moved}°/s");
}

#[tokio::test(flavor = "multi_thread")]
async fn repeated_drops_resume_once() {
    let (_sim, _port, relay, session) = start_relayed().await;
    let start = current_angles(&session).await;
    let path = Arc::new(sweep(start, 2.0, None));
    let tracker = session.track(path.clone(), config()).await.unwrap();
    wait_trajectory(&session).await;
    tokio::time::sleep(CATCH_UP).await;
    let modes = record_modes(&session);
    let mut status = tracker.status();

    cut_for(&relay, Duration::from_secs(1)).await;
    wait_reconnects(&session, 1).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    cut_for(&relay, Duration::from_secs(1)).await;
    wait_reconnects(&session, 2).await;
    wait_phase(&mut status, Duration::from_secs(10), |p| {
        *p == TrackPhase::Tracking
    })
    .await;
    let resumed = Instant::now();
    observe(&session, Duration::from_secs(6), |sample| {
        if resumed.elapsed() >= CATCH_UP {
            assert_on_path(path.as_ref(), sample);
        }
    })
    .await;

    assert_eq!(session.state().borrow().reconnects, 2);
    // A restart would show as Trajectory entered again: both drops were short, so the
    // track resumed without starting a second trajectory.
    let seen = modes.lock().unwrap().clone();
    let entered = seen
        .windows(2)
        .filter(|w| w[0] != Mode::Trajectory && w[1] == Mode::Trajectory)
        .count();
    assert_eq!(entered, 0, "{seen:?}");
    assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    tracker.stop().await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn reboot_during_drop_ends_track() {
    let (mut sim, telemetry_port, relay, session) = start_relayed().await;
    let start = current_angles(&session).await;
    let tracker = session
        .track(Arc::new(sweep(start, 2.0, None)), config())
        .await
        .unwrap();
    wait_trajectory(&session).await;
    // Let the first simulator's clock run past the reboot tolerance.
    tokio::time::sleep(Duration::from_secs(3)).await;
    let mut status = tracker.status();

    relay.refuse(true);
    sim.kill();
    relay.sever();
    wait_phase(&mut status, Duration::from_secs(5), |p| {
        *p == TrackPhase::Waiting
    })
    .await;
    let restarted = SimProcess::restart_to(SimOptions {
        telemetry_port: Some(telemetry_port),
        ..SimOptions::default()
    });
    relay.set_upstream(restarted.command);
    relay.refuse(false);
    let end = finished_within(&tracker, Duration::from_secs(15)).await;
    assert_eq!(end, TrackEnd::TelescopeRebooted);
    assert!(session.state().borrow().last_reconnect.unwrap().rebooted);
}
