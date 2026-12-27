use super::*;
use ground_core::test_support::{Fake, accept_fake, send_telemetry_to};
use starfinder_proto::{Mode, RejectReason, Telemetry, request};
use std::time::Instant;
use tokio::net::TcpListener;
use tokio::time::timeout;

const WAIT: Duration = Duration::from_secs(2);

/// The watchdog timeout is well above the 20 ms heartbeats, so a busy test machine does not
/// fire it; `watchdog_config` is for the tests of the watchdog itself.
fn config() -> ControllerConfig {
    ControllerConfig {
        telescope_log_addr: ([127, 0, 0, 1], 0).into(),
        live_view_addr: ([127, 0, 0, 1], 0).into(),
        heartbeat_timeout: Duration::from_millis(300),
        stop_retry_backoff: Duration::from_millis(20),
        ..ControllerConfig::default()
    }
}

/// A 100 ms watchdog, for timing it.
fn watchdog_config() -> ControllerConfig {
    ControllerConfig {
        heartbeat_timeout: Duration::from_millis(100),
        ..config()
    }
}

fn spawn() -> ControllerHandle {
    spawn_with(config())
}

fn spawn_with(config: ControllerConfig) -> ControllerHandle {
    ControllerHandle::spawn(&tokio::runtime::Handle::current(), config)
}

/// A UDP port that was free a moment ago, for the controller to bind telemetry on.
fn free_udp_port() -> u16 {
    let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.local_addr().unwrap().port()
}

fn local(port: u16) -> SocketAddr {
    SocketAddr::from(([127, 0, 0, 1], port))
}

async fn wait_snapshot(
    controller: &ControllerHandle,
    f: impl FnMut(&Arc<Snapshot>) -> bool,
) -> Arc<Snapshot> {
    wait_snapshot_for(WAIT, controller, f).await
}

async fn wait_snapshot_for(
    wait: Duration,
    controller: &ControllerHandle,
    f: impl FnMut(&Arc<Snapshot>) -> bool,
) -> Arc<Snapshot> {
    let mut snapshot = controller.snapshot();
    match timeout(wait, snapshot.wait_for(f)).await {
        Ok(Ok(snapshot)) => snapshot.clone(),
        _ => panic!(
            "snapshot never matched; last: {:?}",
            controller.snapshot().borrow()
        ),
    }
}

/// Connects the controller to a fake telescope on `listener`, telemetry on `port`.
async fn connect(controller: &ControllerHandle, listener: &TcpListener, port: u16) -> Fake {
    let telescope = listener.local_addr().unwrap();
    controller.send(Intent::Connect {
        telescope,
        telemetry: local(port),
    });
    let (mut fake, _) = accept_fake(listener, 1).await;
    wait_snapshot(controller, |s| {
        s.connection == ConnectionView::Connected { telescope }
    })
    .await;
    answer_config_get(controller, &mut fake).await;
    fake
}

/// The config the fake telescope answers `ConfigGet` with.
fn telescope_config() -> starfinder_proto::Config {
    use ground_core::config_fields::{Value, partial_config};
    partial_config(&std::collections::BTreeMap::from([
        ("az.pid.kp", Value::F64(0.5)),
        ("az.pid.ki", Value::F64(0.05)),
        ("el.max_rate_dps", Value::F64(2.0)),
    ]))
}

/// The first command of a new session is the controller's `ConfigGet`: answers it with
/// `telescope_config` and waits until the controller has it.
async fn answer_config_get(controller: &ControllerHandle, fake: &mut Fake) {
    use starfinder_proto::{ConfigGetReply, response};
    let command = next(fake).await;
    assert!(
        matches!(command, request::Command::ConfigGet(_)),
        "{command:?}"
    );
    fake.reply(response::Result::ConfigGet(ConfigGetReply {
        config: Some(telescope_config()),
    }))
    .await;
    wait_snapshot(controller, |s| {
        s.config.telescope.is_some() && s.config.busy.is_none()
    })
    .await;
}

async fn connected() -> (ControllerHandle, Fake, u16) {
    connected_with(config()).await
}

async fn connected_with(config: ControllerConfig) -> (ControllerHandle, Fake, u16) {
    let controller = spawn_with(config);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = free_udp_port();
    let fake = connect(&controller, &listener, port).await;
    (controller, fake, port)
}

fn hold(time_us: u64) -> Telemetry {
    Telemetry {
        telescope_time_us: time_us,
        mode: Mode::Hold as i32,
        ..Default::default()
    }
}

/// The fake's next command; fails the test if none comes within `WAIT`.
async fn next(fake: &mut Fake) -> request::Command {
    match timeout(WAIT, fake.next_command()).await {
        Ok(command) => command,
        Err(_) => panic!("the fake telescope received no command"),
    }
}

fn is_abort(command: &request::Command) -> bool {
    matches!(command, request::Command::TrajectoryAbort(_))
}

fn logged(snapshot: &Snapshot, kind: LogKind) -> bool {
    snapshot.log.iter().any(|entry| entry.kind == kind)
}

#[tokio::test]
async fn connect_publishes_connected_and_telemetry() {
    let (controller, _fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    let snapshot = wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    assert_eq!(snapshot.telemetry.as_ref().unwrap().mode(), Mode::Hold);
    assert!(snapshot.counters.telemetry_count >= 1);
}

#[tokio::test]
async fn connect_failure_is_shown() {
    let controller = spawn();
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let taken = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let telemetry = taken.local_addr().unwrap();
    let os_error = std::net::UdpSocket::bind(telemetry)
        .unwrap_err()
        .to_string();
    controller.send(Intent::Connect {
        telescope: listener.local_addr().unwrap(),
        telemetry,
    });
    let snapshot = wait_snapshot(&controller, |s| {
        matches!(s.connection, ConnectionView::Failed { .. })
    })
    .await;
    let ConnectionView::Failed { error } = &snapshot.connection else {
        unreachable!()
    };
    assert!(error.contains(&os_error), "{error:?} lacks {os_error:?}");
    assert!(logged(&snapshot, LogKind::Warning));
}

#[tokio::test]
async fn link_close_is_shown_with_reason() {
    // A dropped link is redialled; the session closes for good when the telescope comes
    // back speaking another protocol.
    let controller = spawn();
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let fake = connect(&controller, &listener, free_udp_port()).await;
    drop(fake);
    let (_fake, _) = accept_fake(&listener, 2).await;
    let snapshot = wait_snapshot(&controller, |s| {
        matches!(s.connection, ConnectionView::Closed { .. })
    })
    .await;
    let ConnectionView::Closed { reason } = &snapshot.connection else {
        unreachable!()
    };
    assert!(!reason.is_empty());
}

#[tokio::test]
async fn stop_when_idle_sends_trajectory_abort() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);
    assert!(is_abort(&next(&mut fake).await));
    fake.accept().await;
    wait_snapshot(&controller, |s| logged(s, LogKind::Command)).await;
}

#[tokio::test]
async fn a_stop_is_logged_before_the_telescope_answers() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);
    assert!(is_abort(&next(&mut fake).await));
    // Not answered yet, and well inside the request timeout.
    let mut snapshot = controller.snapshot();
    let shown = snapshot.wait_for(|s| {
        s.log
            .iter()
            .any(|entry| entry.text == "stop: trajectory abort")
    });
    assert!(timeout(Duration::from_millis(500), shown).await.is_ok());
    fake.accept().await;
}

#[tokio::test]
async fn rejected_stop_is_retried_until_accepted() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);

    assert!(is_abort(&next(&mut fake).await));
    fake.reject(RejectReason::WrongMode).await;
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;

    assert!(is_abort(&next(&mut fake).await));
    fake.reject(RejectReason::WrongMode).await;

    assert!(is_abort(&next(&mut fake).await));
    fake.accept().await;
    let snapshot = wait_snapshot(&controller, |s| s.stop_unconfirmed.is_none()).await;
    assert!(logged(&snapshot, LogKind::Rejected));
    fake.expect_no_command(Duration::from_millis(100)).await;
}

#[tokio::test]
async fn connect_while_connected_replaces_the_session() {
    let (controller, mut first, port) = connected().await;
    let second = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let telescope = second.local_addr().unwrap();
    controller.send(Intent::Connect {
        telescope,
        telemetry: local(port),
    });

    assert!(is_abort(&next(&mut first).await));
    first.accept().await;
    assert!(first.try_next_command().await.is_none());

    let (_second, _) = accept_fake(&second, 1).await;
    wait_snapshot(&controller, |s| {
        s.connection == ConnectionView::Connected { telescope }
    })
    .await;
}

#[tokio::test]
async fn exit_sends_a_stop_and_completes() {
    let (controller, mut fake, _) = connected().await;
    let (done, exited) = oneshot::channel();
    let start = Instant::now();
    controller.send(Intent::Exit(done));
    assert!(is_abort(&next(&mut fake).await));
    fake.accept().await;
    let wait = config().exit_stop_wait;
    timeout(wait.saturating_sub(start.elapsed()), exited)
        .await
        .expect("exit did not complete in time")
        .unwrap();
    // The controller has stopped; sending more is harmless.
    controller.send(Intent::Stop);
}

#[test]
fn stop_is_manual_for_manual_telemetry_or_this_apps_manual_move() {
    use super::connection::manual_stop_wanted;
    let manual = |mode, moved, first| manual_stop_wanted(mode, moved, first, false);
    assert!(manual(Some(Mode::Manual), false, false));
    assert!(!manual(Some(Mode::Hold), false, true));
    assert!(!manual(None, false, true));
    // Telemetry lags behind this app's move.
    assert!(manual(Some(Mode::Hold), true, false));
    assert!(manual(None, true, false));
    // Right after aborting a foreign trajectory telemetry may still show it; a retry
    // trusts telemetry that keeps showing one.
    assert!(manual(Some(Mode::Trajectory), true, true));
    assert!(!manual(Some(Mode::Trajectory), true, false));
    // Once the telescope has refused a manual stop in its mode, it is not in Manual:
    // abort, whatever telemetry or this app's moves suggest.
    for mode in [
        Some(Mode::Manual),
        Some(Mode::Hold),
        Some(Mode::Fault),
        None,
    ] {
        assert!(!manual_stop_wanted(mode, true, false, true));
    }
}

#[tokio::test]
async fn intents_are_handled_while_a_stop_is_retried() {
    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);
    assert!(is_abort(&next(&mut fake).await));
    fake.reject(RejectReason::WrongMode).await;
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;

    // A retry is in flight (unanswered): the controller still takes intents and publishes.
    assert!(is_abort(&next(&mut fake).await));
    controller.send(Intent::SetRate(5.0));
    wait_snapshot(&controller, |s| s.jog.rate_dps == 5.0).await;

    // A jog replaces the stop being retried; it is sent once the retry in flight is answered.
    let alive = jog::alive(&controller);
    controller.send(Intent::JogPressed(Dir::AzPlus));
    wait_snapshot(&controller, |s| s.jog.held == [Dir::AzPlus]).await;
    fake.reject(RejectReason::WrongMode).await;
    assert_eq!(jog::rate(&next(&mut fake).await), Some((5.0, 0.0)));
    fake.accept().await;
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_none()).await;

    // The watchdog still fires, and its stop is retried while further intents are handled.
    // Busy, not WrongMode: a manual stop refused in its mode is followed by an abort.
    drop(alive);
    assert!(jog::is_manual_stop(&next(&mut fake).await));
    fake.reject(RejectReason::Busy).await;
    wait_snapshot(&controller, |s| {
        s.stop_unconfirmed.is_some() && jog::logged_text(s, "UI unresponsive")
    })
    .await;
    assert!(jog::is_manual_stop(&next(&mut fake).await));
    controller.send(Intent::Stop);
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_none()).await;
    fake.reject(RejectReason::Busy).await;
    assert!(jog::is_manual_stop(&next(&mut fake).await));
    fake.accept().await;
    fake.expect_no_command(Duration::from_millis(100)).await;
    assert!(controller.snapshot().borrow().stop_unconfirmed.is_none());
}

#[tokio::test]
async fn a_retried_stop_ends_with_the_controller() {
    use starfinder_proto::{Message, Rejected, Response, response};
    use tokio::io::AsyncWriteExt;

    let (controller, mut fake, port) = connected().await;
    send_telemetry_to(port, hold(1_000_000)).await;
    wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
    controller.send(Intent::Stop);
    assert!(is_abort(&next(&mut fake).await));
    fake.reject(RejectReason::WrongMode).await;
    wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;

    // Every handle is dropped without Exit: the stop must not keep the session alive.
    drop(controller);
    let closed = timeout(WAIT, async {
        while fake.try_next_command().await.is_some() {
            // The session may be closing already: ignore write errors.
            fake.clock_us += 1;
            let response = Response {
                telescope_time_us: fake.clock_us,
                result: Some(response::Result::Rejected(Rejected {
                    reason: RejectReason::WrongMode as i32,
                    detail: String::new(),
                })),
            };
            let bytes = response.encode_length_delimited_to_vec();
            let _ = fake.stream.write_all(&bytes).await;
        }
    })
    .await;
    assert!(
        closed.is_ok(),
        "the stop kept retrying after the controller ended"
    );
}

mod jog {
    use super::*;
    use starfinder_proto::{AxisState, ManualMove, manual_move};

    /// Sends `Heartbeat` every 20 ms, like a UI drawing frames, until dropped.
    /// Sends a heartbeat every 20 ms until dropped, and keeps when the last one went out and
    /// the longest gap between two: a loaded machine can stall the sender itself.
    pub(super) struct Alive {
        task: tokio::task::JoinHandle<()>,
        beats: Arc<Mutex<Beats>>,
    }

    struct Beats {
        last: Instant,
        max_gap: Duration,
    }

    impl Alive {
        /// When the last heartbeat was sent.
        pub(super) fn last_beat(&self) -> Instant {
            self.beats.lock().unwrap().last
        }

        /// The longest time between two heartbeats so far.
        pub(super) fn max_gap(&self) -> Duration {
            self.beats.lock().unwrap().max_gap
        }
    }

    impl Drop for Alive {
        fn drop(&mut self) {
            self.task.abort();
        }
    }

    pub(super) fn alive(controller: &ControllerHandle) -> Alive {
        let intents = controller.intents.clone();
        let beats = Arc::new(Mutex::new(Beats {
            last: Instant::now(),
            max_gap: Duration::ZERO,
        }));
        let sent = beats.clone();
        let task = tokio::spawn(async move {
            loop {
                {
                    let mut beats = sent.lock().unwrap();
                    let now = Instant::now();
                    beats.max_gap = beats.max_gap.max(now - beats.last);
                    beats.last = now;
                    let _ = intents.send(Intent::Heartbeat);
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        });
        Alive { task, beats }
    }

    fn manual(command: &request::Command) -> Option<manual_move::Move> {
        match command {
            request::Command::ManualMove(ManualMove { r#move }) => *r#move,
            _ => None,
        }
    }

    pub(super) fn rate(command: &request::Command) -> Option<(f32, f32)> {
        match manual(command)? {
            manual_move::Move::Rate(rate) => Some((rate.az_deg_s, rate.el_deg_s)),
            _ => None,
        }
    }

    fn go_to(command: &request::Command) -> Option<(f32, f32)> {
        match manual(command)? {
            manual_move::Move::GoTo(angle) => Some((angle.az_deg, angle.el_deg)),
            _ => None,
        }
    }

    pub(super) fn is_manual_stop(command: &request::Command) -> bool {
        matches!(manual(command), Some(manual_move::Move::Stop(_)))
    }

    pub(super) fn logged_text(snapshot: &Snapshot, text: &str) -> bool {
        snapshot.log.iter().any(|entry| entry.text.contains(text))
    }

    fn telemetry(mode: Mode, time_us: u64, setpoint: Option<(f32, f32)>) -> Telemetry {
        let axis = |setpoint: Option<f32>, angle: f32| AxisState {
            angle_deg: angle,
            setpoint_deg: setpoint,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            mode: mode as i32,
            az: Some(axis(setpoint.map(|s| s.0), 100.25)),
            el: Some(axis(setpoint.map(|s| s.1), 40.5)),
            ..Default::default()
        }
    }

    /// Connected, with telemetry in `mode` (setpoint az 10, el 20) received.
    async fn ready(mode: Mode) -> (ControllerHandle, Fake, u16) {
        ready_with(mode, config()).await
    }

    async fn ready_with(mode: Mode, config: ControllerConfig) -> (ControllerHandle, Fake, u16) {
        let (controller, fake, port) = connected_with(config).await;
        send_telemetry_to(port, telemetry(mode, 1_000_000, Some((10.0, 20.0)))).await;
        wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
        (controller, fake, port)
    }

    /// Presses AzPlus and accepts its rate.
    pub(super) async fn hold_az_plus(controller: &ControllerHandle, fake: &mut Fake) {
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert_eq!(rate(&next(fake).await), Some((2.0, 0.0)));
        fake.accept().await;
        wait_snapshot(controller, |s| s.jog.held == [Dir::AzPlus]).await;
    }

    #[tokio::test]
    async fn press_sends_rate_release_sends_stop() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        let view = controller.snapshot().borrow().jog.clone();
        assert_eq!(view, JogView::default());
        assert_eq!(
            (view.mode, view.rate_dps, view.step_deg),
            (JogMode::Rate, 2.0, 1.0)
        );

        hold_az_plus(&controller, &mut fake).await;
        controller.send(Intent::JogReleased(Dir::AzPlus));
        assert!(is_manual_stop(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| s.jog.held.is_empty()).await;
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn two_axes_combine_and_release_independently() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        controller.send(Intent::JogPressed(Dir::ElPlus));
        assert_eq!(rate(&next(&mut fake).await), Some((2.0, 2.0)));
        fake.accept().await;
        controller.send(Intent::JogReleased(Dir::AzPlus));
        assert_eq!(rate(&next(&mut fake).await), Some((0.0, 2.0)));
        fake.accept().await;
        controller.send(Intent::JogReleased(Dir::ElPlus));
        assert!(is_manual_stop(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| s.jog.held.is_empty()).await;
    }

    async fn held_jog_is_stopped_by(intent: Intent) {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        controller.send(intent);
        assert!(is_manual_stop(&next(&mut fake).await));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.jog.held.is_empty()).await;
        assert!(!logged_text(&snapshot, "UI unresponsive"));
        // The key comes up later: nothing more to send.
        controller.send(Intent::JogReleased(Dir::AzPlus));
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn focus_lost_stops_the_jog() {
        held_jog_is_stopped_by(Intent::FocusLost).await;
    }

    #[tokio::test]
    async fn page_change_stops_the_jog() {
        held_jog_is_stopped_by(Intent::PageChanged).await;
    }

    #[tokio::test]
    async fn heartbeat_gap_stops_the_jog() {
        // A loaded machine can stall the heartbeat sender past the timeout, and then the
        // watchdog is right to stop the jog early; such a run proves nothing, so it is redone.
        for _ in 0..3 {
            if heartbeat_gap_run().await {
                return;
            }
        }
        panic!("the heartbeat sender stalled past the timeout in every run");
    }

    /// One run of `heartbeat_gap_stops_the_jog`; false when the sender stalled.
    async fn heartbeat_gap_run() -> bool {
        let config = watchdog_config();
        let timeout_after = config.heartbeat_timeout;
        let (controller, mut fake, _) = ready_with(Mode::Hold, config).await;
        let alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        // Heartbeats keep the jog going well past the timeout.
        if let Ok(command) = timeout(Duration::from_millis(300), fake.try_next_command()).await {
            assert!(
                alive.max_gap() >= timeout_after,
                "stopped while heartbeats came every {:?}: {command:?}",
                alive.max_gap()
            );
            return false;
        }

        let last = alive.last_beat();
        drop(alive);
        let command = timeout(WAIT, fake.next_command()).await.unwrap();
        let after = last.elapsed();
        assert!(is_manual_stop(&command));
        // Counted from the last heartbeat, which the controller cannot have read before it
        // was sent: never early, and soon after the timeout.
        assert!(after >= timeout_after, "stopped early: {after:?}");
        assert!(
            after <= timeout_after + Duration::from_secs(1),
            "stopped late: {after:?}"
        );
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.jog.held.is_empty()).await;
        assert!(logged_text(&snapshot, "UI unresponsive"));
        true
    }

    #[tokio::test]
    async fn no_watchdog_stop_without_a_held_jog() {
        let (_controller, mut fake, _) = ready_with(Mode::Hold, watchdog_config()).await;
        fake.expect_no_command(Duration::from_millis(300)).await;
    }

    #[tokio::test]
    async fn step_accumulates_from_the_last_target() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        controller.send(Intent::JogMode(JogMode::Step));
        for _ in 0..3 {
            controller.send(Intent::Step(Dir::AzPlus));
        }
        for az in [11.0, 12.0, 13.0] {
            assert_eq!(go_to(&next(&mut fake).await), Some((az, 20.0)));
            fake.accept().await;
        }
        let snapshot = wait_snapshot(&controller, |s| s.jog.mode == JogMode::Step).await;
        assert_eq!(snapshot.jog.step_target, Some((13.0, 20.0)));
    }

    #[tokio::test]
    async fn step_target_resets_after_a_track_or_foreign_move() {
        let (controller, mut fake, port) = ready(Mode::Hold).await;
        controller.send(Intent::JogMode(JogMode::Step));
        controller.send(Intent::Step(Dir::AzPlus));
        assert_eq!(go_to(&next(&mut fake).await), Some((11.0, 20.0)));
        fake.accept().await;

        // A trajectory moves the mount elsewhere; telemetry sampled after the step was
        // accepted shows it. Sent until the controller has taken in the acceptance too.
        let mut time_us = fake.clock_us;
        let mut snapshot = controller.snapshot();
        let reset = timeout(WAIT, async {
            loop {
                time_us += 1_000;
                let moved = telemetry(Mode::Trajectory, time_us, Some((50.0, 30.0)));
                send_telemetry_to(port, moved).await;
                let wait = Duration::from_millis(20);
                if let Ok(Ok(_)) =
                    timeout(wait, snapshot.wait_for(|s| s.jog.step_target.is_none())).await
                {
                    return;
                }
            }
        })
        .await;
        assert!(reset.is_ok(), "the step target was kept");

        send_telemetry_to(
            port,
            telemetry(Mode::Hold, time_us + 1_000, Some((50.0, 30.0))),
        )
        .await;
        wait_snapshot(&controller, |s| {
            s.telemetry.as_ref().unwrap().mode() == Mode::Hold
        })
        .await;
        controller.send(Intent::Step(Dir::AzPlus));
        assert_eq!(go_to(&next(&mut fake).await), Some((51.0, 30.0)));
        fake.accept().await;
    }

    #[tokio::test]
    async fn step_and_go_to_are_refused_while_a_jog_is_held() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        controller.send(Intent::Step(Dir::ElPlus));
        controller.send(Intent::GoTo {
            az_deg: 1.0,
            el_deg: 2.0,
        });
        wait_snapshot(&controller, |s| {
            s.log
                .iter()
                .filter(|e| e.text.contains("release the jog first"))
                .count()
                == 2
        })
        .await;
        fake.expect_no_command(Duration::from_millis(100)).await;
        assert_eq!(controller.snapshot().borrow().jog.held, [Dir::AzPlus]);
    }

    /// The telescope refuses the manual stop as not allowed in its mode (it is not in
    /// Manual): the stop is confirmed with a trajectory abort, accepted in every mode.
    async fn manual_stop_refused_then_confirmed_by_abort(
        controller: &ControllerHandle,
        fake: &mut Fake,
    ) {
        assert!(is_manual_stop(&next(fake).await));
        fake.reject(RejectReason::WrongMode).await;
        assert!(is_abort(&next(fake).await));
        fake.accept().await;
        wait_snapshot(controller, |s| {
            s.stop_unconfirmed.is_none() && logged_text(s, "stop accepted")
        })
        .await;
        fake.expect_no_command(Duration::from_millis(150)).await;
        assert!(controller.snapshot().borrow().stop_unconfirmed.is_none());
    }

    /// Sends newer telemetry in `mode` and waits until the controller shows it.
    async fn telemetry_becomes(controller: &ControllerHandle, port: u16, mode: Mode) {
        send_telemetry_to(port, telemetry(mode, 2_000_000_000, None)).await;
        wait_snapshot(controller, |s| {
            s.telemetry.as_ref().is_some_and(|t| t.mode() == mode)
        })
        .await;
    }

    #[tokio::test]
    async fn release_after_a_fault_tripped_is_confirmed() {
        let (controller, mut fake, port) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        telemetry_becomes(&controller, port, Mode::Fault).await;
        controller.send(Intent::JogReleased(Dir::AzPlus));
        manual_stop_refused_then_confirmed_by_abort(&controller, &mut fake).await;
    }

    #[tokio::test]
    async fn stop_after_a_rate_rejected_in_fault_is_confirmed() {
        let (controller, mut fake, port) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        telemetry_becomes(&controller, port, Mode::Fault).await;
        // A rate change is refused: the earlier rate may still drive the mount, so a stop
        // follows.
        controller.send(Intent::SetRate(4.0));
        assert_eq!(rate(&next(&mut fake).await), Some((4.0, 0.0)));
        fake.reject(RejectReason::WrongMode).await;
        manual_stop_refused_then_confirmed_by_abort(&controller, &mut fake).await;
        assert!(controller.snapshot().borrow().jog.held.is_empty());
    }

    #[tokio::test]
    async fn quick_tap_stop_is_confirmed() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        // Press and release in the same frame: the release's stop may cancel the rate
        // before it was sent.
        controller.send(Intent::JogPressed(Dir::AzPlus));
        controller.send(Intent::JogReleased(Dir::AzPlus));
        let mut command = next(&mut fake).await;
        if rate(&command).is_some() {
            fake.accept().await;
            command = next(&mut fake).await;
        }
        assert!(is_manual_stop(&command));
        // The telescope is still in Hold.
        fake.reject(RejectReason::WrongMode).await;
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            s.stop_unconfirmed.is_none() && logged_text(s, "stop accepted")
        })
        .await;
        fake.expect_no_command(Duration::from_millis(150)).await;
    }

    #[tokio::test]
    async fn release_after_another_client_stopped_the_jog_is_confirmed() {
        let (controller, mut fake, port) = ready(Mode::Hold).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        telemetry_becomes(&controller, port, Mode::Hold).await;
        controller.send(Intent::JogReleased(Dir::AzPlus));
        manual_stop_refused_then_confirmed_by_abort(&controller, &mut fake).await;
    }

    #[tokio::test]
    async fn go_to_sends_manual_go_to() {
        let (controller, mut fake, _) = ready(Mode::Hold).await;
        controller.send(Intent::GoTo {
            az_deg: 123.5,
            el_deg: 45.25,
        });
        assert_eq!(go_to(&next(&mut fake).await), Some((123.5, 45.25)));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.jog.step_target.is_some()).await;
        assert_eq!(snapshot.jog.step_target, Some((123.5, 45.25)));
    }

    #[tokio::test]
    async fn move_during_foreign_trajectory_aborts_first() {
        let (controller, mut fake, _) = ready(Mode::Trajectory).await;
        let _alive = alive(&controller);
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(rate(&next(&mut fake).await), Some((2.0, 0.0)));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "aborted a trajectory this app did not start")
        })
        .await;
        assert_eq!(snapshot.jog.held, [Dir::AzPlus]);
    }

    #[tokio::test]
    async fn failed_foreign_abort_logs_its_error_and_sends_no_move() {
        let (controller, mut fake, _) = ready(Mode::Trajectory).await;
        let _alive = alive(&controller);
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert!(is_abort(&next(&mut fake).await));
        fake.reject(RejectReason::Busy).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.jog.held.is_empty() && logged_text(s, "trajectory abort before the move")
        })
        .await;
        assert!(!logged_text(&snapshot, "aborted a trajectory"));
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    /// Holds az +, releases it and has the telescope reject the stop as Busy: the stop is
    /// being retried and STOP NOT CONFIRMED shows.
    pub(super) async fn jog_then_unconfirmed_stop(controller: &ControllerHandle, fake: &mut Fake) {
        hold_az_plus(controller, fake).await;
        controller.send(Intent::JogReleased(Dir::AzPlus));
        assert!(is_manual_stop(&next(fake).await));
        fake.reject(RejectReason::Busy).await;
        wait_snapshot(controller, |s| s.stop_unconfirmed.is_some()).await;
    }

    /// `intent` (a `what`) is refused while the stop is unconfirmed: only the stop goes on
    /// being sent, and STOP NOT CONFIRMED shows until the telescope accepts it.
    pub(super) async fn refused_until_the_stop_is_confirmed(
        controller: &ControllerHandle,
        fake: &mut Fake,
        intent: Intent,
        what: &str,
    ) {
        controller.send(intent);
        let refusal = format!("{what}: stop not confirmed yet");
        let snapshot = wait_snapshot(controller, |s| logged_text(s, &refusal)).await;
        assert!(snapshot.stop_unconfirmed.is_some());
        for _ in 0..2 {
            let command = next(fake).await;
            assert!(is_manual_stop(&command), "{command:?}");
            fake.reject(RejectReason::Busy).await;
        }
        assert!(controller.snapshot().borrow().stop_unconfirmed.is_some());
        let command = next(fake).await;
        assert!(is_manual_stop(&command), "{command:?}");
        fake.accept().await;
        wait_snapshot(controller, |s| s.stop_unconfirmed.is_none()).await;
        fake.expect_no_command(Duration::from_millis(150)).await;
    }

    #[tokio::test]
    async fn go_to_is_refused_while_a_stop_is_unconfirmed() {
        let (controller, mut fake, _) = ready(Mode::Manual).await;
        let _alive = alive(&controller);
        jog_then_unconfirmed_stop(&controller, &mut fake).await;
        let go_to = Intent::GoTo {
            az_deg: 50.0,
            el_deg: 30.0,
        };
        refused_until_the_stop_is_confirmed(&controller, &mut fake, go_to, "go-to").await;
        assert_eq!(controller.snapshot().borrow().jog.step_target, None);
    }

    #[tokio::test]
    async fn step_is_refused_while_a_stop_is_unconfirmed() {
        let (controller, mut fake, _) = ready(Mode::Manual).await;
        let _alive = alive(&controller);
        jog_then_unconfirmed_stop(&controller, &mut fake).await;
        controller.send(Intent::JogMode(JogMode::Step));
        let step = Intent::Step(Dir::AzPlus);
        refused_until_the_stop_is_confirmed(&controller, &mut fake, step, "step").await;
        assert_eq!(controller.snapshot().borrow().jog.step_target, None);
    }

    #[tokio::test]
    async fn a_failed_go_to_after_a_manual_move_stops() {
        let (controller, mut fake, _) = ready(Mode::Manual).await;
        controller.send(Intent::GoTo {
            az_deg: 11.0,
            el_deg: 20.0,
        });
        assert_eq!(go_to(&next(&mut fake).await), Some((11.0, 20.0)));
        fake.accept().await;
        // The mount may still be on its way: a rejected go-to must not leave it moving.
        controller.send(Intent::GoTo {
            az_deg: 12.0,
            el_deg: 20.0,
        });
        assert_eq!(go_to(&next(&mut fake).await), Some((12.0, 20.0)));
        fake.reject(RejectReason::Busy).await;
        let command = next(&mut fake).await;
        assert!(is_manual_stop(&command), "{command:?}");
        fake.reject(RejectReason::Busy).await;
        // Retried until accepted.
        let command = next(&mut fake).await;
        assert!(is_manual_stop(&command), "{command:?}");
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            s.stop_unconfirmed.is_none() && logged_text(s, "stop accepted")
        })
        .await;
        fake.expect_no_command(Duration::from_millis(150)).await;
    }

    #[tokio::test]
    async fn move_in_fault_is_sent_and_rejection_shown() {
        let (controller, mut fake, _) = ready(Mode::Fault).await;
        let _alive = alive(&controller);
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert_eq!(rate(&next(&mut fake).await), Some((2.0, 0.0)));
        fake.reject(RejectReason::WrongMode).await;
        wait_snapshot(&controller, |s| {
            s.jog.held.is_empty()
                && s.log
                    .iter()
                    .any(|e| e.kind == LogKind::Rejected && e.text.contains("WrongMode"))
        })
        .await;
        // Nothing was moving before: no stop follows the rejection.
        fake.expect_no_command(Duration::from_millis(100)).await;
    }
}

mod track {
    use super::jog::{
        alive, hold_az_plus, is_manual_stop, jog_then_unconfirmed_stop, logged_text, rate,
        refused_until_the_stop_is_confirmed,
    };
    use super::*;
    use ground_core::tracker::{TrackEnd, TrackPhase};
    use starfinder_proto::{AxisState, ManualMove, TrajectoryPoint, manual_move};

    /// Telemetry in `mode`: measured az 10, el 20, setpoint `setpoint`.
    fn telemetry(mode: Mode, time_us: u64, setpoint: Option<(f32, f32)>) -> Telemetry {
        let axis = |angle: f32, setpoint: Option<f32>| AxisState {
            angle_deg: angle,
            setpoint_deg: setpoint,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            mode: mode as i32,
            az: Some(axis(10.0, setpoint.map(|s| s.0))),
            el: Some(axis(20.0, setpoint.map(|s| s.1))),
            ..Default::default()
        }
    }

    /// Connected, with Hold telemetry (measured az 10, el 20) received.
    async fn ready() -> (ControllerHandle, Fake, u16) {
        let (controller, fake, port) = connected().await;
        send_telemetry_to(port, telemetry(Mode::Hold, 1_000_000, None)).await;
        wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
        (controller, fake, port)
    }

    pub(super) fn appended(command: &request::Command) -> Option<&[TrajectoryPoint]> {
        match command {
            request::Command::TrajectoryAppend(append) => Some(&append.points),
            _ => None,
        }
    }

    /// Accepts the tracker's start: the clearing abort, the appends, `TrajectoryStart`.
    /// The points uploaded, in order.
    pub(super) async fn accept_track_start(fake: &mut Fake) -> Vec<TrajectoryPoint> {
        assert!(is_abort(&next(fake).await));
        fake.accept().await;
        let mut points = Vec::new();
        loop {
            let command = next(fake).await;
            fake.accept().await;
            match appended(&command) {
                Some(batch) => points.extend_from_slice(batch),
                None => {
                    assert!(
                        matches!(command, request::Command::TrajectoryStart(_)),
                        "{command:?}"
                    );
                    assert!(!points.is_empty());
                    return points;
                }
            }
        }
    }

    /// Starts a 1 °/s az sweep and waits until the controller shows it tracking.
    async fn start_sweep(controller: &ControllerHandle, fake: &mut Fake) -> Vec<TrajectoryPoint> {
        controller.send(Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        });
        let points = accept_track_start(fake).await;
        wait_snapshot(controller, |s| {
            s.track
                .as_ref()
                .is_some_and(|t| t.phase == TrackPhase::Tracking)
        })
        .await;
        points
    }

    #[tokio::test]
    async fn track_sweep_starts_a_tracker_from_the_measured_position() {
        let (controller, mut fake, _) = ready().await;
        let points = start_sweep(&controller, &mut fake).await;
        // The first point lies the margin (200 ms) ahead: 10 + 1 °/s × 0.2 s.
        let first = points[0].az_deg as f64;
        assert!((first - 10.2).abs() < 0.5, "first az {first}");
        assert!((points[0].el_deg as f64 - 20.0).abs() < 1e-3);
        let snapshot = controller.snapshot().borrow().clone();
        assert_eq!(snapshot.last_track_end, None);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn nudge_replaces_the_path_with_an_offset() {
        let (controller, mut fake, _) = ready().await;
        let points = start_sweep(&controller, &mut fake).await;
        controller.send(Intent::Nudge {
            daz_deg: 0.5,
            del_deg: 0.0,
        });
        let command = next(&mut fake).await;
        fake.accept().await;
        let splice = appended(&command).expect("a splice append");
        let mut compared = 0;
        for point in splice {
            if let Some(original) = points.iter().find(|p| p.t_us == point.t_us) {
                let daz = point.az_deg as f64 - original.az_deg as f64;
                assert!((daz - 0.5).abs() < 1e-3, "az offset {daz}");
                assert!((point.el_deg - original.el_deg).abs() < 1e-3);
                compared += 1;
            }
        }
        assert!(compared > 0, "no splice point on the original grid");
    }

    #[tokio::test]
    async fn jog_during_own_track_stops_it_then_moves() {
        let (controller, mut fake, _) = ready().await;
        let _alive = alive(&controller);
        start_sweep(&controller, &mut fake).await;
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(rate(&next(&mut fake).await), Some((2.0, 0.0)));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.track.is_none()).await;
        assert_eq!(snapshot.last_track_end, Some(TrackEnd::Stopped));
        assert_eq!(snapshot.jog.held, [Dir::AzPlus]);
    }

    #[tokio::test]
    async fn disconnect_during_track_stops_it() {
        let (controller, mut fake, _) = ready().await;
        start_sweep(&controller, &mut fake).await;
        controller.send(Intent::Disconnect);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        // The session is closed.
        let closed = timeout(WAIT, fake.try_next_command()).await;
        assert!(matches!(closed, Ok(None)), "{closed:?}");
        let snapshot = wait_snapshot(&controller, |s| {
            s.connection == ConnectionView::Disconnected
        })
        .await;
        assert_eq!(snapshot.track, None);
        assert_eq!(snapshot.last_track_end, Some(TrackEnd::Stopped));
    }

    #[tokio::test]
    async fn track_end_is_published() {
        let (controller, mut fake, port) = ready().await;
        start_sweep(&controller, &mut fake).await;
        let time_us = fake.clock_us + 1_000;
        send_telemetry_to(port, telemetry(Mode::Trajectory, time_us, None)).await;
        send_telemetry_to(port, telemetry(Mode::Hold, time_us + 100_000, None)).await;
        let snapshot = wait_snapshot(&controller, |s| s.last_track_end.is_some()).await;
        assert_eq!(
            snapshot.last_track_end,
            Some(TrackEnd::TelescopeEnded { mode: Mode::Hold })
        );
        assert_eq!(snapshot.track, None);
        // Nothing is stopped: the telescope ended the track.
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn stop_during_track_stops_the_tracker() {
        let (controller, mut fake, _) = ready().await;
        start_sweep(&controller, &mut fake).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.track.is_none()).await;
        assert_eq!(snapshot.last_track_end, Some(TrackEnd::Stopped));
        assert!(logged_text(&snapshot, "stop: track stop"));
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn track_sweep_is_refused_while_a_jog_is_held() {
        let (controller, mut fake, _) = ready().await;
        let _alive = alive(&controller);
        controller.send(Intent::JogPressed(Dir::AzPlus));
        assert_eq!(rate(&next(&mut fake).await), Some((2.0, 0.0)));
        fake.accept().await;
        controller.send(Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        });
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "track: release the jog first")
        })
        .await;
        assert_eq!(snapshot.track, None);
        assert_eq!(snapshot.jog.held, [Dir::AzPlus]);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn a_rejected_track_start_is_shown() {
        let (controller, mut fake, _) = ready().await;
        controller.send(Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        });
        assert!(is_abort(&next(&mut fake).await));
        fake.reject(RejectReason::Busy).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.track.is_none() && logged_text(s, "track not started")
        })
        .await;
        assert_eq!(snapshot.last_track_end, None);
    }

    fn sweep() -> Intent {
        Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        }
    }

    #[tokio::test]
    async fn track_sweep_is_refused_while_a_stop_is_unconfirmed() {
        let (controller, mut fake, _) = ready().await;
        let _alive = alive(&controller);
        jog_then_unconfirmed_stop(&controller, &mut fake).await;
        refused_until_the_stop_is_confirmed(&controller, &mut fake, sweep(), "track").await;
        assert_eq!(controller.snapshot().borrow().track, None);
    }

    #[tokio::test]
    async fn a_failed_track_start_after_a_rate_jog_stops() {
        let (controller, mut fake, _) = ready().await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        // Released and a sweep asked for in one go: the sweep replaces the stop, which may
        // never have been sent.
        controller.send(Intent::JogReleased(Dir::AzPlus));
        controller.send(sweep());
        let mut command = next(&mut fake).await;
        if is_manual_stop(&command) {
            fake.accept().await;
            command = next(&mut fake).await;
        }
        // The start's clearing abort is refused: the jog may still drive the mount.
        assert!(is_abort(&command), "{command:?}");
        fake.reject(RejectReason::Busy).await;
        // A stop follows: manual, or an abort if the stop before was accepted after all.
        let command = next(&mut fake).await;
        assert!(
            is_manual_stop(&command) || is_abort(&command),
            "{command:?}"
        );
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            s.track.is_none() && logged_text(s, "track not started")
        })
        .await;
        fake.expect_no_command(Duration::from_millis(150)).await;
    }

    #[tokio::test]
    async fn step_target_resets_after_the_apps_track_ends() {
        use starfinder_proto::manual_move::Move;
        let (controller, mut fake, port) = ready().await;
        controller.send(Intent::GoTo {
            az_deg: 11.0,
            el_deg: 20.0,
        });
        let command = next(&mut fake).await;
        assert!(matches!(
            command,
            request::Command::ManualMove(ManualMove {
                r#move: Some(Move::GoTo(_))
            })
        ));
        fake.accept().await;
        wait_snapshot(&controller, |s| s.jog.step_target == Some((11.0, 20.0))).await;

        start_sweep(&controller, &mut fake).await;
        // The telescope ends the track in Manual (another client's move). Manual telemetry
        // alone keeps the step target; only the end of this app's track resets it.
        let time_us = fake.clock_us + 1_000;
        let target = Some((11.0, 20.0));
        send_telemetry_to(port, telemetry(Mode::Trajectory, time_us, target)).await;
        let elsewhere = Some((50.0, 30.0));
        let manual = telemetry(Mode::Manual, time_us + 100_000, elsewhere);
        send_telemetry_to(port, manual).await;
        let snapshot = wait_snapshot(&controller, |s| s.last_track_end.is_some()).await;
        assert_eq!(snapshot.jog.step_target, None);

        controller.send(Intent::JogMode(JogMode::Step));
        controller.send(Intent::Step(Dir::AzPlus));
        let command = next(&mut fake).await;
        let Some(manual_move::Move::GoTo(angle)) = (match command {
            request::Command::ManualMove(ManualMove { r#move }) => r#move,
            _ => None,
        }) else {
            panic!("not a go-to: {command:?}")
        };
        assert_eq!((angle.az_deg, angle.el_deg), (51.0, 30.0));
        fake.accept().await;
        assert!(!is_manual_stop(&command));
    }

    #[tokio::test]
    async fn series_follow_telemetry_and_the_path() {
        let (controller, mut fake, port) = ready().await;
        start_sweep(&controller, &mut fake).await;
        let mut time_us = fake.clock_us;
        for _ in 0..3 {
            time_us += 100_000;
            send_telemetry_to(
                port,
                telemetry(Mode::Trajectory, time_us, Some((10.0, 20.0))),
            )
            .await;
        }
        let snapshot = wait_snapshot(&controller, |s| !s.series.az.path.is_empty()).await;
        let az = &snapshot.series.az;
        assert_eq!(az.measured.last().map(|p| p[0]), Some(0.0));
        assert!(!az.setpoint.is_empty() && !az.error.is_empty());
        let path = az.path.last().unwrap()[1];
        assert!((path - 10.0).abs() < 1.0, "path az {path}");
    }

    /// Accepts a splice's appends (one batch or more); its points.
    pub(super) async fn accept_splice(fake: &mut Fake) -> Vec<TrajectoryPoint> {
        let mut points = Vec::new();
        let mut command = next(fake).await;
        loop {
            let batch = appended(&command).expect("a splice append");
            points.extend_from_slice(batch);
            fake.accept().await;
            match timeout(Duration::from_millis(100), fake.try_next_command()).await {
                Ok(Some(more)) => command = more,
                _ => return points,
            }
        }
    }

    /// The telescope clock now, by the controller's time sync.
    pub(super) fn telescope_now(controller: &ControllerHandle) -> u64 {
        let estimate = controller.snapshot().borrow().time_sync.unwrap();
        estimate.to_telescope_us(std::time::SystemTime::now())
    }

    /// Sends telemetry in `mode` stamped `ago_ms` before the telescope's now, oldest first,
    /// and waits until the controller has the newest. The stamps sent.
    async fn send_past(
        controller: &ControllerHandle,
        port: u16,
        mode: Mode,
        ago_ms: &[u64],
    ) -> Vec<u64> {
        let now = telescope_now(controller);
        let times: Vec<u64> = ago_ms.iter().map(|ms| now - ms * 1_000).collect();
        // One at a time: the session's state keeps only the newest sample, so a burst
        // could reach the controller as its last sample alone.
        for &time_us in &times {
            send_telemetry_to(port, telemetry(mode, time_us, Some((10.0, 20.0)))).await;
            wait_snapshot(controller, |s| {
                s.telemetry
                    .as_ref()
                    .is_some_and(|t| t.telescope_time_us == time_us)
            })
            .await;
        }
        times
    }

    fn ys(series: &[[f64; 2]]) -> Vec<f64> {
        series.iter().map(|p| p[1]).collect()
    }

    /// Three path (and error) points, then the break of the sample after the track.
    fn plotted_then_break(snapshot: &Snapshot) {
        for series in [&snapshot.series.az.path, &snapshot.series.az.error] {
            let ys = ys(series);
            assert_eq!(ys.len(), 4, "{ys:?}");
            assert!(ys[..3].iter().all(|y| y.is_finite()), "{ys:?}");
            assert!(ys[3].is_nan(), "{ys:?}");
        }
    }

    #[tokio::test]
    async fn path_and_error_stay_plotted_after_a_stopped_track() {
        let (controller, mut fake, port) = ready().await;
        start_sweep(&controller, &mut fake).await;
        tokio::time::sleep(Duration::from_millis(100)).await;
        send_past(&controller, port, Mode::Trajectory, &[30, 20, 10]).await;
        wait_snapshot(&controller, |s| s.series.az.path.len() == 3).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| s.last_track_end == Some(TrackEnd::Stopped)).await;
        tokio::time::sleep(Duration::from_millis(20)).await;
        send_past(&controller, port, Mode::Hold, &[0]).await;
        // The first sample (before the track), three during it, one after.
        let snapshot = wait_snapshot(&controller, |s| s.series.az.measured.len() == 5).await;
        plotted_then_break(&snapshot);
    }

    #[tokio::test]
    async fn path_and_error_stay_plotted_after_a_completed_track() {
        let (controller, mut fake, port) = ready().await;
        controller.send(Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: Some(Duration::from_millis(500)),
        });
        accept_track_start(&mut fake).await;
        wait_snapshot(&controller, |s| {
            s.track
                .as_ref()
                .is_some_and(|t| t.phase == TrackPhase::Finishing)
        })
        .await;
        tokio::time::sleep(Duration::from_millis(100)).await;
        send_past(&controller, port, Mode::Trajectory, &[30, 20, 10]).await;
        wait_snapshot(&controller, |s| s.series.az.path.len() == 3).await;
        // Past the path's end, the telescope holds: the track completed.
        tokio::time::sleep(Duration::from_millis(500)).await;
        send_past(&controller, port, Mode::Hold, &[0]).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.last_track_end.is_some() && s.series.az.measured.len() == 5
        })
        .await;
        assert_eq!(snapshot.last_track_end, Some(TrackEnd::Completed));
        plotted_then_break(&snapshot);
    }

    #[tokio::test]
    async fn a_nudge_moves_the_path_only_from_then_on() {
        let (controller, mut fake, port) = ready().await;
        start_sweep(&controller, &mut fake).await;
        tokio::time::sleep(Duration::from_millis(100)).await;
        let before = send_past(&controller, port, Mode::Trajectory, &[30, 20, 10]).await;
        let snapshot = wait_snapshot(&controller, |s| s.series.az.path.len() == 3).await;
        let old = ys(&snapshot.series.az.path);

        controller.send(Intent::Nudge {
            daz_deg: 0.5,
            del_deg: 0.0,
        });
        assert!(!accept_splice(&mut fake).await.is_empty());
        wait_snapshot(&controller, |s| logged_text(s, "nudge accepted")).await;
        tokio::time::sleep(Duration::from_millis(50)).await;
        let after = send_past(&controller, port, Mode::Trajectory, &[20, 10]).await;
        let snapshot = wait_snapshot(&controller, |s| s.series.az.path.len() == 5).await;
        let new = ys(&snapshot.series.az.path);

        // The samples before the nudge keep their path (up to time sync drift).
        for (old, new) in old.iter().zip(&new) {
            assert!((new - old).abs() < 5e-3, "past path moved: {old} → {new}");
        }
        // The samples after it are 0.5° above the old path's continuation at 1 °/s.
        let last_before = *before.last().unwrap();
        for (i, time_us) in after.iter().enumerate() {
            let continued = new[2] + (time_us - last_before) as f64 / 1e6;
            let offset = new[3 + i] - continued;
            assert!((offset - 0.5).abs() < 1e-3, "offset {offset}");
        }
    }

    #[tokio::test]
    async fn a_nudge_without_a_clear_answer_is_taken_as_applied() {
        use starfinder_proto::{HelloReply, response};
        let (controller, mut fake, _) = ready().await;
        start_sweep(&controller, &mut fake).await;
        controller.send(Intent::Nudge {
            daz_deg: 0.5,
            del_deg: 0.0,
        });
        let command = next(&mut fake).await;
        assert!(appended(&command).is_some(), "{command:?}");
        // An answer the session cannot read: the splice may have been applied.
        fake.reply(response::Result::Hello(HelloReply::default()))
            .await;
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "nudge may have been applied")
        })
        .await;
        let entry = snapshot
            .log
            .iter()
            .find(|e| e.text.contains("nudge may have been applied"))
            .unwrap();
        assert_eq!(entry.kind, LogKind::Warning);
        assert!(entry.text.contains("offset az +0.500"), "{}", entry.text);
        assert!(!logged_text(&snapshot, "not accepted"));
    }

    #[tokio::test]
    async fn a_failed_nudge_is_not_sent_along_with_the_next() {
        let (controller, mut fake, _) = ready().await;
        let points = start_sweep(&controller, &mut fake).await;
        // Finite, but not as the f32 the telescope takes: the tracker refuses the path and
        // keeps following the old one.
        controller.send(Intent::Nudge {
            daz_deg: 1e39,
            del_deg: 0.0,
        });
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "not accepted")).await;
        assert!(snapshot.track.is_some());
        fake.expect_no_command(Duration::from_millis(50)).await;

        controller.send(Intent::Nudge {
            daz_deg: 0.5,
            del_deg: 0.0,
        });
        let splice = accept_splice(&mut fake).await;
        let original = points.iter().find(|p| p.t_us == splice[0].t_us).unwrap();
        let daz = splice[0].az_deg as f64 - original.az_deg as f64;
        assert!((daz - 0.5).abs() < 1e-3, "az offset {daz}");
        wait_snapshot(&controller, |s| {
            logged_text(s, "nudge accepted: offset az +0.500")
        })
        .await;
    }
}

mod pointing {
    use super::jog::{alive, hold_az_plus, is_manual_stop, logged_text};
    use super::track::{accept_splice, accept_track_start, appended, telescope_now};
    use super::*;
    use ephemeris::{Body, Ephemeris, Meeus, Observer, Target};
    use ground_core::pointing::model::{HardIronFit, Orientation};
    use ground_core::pointing::{
        AxisOffset, ELEVATION_MARGIN_DEG, FIRMWARE_DEFAULT_LIMITS, MAX_ELEVATION_DEG, Oriented,
        Sides, Turn, plan_end,
    };
    use ground_core::tracker::TrackPhase;
    use starfinder_proto::{
        AxisState, Config, ConfigGetReply, GpsFix, ManualMove, manual_move, response,
    };
    use std::time::UNIX_EPOCH;

    /// A place, and a body there that is between 25° and 65° up now and stays reachable for
    /// an hour.
    pub(super) struct Site {
        pub(super) observer: Observer,
        pub(super) target: Target,
    }

    pub(super) fn site() -> Site {
        let now = SystemTime::now();
        for lat_deg in [0.0, 40.0, -40.0] {
            for lon in (-180..180).step_by(15) {
                let observer = Observer {
                    lat_deg,
                    lon_deg: f64::from(lon),
                    alt_m: 0.0,
                };
                for target in Body::ALL.map(Target::Body) {
                    let el = Meeus.apparent(target, now, &observer).el_deg;
                    let stays = || {
                        plan_end(&Meeus, target, &observer, now, &FIRMWARE_DEFAULT_LIMITS)
                            .is_none_or(|end| end > now + Duration::from_secs(3600))
                    };
                    if (25.0..65.0).contains(&el) && stays() {
                        return Site { observer, target };
                    }
                }
            }
        }
        panic!("no body up anywhere");
    }

    fn unix_ms(t: SystemTime) -> i64 {
        i64::try_from(t.duration_since(UNIX_EPOCH).unwrap().as_millis()).unwrap()
    }

    /// Hold telemetry at `time_us` with a fresh fix at `observer` (UTC now), the axes at az
    /// 100.25 el 40.5, epoch 0, outputs off.
    pub(super) fn fixed(time_us: u64, observer: Observer) -> Telemetry {
        let axis = |angle: f32| AxisState {
            angle_deg: angle,
            feedback_ok: true,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            az: Some(axis(100.25)),
            el: Some(axis(40.5)),
            gps: Some(GpsFix {
                lat_deg: observer.lat_deg,
                lon_deg: observer.lon_deg,
                alt_m: observer.alt_m as f32,
                utc_unix_ms: unix_ms(SystemTime::now()),
                age_us: 0,
            }),
            ..Default::default()
        }
    }

    /// Sends `telemetry` and waits until the controller has it.
    pub(super) async fn send(controller: &ControllerHandle, port: u16, telemetry: Telemetry) {
        let time_us = telemetry.telescope_time_us;
        send_telemetry_to(port, telemetry).await;
        wait_snapshot(controller, |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.telescope_time_us == time_us)
        })
        .await;
    }

    pub(super) fn oriented(observer: Observer) -> Oriented {
        Oriented {
            orientation: Orientation {
                base_heading_deg: 0.0,
                base_pitch_deg: 0.0,
                base_roll_deg: 0.0,
                el_offset_deg: 0.0,
            },
            fit: HardIronFit {
                bias_ut: [0.0; 3],
                axis_in_tube: [0.0, 0.0, 1.0],
                residual_ut: 0.3,
            },
            accel_spread_g: 0.001,
            mag_spread_ut: 0.2,
            observer,
            declination_deg: 0.0,
            epochs: (0, 0),
            at: SystemTime::now(),
        }
    }

    pub(super) fn is_oriented(snapshot: &Snapshot) -> bool {
        matches!(
            snapshot.pointing.orientation,
            OrientationView::Oriented { .. }
        )
    }

    /// Connected and time-synced, with a fresh fix received.
    async fn fix_ready(observer: Observer) -> (ControllerHandle, Fake, u16) {
        let (controller, fake, port) = connected().await;
        wait_snapshot(&controller, |s| s.time_sync.is_some()).await;
        send(
            &controller,
            port,
            fixed(telescope_now(&controller), observer),
        )
        .await;
        (controller, fake, port)
    }

    /// `fix_ready`, then oriented (without the procedure) with `sync`.
    async fn oriented_ready(
        observer: Observer,
        sync: Option<AxisOffset>,
    ) -> (ControllerHandle, Fake, u16) {
        let (controller, fake, port) = fix_ready(observer).await;
        controller.send(Intent::TestPointing {
            oriented: Box::new(oriented(observer)),
            limits: FIRMWARE_DEFAULT_LIMITS,
            sync,
            sync_sides: None,
        });
        wait_snapshot(&controller, |s| is_oriented(s)).await;
        (controller, fake, port)
    }

    /// Goes to `body` and waits until the controller shows it tracked; the points uploaded.
    async fn go_to(
        controller: &ControllerHandle,
        fake: &mut Fake,
        target: Target,
    ) -> Vec<starfinder_proto::TrajectoryPoint> {
        controller.send(Intent::GoToTarget(target));
        let points = accept_track_start(fake).await;
        wait_snapshot(controller, |s| {
            s.pointing.tracking == Some(target)
                && s.track
                    .as_ref()
                    .is_some_and(|t| t.phase == TrackPhase::Tracking)
        })
        .await;
        points
    }

    /// An angle step in (-180, 180].
    fn wrap_180(deg: f64) -> f64 {
        180.0 - (180.0 - deg).rem_euclid(360.0)
    }

    /// How far `point` is from `body`'s place plus `offset` at its time, on each axis.
    fn off_body(
        controller: &ControllerHandle,
        site: &Site,
        point: &starfinder_proto::TrajectoryPoint,
        offset: AxisOffset,
    ) -> (f64, f64) {
        let estimate = controller.snapshot().borrow().time_sync.unwrap();
        let place = Meeus.apparent(site.target, estimate.to_utc(point.t_us), &site.observer);
        (
            wrap_180(f64::from(point.az_deg) - place.az_deg - offset.az_deg),
            f64::from(point.el_deg) - place.el_deg - offset.el_deg,
        )
    }

    #[tokio::test]
    async fn star_rows_are_reachable_only_and_sorted_by_name() {
        let site = site();
        let (controller, _fake, _) = fix_ready(site.observer).await;
        let snapshot = wait_snapshot(&controller, |s| !s.pointing.stars.is_empty()).await;
        let reach = FIRMWARE_DEFAULT_LIMITS.horizon_limit_deg + ELEVATION_MARGIN_DEG;
        let rows = &snapshot.pointing.stars;
        for row in rows {
            assert!(row.reachable, "{row:?}");
            assert!((reach..=MAX_ELEVATION_DEG).contains(&row.el_deg), "{row:?}");
            assert!(matches!(row.target, Target::Star(_)));
            assert_eq!(row.magnitude, row.target.magnitude());
            assert!(row.magnitude.is_some());
        }
        let names: Vec<String> = rows
            .iter()
            .map(|r| r.target.name().to_lowercase())
            .collect();
        assert!(names.windows(2).all(|w| w[0] <= w[1]), "{names:?}");
        let expected = Target::stars()
            .filter(|&t| {
                let el_deg = Meeus.apparent(t, SystemTime::now(), &site.observer).el_deg;
                (reach..=MAX_ELEVATION_DEG).contains(&el_deg)
            })
            .count();
        assert!(
            rows.len().abs_diff(expected) <= 1,
            "{} vs {expected}",
            rows.len()
        );
        // The bodies stay all six.
        assert_eq!(snapshot.pointing.targets.len(), Body::ALL.len());
    }

    #[tokio::test]
    async fn star_rows_clear_without_a_fix() {
        let site = site();
        let (controller, _fake, port) = fix_ready(site.observer).await;
        wait_snapshot(&controller, |s| !s.pointing.stars.is_empty()).await;
        let mut lost = fixed(telescope_now(&controller), site.observer);
        lost.gps = None;
        send(&controller, port, lost).await;
        let snapshot = wait_snapshot(&controller, |s| s.pointing.stars.is_empty()).await;
        assert!(snapshot.pointing.targets.is_empty());
    }

    /// A star that never sets from 40°N: Polaris, its altitude the latitude give or take 1°.
    fn polaris_site() -> Site {
        Site {
            observer: Observer {
                lat_deg: 40.0,
                lon_deg: 0.0,
                alt_m: 0.0,
            },
            target: Target::find("Polaris").unwrap(),
        }
    }

    #[tokio::test]
    async fn go_to_a_circumpolar_star_tracks_without_end() {
        let site = polaris_site();
        let (controller, mut fake, _) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        let snapshot = controller.snapshot().borrow().clone();
        assert_eq!(snapshot.pointing.tracking, Some(site.target));
        assert!(logged_text(&snapshot, "go to Polaris"));
        assert!(logged_text(&snapshot, "without end"));
        assert!(!logged_text(&snapshot, "until it leaves"));
        assert!(!logged_text(&snapshot, "left the telescope's reach"));
    }

    /// A place where Jupiter is about 85° up now: near the zenith, above the mount's reach.
    fn overhead_site() -> Site {
        let now = SystemTime::now();
        let target = Target::Body(Body::Jupiter);
        for lat in (-34..=34).step_by(2) {
            for lon in (-180..180).step_by(2) {
                let observer = Observer {
                    lat_deg: f64::from(lat),
                    lon_deg: f64::from(lon),
                    alt_m: 0.0,
                };
                let el_deg = Meeus.apparent(target, now, &observer).el_deg;
                if (83.0..87.0).contains(&el_deg) {
                    return Site { observer, target };
                }
            }
        }
        panic!("Jupiter is overhead nowhere");
    }

    #[tokio::test]
    async fn a_target_above_the_reach_is_refused() {
        let site = overhead_site();
        let (controller, mut fake, _) = oriented_ready(site.observer, None).await;
        let snapshot = wait_snapshot(&controller, |s| !s.pointing.targets.is_empty()).await;
        let row = snapshot
            .pointing
            .targets
            .iter()
            .find(|r| r.target == site.target);
        assert!(!row.unwrap().reachable, "{row:?}");
        controller.send(Intent::GoToTarget(site.target));
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "higher than the telescope can reach")
        })
        .await;
        assert!(snapshot.track.is_none());
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn sync_label_names_the_star() {
        let site = polaris_site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        settle(&controller, port, site.observer).await;
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "sync on Polaris")).await;
        assert!(logged_text(&snapshot, "go to Polaris"));
    }

    #[tokio::test]
    async fn sync_without_a_track_says_there_is_no_target() {
        let site = site();
        let (controller, _fake, _) = oriented_ready(site.observer, None).await;
        controller.send(Intent::Sync);
        wait_snapshot(&controller, |s| logged_text(s, "not following a target")).await;
    }

    #[tokio::test]
    async fn go_to_body_without_orientation_is_refused() {
        let site = site();
        let (controller, mut fake, _) = fix_ready(site.observer).await;
        controller.send(Intent::GoToTarget(site.target));
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "not oriented")).await;
        assert!(snapshot.track.is_none());
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn orient_without_gps_fix_is_refused() {
        let (controller, mut fake, port) = connected().await;
        wait_snapshot(&controller, |s| s.time_sync.is_some()).await;
        send(&controller, port, hold(telescope_now(&controller))).await;
        controller.send(Intent::Orient);
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "no GPS fix")).await;
        assert!(matches!(
            snapshot.pointing.orientation,
            OrientationView::NotOriented { .. }
        ));
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn utc_warning_when_gps_is_five_seconds_off() {
        let site = site();
        let (controller, _fake, port) = fix_ready(site.observer).await;
        assert_eq!(controller.snapshot().borrow().pointing.utc_warning, None);
        let mut ahead = fixed(telescope_now(&controller), site.observer);
        ahead.gps.as_mut().unwrap().utc_unix_ms += 5_000;
        send(&controller, port, ahead).await;
        let snapshot = controller.snapshot().borrow().clone();
        let warning = snapshot.pointing.utc_warning.as_deref().unwrap_or("");
        assert!(warning.contains("5.0 s"), "{warning:?}");
    }

    #[tokio::test]
    async fn epoch_change_discards_orientation_and_stops_the_sky_track() {
        let site = site();
        let sync = AxisOffset {
            az_deg: 0.5,
            el_deg: -0.25,
        };
        let (controller, mut fake, port) = oriented_ready(site.observer, Some(sync)).await;
        go_to(&controller, &mut fake, site.target).await;

        let mut lost = fixed(telescope_now(&controller), site.observer);
        lost.az.as_mut().unwrap().epoch = 1;
        send_telemetry_to(port, lost).await;
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.track.is_none()).await;
        let OrientationView::NotOriented { reason } = &snapshot.pointing.orientation else {
            panic!("{:?}", snapshot.pointing.orientation)
        };
        assert_eq!(
            reason.as_deref(),
            Some("axis turn count lost — orient again")
        );
        assert_eq!(snapshot.pointing.sync, None);
        assert_eq!(snapshot.pointing.tracking, None);
        assert!(logged_text(
            &snapshot,
            "axis turn count lost — orient again"
        ));

        controller.send(Intent::GoToTarget(site.target));
        wait_snapshot(&controller, |s| logged_text(s, "not oriented")).await;
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn stop_cancels_orient_and_stops_the_mount() {
        let site = site();
        let (controller, mut fake, _) = fix_ready(site.observer).await;
        controller.send(Intent::Orient);
        let command = next(&mut fake).await;
        assert!(
            matches!(command, request::Command::ConfigGet(_)),
            "{command:?}"
        );
        fake.reply(response::Result::ConfigGet(ConfigGetReply {
            config: Some(Config::default()),
        }))
        .await;
        let command = next(&mut fake).await;
        let request::Command::ManualMove(ManualMove {
            r#move: Some(manual_move::Move::Rate(_)),
        }) = command
        else {
            panic!("not the spin: {command:?}")
        };
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            matches!(s.pointing.orientation, OrientationView::Orienting(_))
        })
        .await;

        controller.send(Intent::Stop);
        // The procedure's own stop and the Stop's, in either order.
        assert!(is_manual_stop(&next(&mut fake).await));
        fake.accept().await;
        while let Ok(Some(command)) =
            timeout(Duration::from_millis(200), fake.try_next_command()).await
        {
            assert!(is_manual_stop(&command), "{command:?}");
            fake.accept().await;
        }
        let snapshot = wait_snapshot(&controller, |s| {
            matches!(s.pointing.orientation, OrientationView::NotOriented { .. })
                && s.stop_unconfirmed.is_none()
        })
        .await;
        assert!(logged_text(&snapshot, "orient cancelled"));
    }

    #[tokio::test]
    async fn go_to_body_follows_it_with_the_sync() {
        let site = site();
        let sync = AxisOffset {
            az_deg: 0.5,
            el_deg: -0.25,
        };
        let (controller, mut fake, _) = oriented_ready(site.observer, Some(sync)).await;
        let points = go_to(&controller, &mut fake, site.target).await;
        // After the landing; the level base's axis angles are the sky's; f32 points.
        let (daz, del) = off_body(&controller, &site, points.last().unwrap(), sync);
        assert!(
            daz.abs() < 1e-3 && del.abs() < 1e-3,
            "off by az {daz} el {del}"
        );
    }

    /// Waits until the axes should rest on the path of the go-to or nudge before; the fake
    /// answers the idle Pings meanwhile.
    async fn landed(controller: &ControllerHandle, fake: &mut Fake) {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(20);
        while controller.snapshot().borrow().pointing.landing {
            assert!(tokio::time::Instant::now() < deadline, "not landed");
            fake.expect_no_command(Duration::from_millis(100)).await;
        }
    }

    /// The way `site`'s target turns the level mount's axes now, as signs.
    fn turns(site: &Site) -> (f64, f64) {
        let now = SystemTime::now();
        let at = |t| Meeus.apparent(site.target, t, &site.observer);
        let (a, b) = (at(now), at(now + Duration::from_secs(30)));
        (
            wrap_180(b.az_deg - a.az_deg).signum(),
            (b.el_deg - a.el_deg).signum(),
        )
    }

    /// Hold telemetry with the axes on `site`'s target now.
    fn on_target(controller: &ControllerHandle, site: &Site) -> Telemetry {
        let place = Meeus.apparent(site.target, SystemTime::now(), &site.observer);
        let mut sample = fixed(telescope_now(controller), site.observer);
        sample.az.as_mut().unwrap().angle_deg = place.az_deg as f32;
        sample.el.as_mut().unwrap().angle_deg = place.el_deg as f32;
        sample
    }

    fn assert_off(got: (f64, f64), want: (f64, f64)) {
        let off = (got.0 - want.0).abs().max((got.1 - want.1).abs());
        assert!(off < 1e-3, "off by {got:?}, not {want:?}");
    }

    const NO_OFFSET: AxisOffset = AxisOffset {
        az_deg: 0.0,
        el_deg: 0.0,
    };

    #[tokio::test]
    async fn go_to_overshoots_then_lands_on_the_side_of_motion() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        send(&controller, port, on_target(&controller, &site)).await;
        let points = go_to(&controller, &mut fake, site.target).await;
        let (az, el) = turns(&site);
        let first = off_body(&controller, &site, &points[0], NO_OFFSET);
        assert_off(first, (-0.9 * az, -0.9 * el));
        let last = off_body(&controller, &site, points.last().unwrap(), NO_OFFSET);
        assert_off(last, (0.0, 0.0));
    }

    /// Following a target, at rest on it, with centring on its way: live view is on, and no frame
    /// has arrived.
    async fn centring() -> (ControllerHandle, Fake, u16) {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        // Resting on the path, as the telescope reports it while tracking.
        let mut sample = on_target(&controller, &site);
        sample.mode = Mode::Trajectory as i32;
        for axis in [&mut sample.az, &mut sample.el].into_iter().flatten() {
            axis.setpoint_deg = Some(axis.angle_deg);
        }
        send(&controller, port, sample).await;
        controller.send(Intent::Centre);
        let command = next(&mut fake).await;
        let on = matches!(&command, request::Command::LiveView(live_view) if live_view.enabled);
        assert!(on, "{command:?}");
        fake.accept().await;
        wait_snapshot(&controller, |s| s.centring() && s.camera.live_view_on).await;
        (controller, fake, port)
    }

    fn nudge_up() -> Intent {
        Intent::Nudge {
            daz_deg: 0.0,
            del_deg: 0.1,
        }
    }

    #[tokio::test]
    async fn centring_says_why_it_cannot_start() {
        let site = site();
        let (controller, mut fake, _) = oriented_ready(site.observer, None).await;
        let failed = |s: &Snapshot, why: &str| matches!(&s.pointing.centre, CentreView::Failed(error) if error == why);
        controller.send(Intent::Centre);
        wait_snapshot(&controller, |s| failed(s, "not following a target")).await;
        go_to(&controller, &mut fake, site.target).await;
        controller.send(Intent::Centre);
        wait_snapshot(&controller, |s| failed(s, "still settling on the target")).await;
        assert!(!controller.snapshot().borrow().camera.live_view_on);
    }

    #[tokio::test]
    async fn nothing_else_moves_the_telescope_while_centring() {
        let (controller, _fake, _) = centring().await;
        let refused = "centring is running";
        for (intent, what) in [
            (nudge_up(), "nudge"),
            (Intent::Sync, "sync"),
            (Intent::ClearSync, "clear sync"),
            (Intent::Orient, "orient"),
            (
                Intent::GoTo {
                    az_deg: 0.0,
                    el_deg: 0.0,
                },
                "go-to",
            ),
        ] {
            controller.send(intent);
            wait_snapshot(&controller, |s| {
                s.log
                    .iter()
                    .any(|entry| entry.text.contains(what) && entry.text.contains(refused))
            })
            .await;
        }
        controller.send(Intent::CameraDir("/photos".into()));
        controller.send(Intent::CameraTakePhoto);
        wait_snapshot(&controller, |s| {
            s.camera.photo == PhotoStatus::Failed(refused.into())
        })
        .await;
        controller.send(Intent::Autofocus);
        let snapshot = wait_snapshot(&controller, |s| {
            matches!(&s.focus.autofocus, AutofocusView::Failed(error) if error.contains(refused))
        })
        .await;
        assert!(snapshot.centring());
        assert_eq!(snapshot.pointing.sync, None);
    }

    #[tokio::test]
    async fn cancelling_centring_leaves_the_track() {
        let (controller, mut fake, _) = centring().await;
        controller.send(Intent::CentreCancel);
        let snapshot = wait_snapshot(&controller, |s| !s.centring()).await;
        assert_eq!(snapshot.pointing.centre, CentreView::Stopped);
        assert!(snapshot.track.is_some());
        // The tracker is free for the next command.
        controller.send(nudge_up());
        accept_splice(&mut fake).await;
        wait_snapshot(&controller, |s| logged_text(s, "nudge accepted")).await;
    }

    #[tokio::test]
    async fn stop_ends_centring_and_the_track() {
        let (controller, mut fake, _) = centring().await;
        controller.send(Intent::Stop);
        loop {
            // A top-up may be on its way.
            let command = next(&mut fake).await;
            fake.accept().await;
            if is_abort(&command) {
                break;
            }
        }
        let snapshot = wait_snapshot(&controller, |s| s.track.is_none() && !s.centring()).await;
        assert!(!matches!(snapshot.pointing.centre, CentreView::Done { .. }));
        assert_eq!(snapshot.pointing.sync, None);
    }

    #[tokio::test]
    async fn turning_live_view_off_ends_centring() {
        let (controller, _fake, _) = centring().await;
        controller.send(Intent::CameraLiveView(false));
        let snapshot = wait_snapshot(&controller, |s| !s.centring()).await;
        assert_eq!(snapshot.pointing.centre, CentreView::Stopped);
        assert!(snapshot.track.is_some());
    }

    #[tokio::test]
    async fn centring_without_a_picture_fails_and_does_not_sync() {
        let (controller, _fake, _) = centring().await;
        let snapshot =
            wait_snapshot_for(Duration::from_secs(8), &controller, |s| !s.centring()).await;
        assert_eq!(
            snapshot.pointing.centre,
            CentreView::Failed("no live-view frames arrive".into())
        );
        assert_eq!(snapshot.pointing.sync, None);
        assert!(snapshot.track.is_some());
    }

    #[tokio::test]
    async fn sync_refused_while_landing() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        // Resting on the overshoot looks settled.
        settle(&controller, port, site.observer).await;
        assert!(controller.snapshot().borrow().pointing.landing);
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "still settling on the target")
        })
        .await;
        assert_eq!(snapshot.pointing.sync, None);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn nudge_lands_the_nudged_axis_only() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        send(&controller, port, on_target(&controller, &site)).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        let mut sample = on_target(&controller, &site);
        sample.mode = Mode::Trajectory as i32;
        send(&controller, port, sample).await;
        controller.send(Intent::Nudge {
            daz_deg: 0.0,
            del_deg: 0.1,
        });
        let splice = accept_splice(&mut fake).await;
        let (_, el) = turns(&site);
        let first = off_body(&controller, &site, &splice[0], NO_OFFSET);
        assert_off(first, (0.0, 0.1 - 0.9 * el));
        let last = off_body(&controller, &site, splice.last().unwrap(), NO_OFFSET);
        assert_off(last, (0.0, 0.1));
        wait_snapshot(&controller, |s| s.pointing.landing).await;
    }

    #[tokio::test]
    async fn nudge_during_a_landing_lands_both_axes() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        send(&controller, port, on_target(&controller, &site)).await;
        go_to(&controller, &mut fake, site.target).await;
        controller.send(Intent::Nudge {
            daz_deg: 0.0,
            del_deg: 0.1,
        });
        let splice = accept_splice(&mut fake).await;
        let (az, el) = turns(&site);
        let first = off_body(&controller, &site, &splice[0], NO_OFFSET);
        assert_off(first, (-0.9 * az, 0.1 - 0.9 * el));
    }

    #[tokio::test]
    async fn gear_play_is_clamped() {
        let controller = spawn();
        controller.send(Intent::SetGearPlay(AxisOffset {
            az_deg: 7.0,
            el_deg: f64::NAN,
        }));
        let want = AxisOffset {
            az_deg: 0.6,
            el_deg: 0.0,
        };
        wait_snapshot(&controller, |s| s.pointing.gear_play == want).await;
        controller.send(Intent::SetGearPlay(AxisOffset {
            az_deg: -1.0,
            el_deg: 0.25,
        }));
        let want = AxisOffset {
            az_deg: 0.0,
            el_deg: 0.25,
        };
        wait_snapshot(&controller, |s| s.pointing.gear_play == want).await;
    }

    /// Syncs on `site`'s target, then goes to it again as if it moved the other way than at the
    /// sync: the last point's distance from the synced place.
    async fn go_to_after_a_sync_on_the_other_sides(play: AxisOffset) -> ((f64, f64), Snapshot) {
        let site = site();
        let (az, el) = turns(&site);
        let turn = |sign: f64| if sign > 0.0 { Turn::Down } else { Turn::Up };
        let (controller, mut fake, _) = fix_ready(site.observer).await;
        controller.send(Intent::SetGearPlay(play));
        controller.send(Intent::TestPointing {
            oriented: Box::new(oriented(site.observer)),
            limits: FIRMWARE_DEFAULT_LIMITS,
            sync: Some(AxisOffset {
                az_deg: 0.5,
                el_deg: -0.25,
            }),
            sync_sides: Some(Sides {
                az: turn(az),
                el: turn(el),
            }),
        });
        wait_snapshot(&controller, |s| is_oriented(s)).await;
        let points = go_to(&controller, &mut fake, site.target).await;
        let sync = controller.snapshot().borrow().pointing.sync.unwrap();
        let (daz, del) = off_body(&controller, &site, points.last().unwrap(), sync);
        let snapshot = Snapshot::clone(&controller.snapshot().borrow());
        ((daz * az, del * el), snapshot)
    }

    #[tokio::test]
    async fn go_to_the_other_way_adds_the_gear_play() {
        let play = AxisOffset {
            az_deg: 0.3,
            el_deg: 0.2,
        };
        let (off, snapshot) = go_to_after_a_sync_on_the_other_sides(play).await;
        assert_off(off, (0.3, 0.2));
        assert!(!logged_text(&snapshot, "enter the gear play"));
    }

    #[tokio::test]
    async fn go_to_the_other_way_without_a_gear_play_warns() {
        let (off, snapshot) = go_to_after_a_sync_on_the_other_sides(NO_OFFSET).await;
        assert_off(off, (0.0, 0.0));
        assert!(logged_text(
            &snapshot,
            "the other way than the sync target in azimuth and elevation: enter the gear play or \
             sync again"
        ));
    }

    /// Sends Trajectory telemetry settled on az 100.25 el 40.5, wherever the body is.
    async fn settle(controller: &ControllerHandle, port: u16, observer: Observer) {
        for _ in 0..6 {
            let mut sample = fixed(telescope_now(controller), observer);
            sample.mode = Mode::Trajectory as i32;
            sample.az.as_mut().unwrap().setpoint_deg = Some(100.3);
            sample.el.as_mut().unwrap().setpoint_deg = Some(40.4);
            send(controller, port, sample).await;
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    #[tokio::test]
    async fn sync_on_settled_axes_replaces_the_path() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        settle(&controller, port, site.observer).await;
        controller.send(Intent::Sync);
        let splice = accept_splice(&mut fake).await;
        let snapshot = wait_snapshot(&controller, |s| s.pointing.sync.is_some()).await;
        let sync = snapshot.pointing.sync.unwrap();
        // The synced path goes through the measured angles.
        let (daz, del) = off_body(&controller, &site, &splice[0], sync);
        assert!(
            daz.abs() < 1e-3 && del.abs() < 1e-3,
            "off by az {daz} el {del}"
        );
        let estimate = snapshot.time_sync.unwrap();
        let place = Meeus.apparent(site.target, estimate.to_utc(splice[0].t_us), &site.observer);
        let to_measured = wrap_180(100.25 - place.az_deg - sync.az_deg);
        assert!(to_measured.abs() < 0.05, "az sync misses by {to_measured}");
        assert!((40.5 - place.el_deg - sync.el_deg).abs() < 0.05);
        assert!(logged_text(&snapshot, "following with sync offsets"));
    }

    #[tokio::test]
    async fn go_to_body_without_a_current_fix_is_refused() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        let mut lost = fixed(telescope_now(&controller), site.observer);
        lost.gps = None;
        send(&controller, port, lost).await;
        controller.send(Intent::GoToTarget(site.target));
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "no GPS fix")).await;
        assert!(snapshot.track.is_none());
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn sync_refused_while_a_stop_is_unconfirmed() {
        let site = site();
        let (controller, mut fake, _) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.reject(starfinder_proto::RejectReason::Busy).await;
        wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "sync: stop not confirmed yet")
        })
        .await;
        assert_eq!(snapshot.pointing.sync, None);
    }

    #[tokio::test]
    async fn sync_refused_while_unsettled() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        // Measured az 100.25 el 40.5, a long way from the setpoint.
        for _ in 0..6 {
            let mut sample = fixed(telescope_now(&controller), site.observer);
            sample.mode = Mode::Trajectory as i32;
            sample.az.as_mut().unwrap().setpoint_deg = Some(10.0);
            sample.el.as_mut().unwrap().setpoint_deg = Some(20.0);
            send(&controller, port, sample).await;
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "not settled")).await;
        assert_eq!(snapshot.pointing.sync, None);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn new_session_discards_orientation_and_sync() {
        let site = site();
        let sync = AxisOffset {
            az_deg: 0.5,
            el_deg: -0.25,
        };
        let (controller, mut first, port) = oriented_ready(site.observer, Some(sync)).await;
        assert_eq!(controller.snapshot().borrow().pointing.sync, Some(sync));
        let second = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let telescope = second.local_addr().unwrap();
        controller.send(Intent::Connect {
            telescope,
            telemetry: local(port),
        });
        assert!(is_abort(&next(&mut first).await));
        first.accept().await;
        let (_second, _) = accept_fake(&second, 1).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.connection == ConnectionView::Connected { telescope }
        })
        .await;
        assert!(!is_oriented(&snapshot), "{:?}", snapshot.pointing);
        assert_eq!(snapshot.pointing.sync, None);
    }

    #[tokio::test]
    async fn clear_sync_wins_over_a_sync_still_being_applied() {
        let site = site();
        let (controller, mut fake, port) = oriented_ready(site.observer, None).await;
        go_to(&controller, &mut fake, site.target).await;
        landed(&controller, &mut fake).await;
        settle(&controller, port, site.observer).await;
        controller.send(Intent::Sync);
        // The synced path's first append, not answered yet.
        let command = next(&mut fake).await;
        assert!(appended(&command).is_some(), "{command:?}");
        controller.send(Intent::ClearSync);
        wait_snapshot(&controller, |s| logged_text(s, "sync cleared")).await;
        // The sync's splice, then the clear's.
        fake.accept().await;
        accept_splice(&mut fake).await;
        let snapshot =
            wait_snapshot(&controller, |s| logged_text(s, "following with no sync")).await;
        assert_eq!(snapshot.pointing.sync, None);
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(controller.snapshot().borrow().pointing.sync, None);
    }

    #[tokio::test]
    async fn sync_refused_when_not_connected() {
        let controller = spawn();
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "sync: not connected")).await;
        assert_eq!(snapshot.pointing.sync, None);
    }

    #[tokio::test]
    async fn sync_refused_while_a_jog_is_held() {
        let site = site();
        let (controller, mut fake, _) = oriented_ready(site.observer, None).await;
        let _alive = alive(&controller);
        hold_az_plus(&controller, &mut fake).await;
        controller.send(Intent::Sync);
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "sync: release the jog first")
        })
        .await;
        assert_eq!(snapshot.pointing.sync, None);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[test]
    fn a_body_track_reaching_its_end_says_the_body_left_the_reach() {
        use super::super::track::track_end_text;
        use ground_core::tracker::TrackEnd;
        assert_eq!(
            track_end_text(&TrackEnd::Completed, Some(Body::Jupiter.into())),
            "Jupiter left the telescope's reach — track ended"
        );
        assert_eq!(
            track_end_text(&TrackEnd::Completed, None),
            "track ended: Completed"
        );
        assert_eq!(
            track_end_text(&TrackEnd::Stopped, Some(Body::Jupiter.into())),
            "track ended: Stopped"
        );
    }
}

mod reconnect {
    use super::jog::{alive, is_manual_stop, logged_text, rate};
    use super::pointing::{fixed, is_oriented, oriented, site};
    use super::track::telescope_now;
    use super::*;
    use ground_core::pointing::FIRMWARE_DEFAULT_LIMITS;
    use ground_core::session::ReceivedTelemetry;
    use ground_core::test_support::accept_fake_at;
    use ground_core::test_support::relay::Relay;
    use starfinder_proto::{AxisState, Config, ConfigGetReply, response};
    use tokio::sync::broadcast;

    /// A controller connected through a relay that can cut the link, to a fake telescope.
    pub(super) struct Rig {
        pub(super) controller: ControllerHandle,
        pub(super) fake: Fake,
        pub(super) port: u16,
        relay: Relay,
        listener: TcpListener,
        /// The fake's clock at start and when it started.
        clock0_us: u64,
        born: Instant,
    }

    pub(super) async fn rig() -> Rig {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let relay = Relay::start(listener.local_addr().unwrap()).await;
        let controller = spawn();
        let port = free_udp_port();
        controller.send(Intent::Connect {
            telescope: relay.addr(),
            telemetry: local(port),
        });
        let (mut fake, _) = accept_fake(&listener, 1).await;
        let born = Instant::now();
        let telescope = relay.addr();
        wait_snapshot(&controller, |s| {
            s.connection == ConnectionView::Connected { telescope }
        })
        .await;
        answer_config_get(&controller, &mut fake).await;
        wait_snapshot(&controller, |s| s.time_sync.is_some()).await;
        Rig {
            controller,
            clock0_us: fake.clock_us,
            fake,
            port,
            relay,
            listener,
            born,
        }
    }

    impl Rig {
        /// Cuts the link and keeps new connections out.
        pub(super) fn cut(&self) {
            self.relay.refuse(true);
            self.relay.sever();
        }

        pub(super) async fn wait_reconnecting(&self) -> Arc<Snapshot> {
            wait_snapshot(&self.controller, |s| {
                matches!(s.connection, ConnectionView::Reconnecting { .. })
            })
            .await
        }

        pub(super) async fn wait_connected(&self) -> Arc<Snapshot> {
            let telescope = self.relay.addr();
            wait_snapshot(&self.controller, |s| {
                s.connection == ConnectionView::Connected { telescope }
            })
            .await
        }

        /// The fake's clock now if it had never stopped.
        pub(super) fn clock_now_us(&self) -> u64 {
            self.clock0_us + self.born.elapsed().as_micros() as u64
        }

        /// Lets the session back in, to a telescope whose clock is `clock_us`; returns the
        /// new connection, which answers the controller's reload (`ConfigGet`) with
        /// `telescope_config` on the way.
        pub(super) async fn restore(&self, clock_us: u64) -> Fake {
            self.relay.refuse(false);
            let (mut fake, _) = timeout(
                Duration::from_secs(5),
                accept_fake_at(&self.listener, 1, clock_us),
            )
            .await
            .expect("the session did not redial");
            fake.config_reply = Some(telescope_config());
            fake
        }

        /// `restore` to a telescope that kept running.
        pub(super) async fn restore_running(&self) -> Fake {
            let clock = self.clock_now_us();
            self.restore(clock).await
        }
    }

    fn axes(time_us: u64) -> Telemetry {
        let axis = |angle: f32| AxisState {
            angle_deg: angle,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            az: Some(axis(10.0)),
            el: Some(axis(20.0)),
            ..Default::default()
        }
    }

    /// The fake's next three commands are the session's queued stop: abort, manual stop,
    /// then the focus stop; all accepted.
    async fn expect_stop(fake: &mut Fake) {
        assert!(is_abort(&next(fake).await));
        fake.accept().await;
        let command = next(fake).await;
        assert!(is_manual_stop(&command), "{command:?}");
        fake.accept().await;
        expect_focus_stop(fake).await;
    }

    /// The fake's next command is the focus stop (a zero jog); accepted.
    async fn expect_focus_stop(fake: &mut Fake) {
        let command = next(fake).await;
        assert_eq!(
            command,
            ground_core::test_support::queued_stop_commands()
                .pop()
                .unwrap()
        );
        fake.accept().await;
    }

    #[tokio::test]
    async fn reconnecting_blocks_motion_but_not_stop() {
        let rig = rig().await;
        let _alive = alive(&rig.controller);
        rig.cut();
        let snapshot = rig.wait_reconnecting().await;
        assert!(logged_text(&snapshot, "link lost"));
        assert!(logged_text(&snapshot, "— reconnecting"));

        rig.controller.send(Intent::GoTo {
            az_deg: 10.0,
            el_deg: 20.0,
        });
        wait_snapshot(&rig.controller, |s| logged_text(s, "go-to: reconnecting")).await;
        rig.controller.send(Intent::JogPressed(Dir::AzPlus));
        wait_snapshot(&rig.controller, |s| logged_text(s, "jog: reconnecting")).await;
        rig.controller.send(Intent::Step(Dir::AzPlus));
        wait_snapshot(&rig.controller, |s| logged_text(s, "step: reconnecting")).await;
        assert!(rig.controller.snapshot().borrow().jog.held.is_empty());

        // Stop is not blocked: it waits for the link.
        rig.controller.send(Intent::Stop);
        wait_snapshot(&rig.controller, |s| s.stop_unconfirmed.is_some()).await;
        let mut fake = rig.restore_running().await;
        expect_stop(&mut fake).await;
        // No motion command was kept: only the stop reached the telescope.
        fake.expect_no_command(Duration::from_millis(400)).await;
    }

    #[tokio::test]
    async fn stop_while_reconnecting_queues_the_stop() {
        let rig = rig().await;
        rig.cut();
        rig.wait_reconnecting().await;
        rig.controller.send(Intent::Stop);
        let snapshot = wait_snapshot(&rig.controller, |s| s.stop_unconfirmed.is_some()).await;
        let reason = snapshot.stop_unconfirmed.clone().unwrap();
        assert!(reason.contains("link"), "{reason:?}");

        let clock = rig.clock_now_us();
        let mut fake = rig.restore(clock).await;
        expect_stop(&mut fake).await;
        rig.wait_connected().await;
        // Unconfirmed until telemetry shows the telescope stopped.
        assert!(
            rig.controller
                .snapshot()
                .borrow()
                .stop_unconfirmed
                .is_some()
        );
        send_telemetry_to(rig.port, hold(clock + 5_000_000)).await;
        let snapshot = wait_snapshot(&rig.controller, |s| s.stop_unconfirmed.is_none()).await;
        assert!(logged_text(&snapshot, "stop confirmed"));
        fake.expect_no_command(Duration::from_millis(300)).await;
    }

    #[tokio::test]
    async fn stop_just_after_the_cut_is_still_queued() {
        // Asked for before the session has noticed the drop.
        let rig = rig().await;
        rig.cut();
        rig.controller.send(Intent::Stop);
        let mut fake = rig.restore_running().await;
        expect_stop(&mut fake).await;
    }

    #[tokio::test]
    async fn stop_during_a_track_start_across_a_drop_wins() {
        let mut rig = rig().await;
        send_telemetry_to(rig.port, axes(telescope_now(&rig.controller))).await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.controller.send(Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        });
        // The start is under way: the clearing abort is done, an upload is in the air.
        assert!(is_abort(&next(&mut rig.fake).await));
        rig.fake.accept().await;
        assert!(super::track::appended(&next(&mut rig.fake).await).is_some());
        rig.cut();
        let snapshot = rig.wait_reconnecting().await;
        assert!(snapshot.track.is_some(), "{:#?}", snapshot.log);

        rig.controller.send(Intent::Stop);
        let snapshot = wait_snapshot(&rig.controller, |s| s.track.is_none()).await;
        assert!(snapshot.stop_unconfirmed.is_some());
        let mut fake = rig.restore_running().await;
        expect_stop(&mut fake).await;
        // The start is not carried on after the reconnect.
        fake.expect_no_command(Duration::from_millis(600)).await;
        assert!(rig.controller.snapshot().borrow().track.is_none());
    }

    #[tokio::test]
    async fn orientation_survives_a_reconnect_without_reboot() {
        let site = site();
        let rig = rig().await;
        send_telemetry_to(
            rig.port,
            fixed(telescope_now(&rig.controller), site.observer),
        )
        .await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.controller.send(Intent::TestPointing {
            oriented: Box::new(oriented(site.observer)),
            limits: FIRMWARE_DEFAULT_LIMITS,
            sync: None,
            sync_sides: None,
        });
        wait_snapshot(&rig.controller, |s| is_oriented(s)).await;

        rig.cut();
        let snapshot = rig.wait_reconnecting().await;
        assert!(is_oriented(&snapshot));
        let clock = rig.clock_now_us();
        let _fake = rig.restore(clock).await;
        rig.wait_connected().await;
        send_telemetry_to(rig.port, fixed(clock + 5_000_000, site.observer)).await;
        let snapshot = wait_snapshot(&rig.controller, |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.telescope_time_us == clock + 5_000_000)
        })
        .await;
        assert!(is_oriented(&snapshot), "{:?}", snapshot.pointing);
        assert!(logged_text(&snapshot, "reconnected after"));
        assert!(!logged_text(&snapshot, "rebooted"));
    }

    #[tokio::test]
    async fn reboot_on_reconnect_drops_orientation_with_message() {
        let site = site();
        let rig = rig().await;
        send_telemetry_to(
            rig.port,
            fixed(telescope_now(&rig.controller), site.observer),
        )
        .await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.controller.send(Intent::TestPointing {
            oriented: Box::new(oriented(site.observer)),
            limits: FIRMWARE_DEFAULT_LIMITS,
            sync: None,
            sync_sides: None,
        });
        wait_snapshot(&rig.controller, |s| is_oriented(s)).await;

        rig.cut();
        rig.wait_reconnecting().await;
        // The telescope's clock starts again from 0.
        let _fake = rig.restore(0).await;
        let snapshot = wait_snapshot(&rig.controller, |s| {
            logged_text(s, "reconnected after") && !is_oriented(s)
        })
        .await;
        assert!(logged_text(
            &snapshot,
            "(telescope rebooted: orientation and sync dropped)"
        ));
        assert!(matches!(
            snapshot.pointing.orientation,
            OrientationView::NotOriented { reason: Some(_) }
        ));
        assert_eq!(snapshot.counters.clock_resets, 1);
    }

    #[tokio::test]
    async fn orient_aborts_when_the_link_drops() {
        let site = site();
        let mut rig = rig().await;
        send_telemetry_to(
            rig.port,
            fixed(telescope_now(&rig.controller), site.observer),
        )
        .await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.controller.send(Intent::Orient);
        assert!(matches!(
            next(&mut rig.fake).await,
            request::Command::ConfigGet(_)
        ));
        wait_snapshot(&rig.controller, |s| {
            matches!(s.pointing.orientation, OrientationView::Orienting(_))
        })
        .await;

        rig.cut();
        let snapshot = wait_snapshot(&rig.controller, |s| {
            logged_text(s, "orient: aborted — link lost")
        })
        .await;
        assert!(matches!(
            snapshot.pointing.orientation,
            OrientationView::NotOriented { .. }
        ));
        // It is not resumed: only a stop reaches the telescope.
        let mut fake = rig.restore_running().await;
        expect_stop(&mut fake).await;
        fake.expect_no_command(Duration::from_millis(400)).await;
        assert!(matches!(
            rig.controller.snapshot().borrow().pointing.orientation,
            OrientationView::NotOriented { .. }
        ));
    }

    /// With the spin's rate on the wire the mount may be turning: whichever of the failed
    /// request and the published drop the controller sees first, a stop is what the
    /// telescope hears first after the redial.
    #[tokio::test]
    async fn orient_stops_the_mount_when_the_link_drops_mid_spin() {
        let site = site();
        let mut rig = rig().await;
        send_telemetry_to(
            rig.port,
            fixed(telescope_now(&rig.controller), site.observer),
        )
        .await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.controller.send(Intent::Orient);
        let command = next(&mut rig.fake).await;
        assert!(
            matches!(command, request::Command::ConfigGet(_)),
            "{command:?}"
        );
        rig.fake
            .reply(response::Result::ConfigGet(ConfigGetReply {
                config: Some(Config::default()),
            }))
            .await;
        // The spin's rate is on the wire and never answered.
        let command = next(&mut rig.fake).await;
        assert!(rate(&command).is_some(), "not the spin: {command:?}");

        rig.cut();
        let snapshot = wait_snapshot(&rig.controller, |s| {
            logged_text(s, "orient: aborted — link lost")
        })
        .await;
        assert!(matches!(
            snapshot.pointing.orientation,
            OrientationView::NotOriented { .. }
        ));
        let mut fake = rig.restore_running().await;
        match timeout(Duration::from_millis(1500), fake.try_next_command()).await {
            Ok(Some(command)) => {
                assert!(is_abort(&command), "{command:?}");
                fake.accept().await;
            }
            other => panic!(
                "no stop after the redial ({other:?}); log: {:?}",
                rig.controller.snapshot().borrow().log
            ),
        }
        let command = next(&mut fake).await;
        assert!(is_manual_stop(&command), "{command:?}");
        fake.accept().await;
        expect_focus_stop(&mut fake).await;
        // It is not resumed: whatever else comes is no rate.
        while let Ok(Some(command)) =
            timeout(Duration::from_millis(400), fake.try_next_command()).await
        {
            assert!(rate(&command).is_none(), "resumed: {command:?}");
            fake.accept().await;
        }
        let snapshot = rig.controller.snapshot().borrow().clone();
        let aborts = snapshot
            .log
            .iter()
            .filter(|entry| entry.text.contains("orient: aborted — link lost"))
            .count();
        assert_eq!(aborts, 1, "{:?}", snapshot.log);
        assert!(
            !logged_text(&snapshot, "orient failed"),
            "{:?}",
            snapshot.log
        );
    }

    #[tokio::test]
    async fn jog_held_during_a_drop_is_released_and_not_resumed() {
        let mut rig = rig().await;
        let _alive = alive(&rig.controller);
        rig.controller.send(Intent::SetRate(2.0));
        rig.controller.send(Intent::JogPressed(Dir::AzPlus));
        assert_eq!(rate(&next(&mut rig.fake).await), Some((2.0, 0.0)));
        rig.fake.accept().await;

        rig.cut();
        let snapshot = rig.wait_reconnecting().await;
        assert!(snapshot.jog.held.is_empty());
        let mut fake = rig.restore_running().await;
        // The first thing the telescope hears is a stop, and never a rate.
        expect_stop(&mut fake).await;
        rig.wait_connected().await;
        fake.expect_no_command(Duration::from_millis(500)).await;
        assert!(rig.controller.snapshot().borrow().jog.held.is_empty());
    }

    #[tokio::test]
    async fn disconnect_while_reconnecting_closes() {
        let rig = rig().await;
        rig.cut();
        rig.wait_reconnecting().await;
        rig.controller.send(Intent::Disconnect);
        let snapshot = wait_snapshot(&rig.controller, |s| {
            s.connection == ConnectionView::Disconnected
        })
        .await;
        assert!(logged_text(&snapshot, "disconnected"));
        assert!(logged_text(
            &snapshot,
            "closing the link without a confirmed stop"
        ));
        // Nothing dials any more.
        let before = rig.relay.connections();
        rig.relay.refuse(false);
        tokio::time::sleep(Duration::from_millis(1500)).await;
        assert_eq!(rig.relay.connections(), before);
    }

    #[tokio::test]
    async fn history_gets_every_sample() {
        let (controller, _fake, port) = connected().await;
        for n in 0..500u64 {
            send_telemetry_to(port, axes(1_000_000 + n * 1_000)).await;
            if n % 20 == 19 {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        }
        let snapshot = timeout(
            Duration::from_secs(5),
            wait_snapshot(&controller, |s| s.series.az.measured.len() >= 500),
        )
        .await
        .expect("history never reached 500 samples");
        assert_eq!(snapshot.series.az.measured.len(), 500);
        assert_eq!(snapshot.counters.telemetry_count, 500);
        assert_eq!(snapshot.counters.telemetry_lagged, 0);
    }

    #[test]
    fn reboot_ends_a_track_with_its_own_text() {
        use ground_core::tracker::TrackEnd;
        assert_eq!(
            super::super::track::track_end_text(&TrackEnd::TelescopeRebooted, None),
            "track ended: telescope rebooted"
        );
    }

    #[tokio::test]
    async fn lagged_samples_are_counted() {
        let (snapshot, _) = watch::channel(Arc::default());
        let mut controller = Controller::new(config(), snapshot, Arc::default());
        let (samples, receiver) = broadcast::channel(4);
        controller.link.samples = Some(receiver);
        for n in 1..=10u64 {
            samples
                .send(ReceivedTelemetry {
                    message: axes(n * 1_000),
                    received: SystemTime::now(),
                })
                .unwrap();
        }
        let arrived = next_items(&mut controller.link.samples).await;
        controller.samples_arrived(arrived);
        assert_eq!(controller.counters.telemetry_lagged, 6);
        assert_eq!(controller.store.len(), 4);
        assert_eq!(
            controller.telemetry.as_ref().unwrap().telescope_time_us,
            10_000
        );
    }
}

mod config {
    use super::pointing::oriented;
    use super::reconnect::rig;
    use super::*;
    use ephemeris::Observer;
    use ground_core::config_fields::{Value, field, partial_config};
    use ground_core::pointing::FIRMWARE_DEFAULT_LIMITS;
    use starfinder_proto::{Config, ConfigGetReply, ConfigSetReply, Rejected, response};
    use std::collections::BTreeMap;

    const KP: &str = "az.pid.kp";
    const KI: &str = "az.pid.ki";

    /// `telescope_config` with `edits` applied.
    fn changed(edits: &[(&'static str, Value)]) -> Config {
        let mut config = telescope_config();
        for (path, value) in edits {
            (field(path).unwrap().set)(&mut config, *value);
        }
        config
    }

    fn staged(edits: &[(&'static str, Value)]) -> BTreeMap<&'static str, Value> {
        edits.iter().copied().collect()
    }

    /// Stages `value` at `path` and waits until the controller has staged it.
    async fn stage(controller: &ControllerHandle, path: &'static str, value: Value) {
        controller.send(Intent::ConfigStage { path, value });
        wait_snapshot(controller, |s| s.config.staged.get(path) == Some(&value)).await;
    }

    async fn reply_config(fake: &mut Fake, config: Config) {
        let command = next(fake).await;
        assert!(
            matches!(command, request::Command::ConfigGet(_)),
            "{command:?}"
        );
        fake.reply(response::Result::ConfigGet(ConfigGetReply {
            config: Some(config),
        }))
        .await;
    }

    /// Expects a ConfigSet and returns the config it carries.
    async fn config_set(fake: &mut Fake) -> Config {
        match next(fake).await {
            request::Command::ConfigSet(set) => set.config.unwrap(),
            command => panic!("not a ConfigSet: {command:?}"),
        }
    }

    async fn reply_set(fake: &mut Fake, reboot_required: bool) {
        fake.reply(response::Result::ConfigSet(ConfigSetReply {
            reboot_required,
        }))
        .await;
    }

    async fn idle(controller: &ControllerHandle) -> Arc<Snapshot> {
        wait_snapshot(controller, |s| s.config.busy.is_none()).await
    }

    /// Stages `edits`, applies them and answers the ConfigSet with `reboot_required`, then
    /// the reload with them applied.
    async fn apply(
        controller: &ControllerHandle,
        fake: &mut Fake,
        edits: &[(&'static str, Value)],
        reboot_required: bool,
    ) -> Arc<Snapshot> {
        for (path, value) in edits {
            stage(controller, path, *value).await;
        }
        controller.send(Intent::ConfigApply);
        assert_eq!(config_set(fake).await, partial_config(&staged(edits)));
        reply_set(fake, reboot_required).await;
        reply_config(fake, changed(edits)).await;
        wait_snapshot(controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(changed(edits))
        })
        .await
    }

    #[tokio::test]
    async fn config_is_loaded_on_connect() {
        let controller = spawn();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        controller.send(Intent::Connect {
            telescope: listener.local_addr().unwrap(),
            telemetry: local(free_udp_port()),
        });
        let (mut fake, _) = accept_fake(&listener, 1).await;
        reply_config(&mut fake, telescope_config()).await;
        let snapshot = wait_snapshot(&controller, |s| s.config.telescope.is_some()).await;
        assert_eq!(snapshot.config.telescope, Some(telescope_config()));
        assert_eq!(idle(&controller).await.config.busy, None);
    }

    #[tokio::test]
    async fn apply_sends_one_partial_set_and_reloads() {
        let (controller, mut fake, _) = connected().await;
        let edits = [(KP, Value::F64(0.9)), (KI, Value::F64(0.1))];
        let snapshot = apply(&controller, &mut fake, &edits, false).await;
        assert!(snapshot.config.staged.is_empty(), "{:?}", snapshot.config);
        assert!(snapshot.config.stale.is_empty());
        assert!(!snapshot.config.reboot_needed);
        assert_eq!(snapshot.config.rejected, None);
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn apply_reply_reboot_required_sets_the_flag() {
        let (controller, mut fake, _) = connected().await;
        let edits = [("network.telemetry_rate_hz", Value::F32(5.0))];
        let snapshot = apply(&controller, &mut fake, &edits, true).await;
        assert!(snapshot.config.reboot_needed);
        assert!(snapshot.config.staged.is_empty());
    }

    #[tokio::test]
    async fn reboot_field_set_back_clears_reboot_needed() {
        let (controller, mut fake, _) = connected().await;
        let rate = "network.telemetry_rate_hz";
        // The rate the telescope booted with.
        let booted = changed(&[(rate, Value::F32(10.0))]);
        controller.send(Intent::ConfigReload);
        reply_config(&mut fake, booted).await;
        wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(booted)
        })
        .await;
        let snapshot = apply(&controller, &mut fake, &[(rate, Value::F32(5.0))], true).await;
        assert!(snapshot.config.reboot_needed);
        // Set back: the telescope says no reboot-only field differs from its boot values.
        stage(&controller, rate, Value::F32(10.0)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        reply_set(&mut fake, false).await;
        reply_config(&mut fake, booted).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(booted)
        })
        .await;
        assert!(!snapshot.config.reboot_needed);
    }

    #[tokio::test]
    async fn new_session_clears_reboot_needed() {
        let controller = spawn();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = free_udp_port();
        let mut fake = connect(&controller, &listener, port).await;
        let edits = [("network.telemetry_rate_hz", Value::F32(5.0))];
        let snapshot = apply(&controller, &mut fake, &edits, true).await;
        assert!(snapshot.config.reboot_needed);
        controller.send(Intent::Disconnect);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            s.connection == ConnectionView::Disconnected
        })
        .await;
        drop(fake);
        let _fake = connect(&controller, &listener, port).await;
        assert!(!controller.snapshot().borrow().config.reboot_needed);
    }

    #[tokio::test]
    async fn rejected_apply_keeps_edits_and_marks_the_field() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(-1.0)).await;
        stage(&controller, KI, Value::F64(0.1)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        fake.reply(response::Result::Rejected(Rejected {
            reason: RejectReason::ConfigInvalid as i32,
            detail: KP.into(),
        }))
        .await;
        let snapshot = wait_snapshot(&controller, |s| s.config.rejected.is_some()).await;
        let (path, message) = snapshot.config.rejected.clone().unwrap();
        assert_eq!(path, Some(KP));
        assert!(message.contains(KP), "{message:?}");
        assert_eq!(
            snapshot.config.staged,
            staged(&[(KP, Value::F64(-1.0)), (KI, Value::F64(0.1))])
        );
        assert_eq!(snapshot.config.busy, None);
        assert!(logged(&snapshot, LogKind::Rejected));
        // Nothing changed on the telescope: no reload.
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn staging_the_telescope_value_unstages() {
        let (controller, _fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        // Typed back to what the telescope has.
        controller.send(Intent::ConfigStage {
            path: KP,
            value: Value::F64(0.5),
        });
        let snapshot = wait_snapshot(&controller, |s| s.config.staged.is_empty()).await;
        assert!(snapshot.config.stale.is_empty());
    }

    #[tokio::test]
    async fn edit_made_during_apply_stays_staged() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        // Edited again before the reply.
        stage(&controller, KP, Value::F64(1.0)).await;
        reply_set(&mut fake, false).await;
        reply_config(&mut fake, changed(&[(KP, Value::F64(0.9))])).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(changed(&[(KP, Value::F64(0.9))]))
        })
        .await;
        assert_eq!(snapshot.config.staged, staged(&[(KP, Value::F64(1.0))]));
        // The telescope changed by this app's own Apply, not under the edit.
        assert!(snapshot.config.stale.is_empty(), "{:?}", snapshot.config);
    }

    #[tokio::test]
    async fn edit_typed_back_during_apply_stays_staged() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        // Typed back to the value from before the Apply, before the reply.
        stage(&controller, KP, Value::F64(0.5)).await;
        reply_set(&mut fake, false).await;
        reply_config(&mut fake, changed(&[(KP, Value::F64(0.9))])).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(changed(&[(KP, Value::F64(0.9))]))
        })
        .await;
        assert_eq!(snapshot.config.staged, staged(&[(KP, Value::F64(0.5))]));
        // The next Apply takes the telescope back to 0.5.
        controller.send(Intent::ConfigApply);
        assert_eq!(
            config_set(&mut fake).await,
            partial_config(&staged(&[(KP, Value::F64(0.5))]))
        );
    }

    #[tokio::test]
    async fn edit_typed_back_during_a_rejected_apply_is_no_change() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        stage(&controller, KI, Value::F64(0.1)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        // kp typed back to the telescope's value, ki staged again as sent.
        stage(&controller, KP, Value::F64(0.5)).await;
        stage(&controller, KI, Value::F64(0.1)).await;
        fake.reply(response::Result::Rejected(Rejected {
            reason: RejectReason::ConfigInvalid as i32,
            detail: KI.into(),
        }))
        .await;
        let snapshot = wait_snapshot(&controller, |s| s.config.rejected.is_some()).await;
        // The telescope still has kp 0.5: no phantom edit. The rejected ki edit stays.
        assert_eq!(snapshot.config.staged, staged(&[(KI, Value::F64(0.1))]));
        assert!(snapshot.config.stale.is_empty());
    }

    #[tokio::test]
    async fn drop_during_apply_keeps_edits() {
        let controller = spawn();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let mut fake = connect(&controller, &listener, free_udp_port()).await;
        stage(&controller, KP, Value::F64(0.9)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        drop(fake);
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.notice.is_some()
        })
        .await;
        assert_eq!(snapshot.config.staged, staged(&[(KP, Value::F64(0.9))]));
        assert!(logged(&snapshot, LogKind::Warning));

        // The redial loads the config again; Apply works after.
        let (mut fake, _) = accept_fake(&listener, 1).await;
        reply_config(&mut fake, telescope_config()).await;
        idle(&controller).await;
        controller.send(Intent::ConfigApply);
        assert_eq!(
            config_set(&mut fake).await,
            partial_config(&staged(&[(KP, Value::F64(0.9))]))
        );
    }

    #[tokio::test]
    async fn drop_during_an_apply_the_telescope_committed_leaves_nothing_staged() {
        let controller = spawn();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let mut fake = connect(&controller, &listener, free_udp_port()).await;
        stage(&controller, KP, Value::F64(0.9)).await;
        stage(&controller, KI, Value::F64(0.1)).await;
        controller.send(Intent::ConfigApply);
        config_set(&mut fake).await;
        // The telescope commits the Apply; its reply is lost to the drop.
        drop(fake);
        wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.notice.is_some()
        })
        .await;
        let (mut fake, _) = accept_fake(&listener, 1).await;
        let committed = changed(&[(KP, Value::F64(0.9)), (KI, Value::F64(0.1))]);
        reply_config(&mut fake, committed).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(committed)
        })
        .await;
        assert!(snapshot.config.staged.is_empty(), "{:?}", snapshot.config);
        assert!(snapshot.config.stale.is_empty(), "{:?}", snapshot.config);
    }

    #[tokio::test]
    async fn save_refused_while_moving_says_stop_first() {
        let (controller, mut fake, _) = connected().await;
        controller.send(Intent::ConfigSave);
        let command = next(&mut fake).await;
        assert!(
            matches!(command, request::Command::ConfigSave(_)),
            "{command:?}"
        );
        fake.reject(RejectReason::AxesMoving).await;
        let snapshot = wait_snapshot(&controller, |s| s.config.notice.is_some()).await;
        assert_eq!(
            snapshot.config.notice.as_deref(),
            Some("stop the axes first")
        );
        assert_eq!(snapshot.config.busy, None);
    }

    #[tokio::test]
    async fn reset_clears_staged_and_reloads() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        controller.send(Intent::ConfigReset);
        let command = next(&mut fake).await;
        assert!(
            matches!(command, request::Command::ConfigReset(_)),
            "{command:?}"
        );
        reply_set(&mut fake, false).await;
        let defaults = changed(&[(KP, Value::F64(0.4))]);
        reply_config(&mut fake, defaults).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.config.busy.is_none() && s.config.telescope == Some(defaults)
        })
        .await;
        assert!(snapshot.config.staged.is_empty());
        assert!(snapshot.config.stale.is_empty());
    }

    #[tokio::test]
    async fn reload_marks_staged_fields_changed_on_the_telescope() {
        let (controller, mut fake, _) = connected().await;
        stage(&controller, KP, Value::F64(0.9)).await;
        stage(&controller, KI, Value::F64(0.1)).await;
        controller.send(Intent::ConfigReload);
        // Someone else changed kp; ki is as it was.
        reply_config(&mut fake, changed(&[(KP, Value::F64(0.7))])).await;
        let snapshot = wait_snapshot(&controller, |s| !s.config.stale.is_empty()).await;
        assert_eq!(snapshot.config.stale, [KP].into());
        assert_eq!(
            snapshot.config.staged,
            staged(&[(KP, Value::F64(0.9)), (KI, Value::F64(0.1))])
        );
    }

    #[tokio::test]
    async fn reboot_on_reconnect_clears_reboot_needed() {
        let mut rig = rig().await;
        let edits = [("network.telemetry_rate_hz", Value::F32(5.0))];
        let snapshot = apply(&rig.controller, &mut rig.fake, &edits, true).await;
        assert!(snapshot.config.reboot_needed);
        rig.cut();
        rig.wait_reconnecting().await;
        // The telescope's clock starts again from 0.
        let mut fake = rig.restore(0).await;
        // Answers the reload on the way.
        fake.expect_no_command(Duration::from_millis(200)).await;
        let snapshot = wait_snapshot(&rig.controller, |s| {
            !s.config.reboot_needed && s.config.telescope == Some(telescope_config())
        })
        .await;
        assert_eq!(snapshot.counters.clock_resets, 1);
    }

    #[tokio::test]
    async fn accepted_apply_refreshes_the_pointing_limits() {
        let (controller, mut fake, _) = connected().await;
        let observer = Observer {
            lat_deg: 40.0,
            lon_deg: 0.0,
            alt_m: 0.0,
        };
        controller.send(Intent::TestPointing {
            oriented: Box::new(oriented(observer)),
            limits: FIRMWARE_DEFAULT_LIMITS,
            sync: None,
            sync_sides: None,
        });
        wait_snapshot(&controller, |s| s.pointing.limits.is_some()).await;
        let edits = [("el.max_rate_dps", Value::F64(3.0))];
        apply(&controller, &mut fake, &edits, false).await;
        let limits = controller.snapshot().borrow().pointing.limits.unwrap();
        assert_eq!(limits.el.max_rate_dps, 3.0);
    }

    /// A controller whose config folder is `dir`, connected with the config loaded.
    async fn with_folder(dir: &std::path::Path) -> (ControllerHandle, Fake) {
        let (controller, fake, _) = connected_with(ControllerConfig {
            config_dir: Some(dir.to_path_buf()),
            ..config()
        })
        .await;
        (controller, fake)
    }

    fn export_text(config: &Config) -> String {
        ground_core::config_file::export(config, "2026-01-01T00:00:00.000Z").unwrap()
    }

    async fn notice_with(controller: &ControllerHandle, part: &'static str) -> String {
        let snapshot = wait_snapshot(controller, |s| {
            s.config.notice.as_deref().is_some_and(|n| n.contains(part))
        })
        .await;
        snapshot.config.notice.clone().unwrap()
    }

    /// The kind of the log entry with this text.
    fn kind_of(controller: &ControllerHandle, text: &str) -> LogKind {
        let snapshot = controller.snapshot().borrow().clone();
        let entry = snapshot.log.iter().find(|entry| entry.text == text);
        entry
            .unwrap_or_else(|| panic!("no {text:?} in the log"))
            .kind
    }

    #[tokio::test]
    async fn a_failed_import_is_logged_as_a_warning() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        controller.send(Intent::ConfigImport("missing".into()));
        let notice = notice_with(&controller, "import: ").await;
        assert_eq!(
            kind_of(&controller, &format!("config {notice}")),
            LogKind::Warning
        );
        controller.send(Intent::ConfigExport {
            name: "ok".into(),
            overwrite: false,
        });
        let notice = notice_with(&controller, "exported to").await;
        assert_eq!(
            kind_of(&controller, &format!("config {notice}")),
            LogKind::Info
        );
    }

    #[tokio::test]
    async fn export_writes_the_telescope_values_not_staged_edits() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(&dir.path().join("config")).await;
        stage(&controller, KP, Value::F64(0.9)).await;
        controller.send(Intent::ConfigExport {
            name: " bench ".into(),
            overwrite: false,
        });
        let notice = notice_with(&controller, "exported to").await;
        let path = dir.path().join("config").join("bench.toml");
        assert!(notice.contains(path.to_str().unwrap()), "{notice}");
        let imported =
            ground_core::config_file::import(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(imported.values.get(KP), Some(&Value::F64(0.5)));
        let snapshot = wait_snapshot(&controller, |s| !s.config.files.is_empty()).await;
        assert_eq!(snapshot.config.files[0].name, "bench");
        assert_eq!(snapshot.config.staged, staged(&[(KP, Value::F64(0.9))]));
    }

    #[tokio::test]
    async fn export_does_not_overwrite_unless_asked() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        let path = dir.path().join("bench.toml");
        let export = |overwrite| Intent::ConfigExport {
            name: "bench".into(),
            overwrite,
        };
        controller.send(export(false));
        notice_with(&controller, "exported to").await;
        std::fs::write(&path, "marker").unwrap();
        controller.send(export(false));
        let notice = notice_with(&controller, "exists").await;
        assert_eq!(notice, "bench.toml exists");
        assert_eq!(
            kind_of(&controller, "config bench.toml exists"),
            LogKind::Warning
        );
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "marker");
        controller.send(export(true));
        wait_snapshot(&controller, |s| {
            s.config
                .notice
                .as_deref()
                .is_some_and(|n| n.contains("exported"))
        })
        .await;
        assert_ne!(std::fs::read_to_string(&path).unwrap(), "marker");
    }

    #[tokio::test]
    async fn export_rejects_a_path_like_name() {
        let dir = tempfile::tempdir().unwrap();
        let folder = dir.path().join("config");
        let (controller, _fake) = with_folder(&folder).await;
        for name in ["../x", "a/b", "a\\b", ".hidden", "C:x", "a:b"] {
            controller.send(Intent::ConfigExport {
                name: name.into(),
                overwrite: true,
            });
            // Intents run in order: the valid one after it clears the previous notice.
            controller.send(Intent::ConfigExport {
                name: "ok".into(),
                overwrite: true,
            });
            notice_with(&controller, "exported to").await;
            controller.send(Intent::ConfigDiscard);
        }
        // Only the valid exports were written; the bad ones left notices.
        controller.send(Intent::ConfigExport {
            name: "../x".into(),
            overwrite: true,
        });
        let notice = notice_with(&controller, "invalid file name").await;
        assert_eq!(notice, "invalid file name");
        assert!(!dir.path().join("x.toml").exists());
        let names: Vec<_> = std::fs::read_dir(&folder)
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        assert_eq!(names, ["ok.toml"]);
    }

    #[tokio::test]
    async fn import_stages_differing_values_and_sends_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, mut fake) = with_folder(dir.path()).await;
        let file = changed(&[(KP, Value::F64(0.9))]);
        std::fs::write(dir.path().join("in.toml"), export_text(&file)).unwrap();
        controller.send(Intent::ConfigImport("in".into()));
        let snapshot = wait_snapshot(&controller, |s| !s.config.staged.is_empty()).await;
        assert_eq!(snapshot.config.staged, staged(&[(KP, Value::F64(0.9))]));
        assert_eq!(
            snapshot.config.notice.as_deref(),
            Some("imported 1 changes from in.toml")
        );
        fake.expect_no_command(Duration::from_millis(200)).await;
    }

    #[tokio::test]
    async fn import_of_own_export_stages_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        controller.send(Intent::ConfigExport {
            name: "own".into(),
            overwrite: false,
        });
        notice_with(&controller, "exported to").await;
        controller.send(Intent::ConfigImport("own".into()));
        let notice = notice_with(&controller, "imported").await;
        assert_eq!(notice, "imported 0 changes from own.toml");
        assert!(controller.snapshot().borrow().config.staged.is_empty());
    }

    #[tokio::test]
    async fn import_reports_skipped_fields() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        let text = format!(
            "{}\n[nonsense]\nfoo = 1\n",
            export_text(&telescope_config())
        );
        std::fs::write(dir.path().join("odd.toml"), text).unwrap();
        controller.send(Intent::ConfigImport("odd".into()));
        let notice = notice_with(&controller, "skipped: ").await;
        assert!(notice.starts_with("imported 0 changes from odd.toml; skipped: "));
        assert!(notice.contains("nonsense"), "{notice}");
    }

    #[tokio::test]
    async fn import_of_a_bad_file_stages_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        std::fs::write(dir.path().join("bad.toml"), "not toml [").unwrap();
        controller.send(Intent::ConfigImport("bad".into()));
        notice_with(&controller, "import:").await;
        assert!(controller.snapshot().borrow().config.staged.is_empty());
    }

    #[tokio::test]
    async fn files_are_listed_newest_first() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(dir.path()).await;
        let now = std::time::SystemTime::now();
        for (name, age) in [("old", 300), ("new", 100), ("mid", 200)] {
            let file = std::fs::File::create(dir.path().join(format!("{name}.toml"))).unwrap();
            file.set_modified(now - Duration::from_secs(age)).unwrap();
        }
        std::fs::write(dir.path().join("note.txt"), "x").unwrap();
        controller.send(Intent::ConfigListFiles);
        let snapshot = wait_snapshot(&controller, |s| !s.config.files.is_empty()).await;
        let names: Vec<_> = snapshot.config.files.iter().map(|f| &*f.name).collect();
        assert_eq!(names, ["new", "mid", "old"]);
    }

    #[tokio::test]
    async fn a_missing_config_folder_lists_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, _fake) = with_folder(&dir.path().join("none")).await;
        controller.send(Intent::ConfigListFiles);
        controller.send(Intent::ConfigExport {
            name: "../x".into(),
            overwrite: false,
        });
        notice_with(&controller, "invalid").await;
        assert!(controller.snapshot().borrow().config.files.is_empty());
    }
}

mod logs {
    use super::*;
    use ground_core::session::ReceivedLogLine;
    use ground_core::test_support::send_log_to;
    use starfinder_proto::LogLine;
    use std::time::UNIX_EPOCH;

    fn received(text: &str, truncated: bool) -> ReceivedLogLine {
        ReceivedLogLine {
            text: text.into(),
            truncated,
            received: UNIX_EPOCH,
        }
    }

    fn telescope(level: TelescopeLevel, text: &str) -> LogEntry {
        LogEntry {
            at: UNIX_EPOCH + Duration::from_millis(1_797_959_666_123),
            kind: LogKind::Telescope { level },
            text: text.into(),
        }
    }

    fn line(text: &str) -> LogLine {
        LogLine {
            text: text.into(),
            truncated: false,
        }
    }

    fn controller_with(config: ControllerConfig) -> Controller {
        let (snapshot, _) = watch::channel(Arc::default());
        Controller::new(config, snapshot, Arc::default())
    }

    /// A configuration whose session receives logs on `port`.
    fn config_on(port: u16) -> ControllerConfig {
        ControllerConfig {
            telescope_log_addr: local(port),
            ..config()
        }
    }

    #[test]
    fn telescope_lines_become_log_entries_with_level() {
        let entry = LogEntry::telescope(&received("E (5) event: fault raised", false));
        assert_eq!(
            entry.kind,
            LogKind::Telescope {
                level: TelescopeLevel::Error
            }
        );
        assert_eq!(entry.text, "E (5) event: fault raised");
        for (prefix, level) in [
            ("W", TelescopeLevel::Warn),
            ("I", TelescopeLevel::Info),
            ("D", TelescopeLevel::Debug),
            ("V", TelescopeLevel::Verbose),
        ] {
            let entry = LogEntry::telescope(&received(&format!("{prefix} (1) x: y"), false));
            assert_eq!(entry.kind, LogKind::Telescope { level });
        }
        for text in ["no prefix at all", "X (5) event: odd", "E: no paren", ""] {
            let entry = LogEntry::telescope(&received(text, false));
            assert_eq!(
                entry.kind,
                LogKind::Telescope {
                    level: TelescopeLevel::Info
                },
                "{text:?}"
            );
        }
        let cut = LogEntry::telescope(&received("I (5) event: long", true));
        assert_eq!(cut.text, "I (5) event: long…");
    }

    #[tokio::test]
    async fn history_is_capped_and_counts_discarded() {
        let mut controller = controller_with(ControllerConfig::default());
        assert_eq!(controller.config.log_capacity, 10_000);
        for n in 0..10_005 {
            controller.log(LogKind::Info, format!("entry {n}"));
        }
        controller.publish();
        let snapshot = controller.snapshot.borrow().clone();
        assert_eq!(snapshot.log.len(), 10_000);
        assert_eq!(snapshot.log.discarded, 5);
        assert_eq!(snapshot.log.first().unwrap().text, "entry 5");
        assert_eq!(snapshot.log.last().unwrap().text, "entry 10004");
    }

    #[tokio::test]
    async fn snapshots_share_the_history_until_it_changes() {
        let mut controller = controller_with(config());
        controller.log(LogKind::Info, "one");
        controller.publish();
        let first = controller.snapshot.borrow().clone();
        controller.publish();
        let second = controller.snapshot.borrow().clone();
        assert!(Arc::ptr_eq(&first.log.entries, &second.log.entries));
        controller.log(LogKind::Info, "two");
        controller.publish();
        let third = controller.snapshot.borrow().clone();
        assert_eq!(third.log.len(), 2);
        assert!(!Arc::ptr_eq(&first.log.entries, &third.log.entries));
    }

    #[tokio::test]
    async fn telescope_lines_reach_the_snapshot() {
        let log_port = free_udp_port();
        let (controller, _fake, _) = connected_with(config_on(log_port)).await;
        send_log_to(log_port, "127.0.0.1", line("E (5) event: fault raised")).await;
        let snapshot = wait_snapshot(&controller, |s| {
            s.log.iter().any(|e| e.text == "E (5) event: fault raised")
        })
        .await;
        let entry = snapshot
            .log
            .iter()
            .find(|e| e.text.starts_with("E (5)"))
            .unwrap();
        assert_eq!(
            entry.kind,
            LogKind::Telescope {
                level: TelescopeLevel::Error
            }
        );
    }

    #[tokio::test]
    async fn a_busy_log_port_warns_once_and_commands_still_work() {
        let held = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let busy = held.local_addr().unwrap().port();
        let (controller, mut fake, port) = connected_with(config_on(busy)).await;
        send_telemetry_to(port, hold(1_000_000)).await;
        wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| logged(s, LogKind::Command)).await;
        let warnings: Vec<_> = snapshot
            .log
            .iter()
            .filter(|e| e.kind == LogKind::Warning && e.text.contains("telescope logs off"))
            .collect();
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(warnings[0].text.contains(&busy.to_string()));
    }

    #[tokio::test]
    async fn resubscribes_on_a_new_session() {
        let log_port = free_udp_port();
        let controller = spawn_with(config_on(log_port));
        let first = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let mut fake = connect(&controller, &first, free_udp_port()).await;
        send_log_to(log_port, "127.0.0.1", line("I (1) event: first")).await;
        wait_snapshot(&controller, |s| logged_text(s, "I (1) event: first")).await;
        controller.send(Intent::Disconnect);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        wait_snapshot(&controller, |s| {
            s.connection == ConnectionView::Disconnected
        })
        .await;
        let second = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let _fake = connect(&controller, &second, free_udp_port()).await;
        send_log_to(log_port, "127.0.0.1", line("I (2) event: second")).await;
        let snapshot = wait_snapshot(&controller, |s| logged_text(s, "I (2) event: second")).await;
        // The history of the first session is still there.
        assert!(logged_text(&snapshot, "I (1) event: first"));
    }

    fn logged_text(snapshot: &Snapshot, text: &str) -> bool {
        snapshot.log.iter().any(|entry| entry.text == text)
    }

    #[test]
    fn log_file_line_format() {
        assert_eq!(
            log_file_line(&telescope(TelescopeLevel::Warn, "W (5) event: limit hit")),
            "2026-12-22T17:14:26.123Z telescope W W (5) event: limit hit"
        );
        let app = LogEntry {
            at: UNIX_EPOCH,
            kind: LogKind::Rejected,
            text: "stop: no".into(),
        };
        assert_eq!(
            log_file_line(&app),
            "1970-01-01T00:00:00.000Z app rejected stop: no"
        );
    }

    fn saved_files(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
        match std::fs::read_dir(dir) {
            Ok(entries) => entries.map(|e| e.unwrap().path()).collect(),
            Err(_) => Vec::new(),
        }
    }

    #[tokio::test]
    async fn save_writes_every_entry() {
        let data = tempfile::tempdir().unwrap();
        let dir = data.path().join("starfinder").join("logs");
        let mut controller = controller_with(ControllerConfig {
            log_dir: Some(dir.clone()),
            ..config()
        });
        controller.log(LogKind::Info, "first");
        controller.log(LogKind::Warning, "second");
        controller.history.push(LogEntry::telescope(&received(
            "E (5) event: fault raised",
            false,
        )));
        let before: Vec<String> = controller
            .history
            .view()
            .iter()
            .map(log_file_line)
            .collect();
        controller.save_log();
        let files = saved_files(&dir);
        assert_eq!(files.len(), 1, "{files:?}");
        let name = files[0].file_name().unwrap().to_str().unwrap().to_string();
        assert!(
            name.starts_with("log-")
                && name.ends_with(".txt")
                && name.len() == "log-YYYYMMDD-HHMMSS.txt".len(),
            "{name}"
        );
        let text = std::fs::read_to_string(&files[0]).unwrap();
        assert_eq!(text.lines().collect::<Vec<_>>(), before);
        assert!(text.contains(" app info first"));
        assert!(text.contains(" telescope E E (5) event: fault raised"));
        let last = controller.history.view().last().cloned().unwrap();
        assert!(last.text.contains(files[0].to_str().unwrap()), "{last:?}");
        assert_eq!(last.kind, LogKind::Info);
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn save_error_is_logged() {
        let data = tempfile::tempdir().unwrap();
        // A file where the folder should be fails create_dir_all even for root.
        std::fs::write(data.path().join("starfinder"), "in the way").unwrap();
        let dir = data.path().join("starfinder").join("logs");
        let mut controller = controller_with(ControllerConfig {
            log_dir: Some(dir.clone()),
            ..config()
        });
        controller.log(LogKind::Info, "first");
        controller.save_log();
        let last = controller.history.view().last().cloned().unwrap();
        assert_eq!(last.kind, LogKind::Warning, "{last:?}");
        assert!(last.text.contains("cannot save the log"), "{last:?}");
        assert!(!dir.exists());
    }

    #[tokio::test]
    async fn save_without_a_data_directory_is_logged() {
        let mut controller = controller_with(ControllerConfig {
            log_dir: None,
            ..config()
        });
        controller.save_log();
        let last = controller.history.view().last().cloned().unwrap();
        assert_eq!(last.kind, LogKind::Warning);
        assert!(last.text.contains("cannot save the log"));
    }

    #[test]
    fn data_dir_prefers_xdg_then_home() {
        use std::ffi::OsString;
        use std::path::PathBuf;
        let xdg = Some(OsString::from("/x/data"));
        let home = Some(OsString::from("/home/u"));
        assert_eq!(
            super::super::unix_data_dir(xdg, home.clone()),
            Some(PathBuf::from("/x/data/starfinder"))
        );
        assert_eq!(
            super::super::unix_data_dir(None, home.clone()),
            Some(PathBuf::from("/home/u/.local/share/starfinder"))
        );
        assert_eq!(
            super::super::unix_data_dir(Some(OsString::new()), home),
            Some(PathBuf::from("/home/u/.local/share/starfinder"))
        );
        assert_eq!(super::super::unix_data_dir(None, None), None);
    }

    #[test]
    fn config_dir_is_beside_the_logs() {
        use std::ffi::OsString;
        use std::path::PathBuf;
        let data = super::super::unix_data_dir(Some(OsString::from("/x/data")), None).unwrap();
        assert_eq!(
            data.join("config"),
            PathBuf::from("/x/data/starfinder/config")
        );
        assert_eq!(data.join("logs"), PathBuf::from("/x/data/starfinder/logs"));
    }
}

mod focus {
    use super::jog::logged_text;
    use super::pointing::{fixed, send, site};
    use super::track::telescope_now;
    use super::*;
    use ground_core::focus::FocusLimit;
    use ground_core::test_support::queued_stop_commands;
    use starfinder_proto::{AxisState, focus};

    fn axis(angle_deg: f32, setpoint_deg: Option<f32>) -> AxisState {
        AxisState {
            angle_deg,
            setpoint_deg,
            feedback_ok: true,
            ..Default::default()
        }
    }

    /// Hold telemetry at 1 s, before every reply of the fake, with focus in `focus`.
    fn with_focus(focus: AxisState) -> Telemetry {
        Telemetry {
            focus: Some(focus),
            ..hold(1_000_000)
        }
    }

    /// Connected, with `focus` in the controller's telemetry.
    async fn focus_ready(focus: AxisState) -> (ControllerHandle, Fake) {
        let (controller, fake, port) = connected().await;
        send(&controller, port, with_focus(focus)).await;
        (controller, fake)
    }

    fn go_to(deg: f32) -> request::Command {
        request::Command::Focus(starfinder_proto::Focus {
            r#move: Some(focus::Move::GoToDeg(deg)),
        })
    }

    fn focus_stop() -> request::Command {
        queued_stop_commands().pop().unwrap()
    }

    fn out_fine() -> Intent {
        Intent::FocusNudge {
            dir: FocusDir::Out,
            step: StepSize::Fine,
        }
    }

    const QUIET: Duration = Duration::from_millis(200);

    #[tokio::test]
    async fn a_nudge_sends_a_go_to_from_the_measured_angle() {
        let (controller, mut fake) = focus_ready(axis(12.0, None)).await;
        controller.send(Intent::FocusNudge {
            dir: FocusDir::In,
            step: StepSize::Medium,
        });
        assert_eq!(next(&mut fake).await, go_to(2.0));
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| s.focus.status.target_deg.is_some()).await;
        assert_eq!(snapshot.focus.status.target_deg, Some(2.0));
        assert_eq!(snapshot.focus.last_error, None);
    }

    #[tokio::test]
    async fn nudges_during_a_request_coalesce_and_add_up() {
        let (controller, mut fake) = focus_ready(axis(0.0, None)).await;
        for _ in 0..5 {
            controller.send(out_fine());
        }
        assert_eq!(next(&mut fake).await, go_to(2.0));
        // Every press is in before the first request is answered.
        controller.send(Intent::FocusStep(StepSize::Medium));
        wait_snapshot(&controller, |s| s.focus.step == StepSize::Medium).await;
        fake.accept().await;
        assert_eq!(next(&mut fake).await, go_to(10.0));
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn stop_right_after_a_nudge_stops_focus() {
        let (controller, mut fake) = focus_ready(axis(0.0, None)).await;
        controller.send(out_fine());
        assert_eq!(next(&mut fake).await, go_to(2.0));
        // Telemetry has shown no setpoint yet.
        controller.send(Intent::Stop);
        fake.accept().await;
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn stop_sends_the_focus_stop_after_the_az_el_stop() {
        let (controller, mut fake) = focus_ready(axis(3.0, Some(20.0))).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        // Not even queued behind it: the focus stop waits for the az/el stop's answer.
        fake.expect_no_command(QUIET).await;
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn stop_without_focus_activity_sends_no_focus_stop() {
        let (controller, mut fake) = focus_ready(axis(3.0, None)).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn a_refused_focus_stop_is_not_retried() {
        let (controller, mut fake) = focus_ready(axis(3.0, Some(20.0))).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.reject(RejectReason::WrongMode).await;
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_some()).await;
        let error = snapshot.focus.last_error.as_deref().unwrap();
        assert!(error.starts_with("focus refused: WrongMode"), "{error:?}");
        fake.expect_no_command(QUIET).await;
    }

    /// Answers the focus stop with a reply that is not an acceptance: a failed attempt.
    async fn fail(fake: &mut Fake) {
        use starfinder_proto::{ConfigGetReply, response};
        fake.reply(response::Result::ConfigGet(ConfigGetReply { config: None }))
            .await;
    }

    #[tokio::test]
    async fn a_move_after_stop_does_not_end_the_focus_stop_retries() {
        let (controller, mut fake) = focus_ready(axis(3.0, Some(20.0))).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fail(&mut fake).await;
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_some()).await;
        let error = snapshot.focus.last_error.clone().unwrap();
        // The az/el stop was accepted: the go-to is not held back by the focus stop.
        controller.send(Intent::GoTo {
            az_deg: 10.0,
            el_deg: 20.0,
        });
        let mut focus_stops = 0;
        let mut moves = 0;
        while focus_stops < 2 || moves < 1 {
            let command = next(&mut fake).await;
            if command == focus_stop() {
                focus_stops += 1;
                if focus_stops < 2 {
                    fail(&mut fake).await;
                    continue;
                }
            } else {
                assert!(
                    matches!(command, request::Command::ManualMove(_)),
                    "{command:?}"
                );
                moves += 1;
            }
            fake.accept().await;
        }
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_none()).await;
        assert!(super::jog::logged_text(&snapshot, &error));
        assert!(logged_text(&snapshot, "focus stop accepted"));
        fake.expect_no_command(QUIET).await;
    }

    /// Accepts every command the fake gets until the focus stop (accepted too); fails the
    /// test if it does not come within `limit` commands.
    async fn accept_until_focus_stop(fake: &mut Fake, limit: usize) {
        for _ in 0..limit {
            let command = next(fake).await;
            fake.accept().await;
            if command == focus_stop() {
                return;
            }
        }
        panic!("no focus stop within {limit} commands");
    }

    #[tokio::test]
    async fn a_move_during_the_first_az_el_stop_attempt_does_not_lose_the_focus_stop() {
        let (controller, mut fake) = focus_ready(axis(3.0, Some(20.0))).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        // Before the abort is answered: the go-to replaces the stop's motion task.
        controller.send(Intent::GoTo {
            az_deg: 10.0,
            el_deg: 20.0,
        });
        wait_snapshot(&controller, |s| {
            s.log.iter().any(|e| e.text.starts_with("go-to:"))
        })
        .await;
        fake.accept().await;
        accept_until_focus_stop(&mut fake, 5).await;
    }

    #[tokio::test]
    async fn a_rate_jog_while_the_az_el_stop_is_retried_does_not_lose_the_focus_stop() {
        let (controller, mut fake) = focus_ready(axis(3.0, Some(20.0))).await;
        let _alive = super::jog::alive(&controller);
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.reject(RejectReason::WrongMode).await;
        wait_snapshot(&controller, |s| s.stop_unconfirmed.is_some()).await;
        // A jog replaces a stop being retried.
        controller.send(Intent::JogPressed(Dir::AzPlus));
        accept_until_focus_stop(&mut fake, 10).await;
    }

    #[tokio::test]
    async fn stop_discards_a_pending_nudge() {
        let (controller, mut fake) = focus_ready(axis(0.0, None)).await;
        controller.send(out_fine());
        assert_eq!(next(&mut fake).await, go_to(2.0));
        controller.send(out_fine());
        controller.send(Intent::Stop);
        fake.accept().await;
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn focus_events_of_an_earlier_session_are_dropped() {
        let (controller, mut old, port) = connected().await;
        send(&controller, port, with_focus(axis(0.0, None))).await;
        controller.send(out_fine());
        assert_eq!(next(&mut old).await, go_to(2.0));
        // Never answered: connecting again closes the first session (after the stop's wait),
        // which fails the nudge in flight.
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let _new = timeout(WAIT * 2, connect(&controller, &listener, free_udp_port()))
            .await
            .expect("the controller did not close the first session and connect again");
        tokio::time::sleep(QUIET).await;
        let snapshot = controller.snapshot().borrow().clone();
        let focus_lines: Vec<_> = snapshot
            .log
            .iter()
            .filter(|e| e.text.starts_with("focus"))
            .collect();
        assert!(focus_lines.is_empty(), "{focus_lines:?}");
        assert_eq!(snapshot.focus.last_error, None);
        drop(old);
    }

    #[tokio::test]
    async fn orient_stops_focus_first() {
        let site = site();
        let (controller, mut fake, port) = connected().await;
        wait_snapshot(&controller, |s| s.time_sync.is_some()).await;
        let telemetry = Telemetry {
            focus: Some(axis(3.0, Some(20.0))),
            ..fixed(telescope_now(&controller), site.observer)
        };
        send(&controller, port, telemetry).await;
        controller.send(Intent::Orient);
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.expect_no_command(QUIET).await;
        fake.accept().await;
        let command = next(&mut fake).await;
        assert!(
            matches!(command, request::Command::ConfigGet(_)),
            "{command:?}"
        );
    }

    #[tokio::test]
    async fn a_refused_focus_stop_refuses_orient() {
        let site = site();
        let (controller, mut fake, port) = connected().await;
        wait_snapshot(&controller, |s| s.time_sync.is_some()).await;
        let telemetry = Telemetry {
            focus: Some(axis(3.0, Some(20.0))),
            ..fixed(telescope_now(&controller), site.observer)
        };
        send(&controller, port, telemetry).await;
        controller.send(Intent::Orient);
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.reject(RejectReason::WrongMode).await;
        let snapshot = wait_snapshot(&controller, |s| {
            logged_text(s, "orient refused: focus refused: WrongMode")
        })
        .await;
        assert!(!matches!(
            snapshot.pointing.orientation,
            OrientationView::Orienting(_)
        ));
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn a_nudge_toward_an_active_limit_shows_an_error() {
        let at_switch = AxisState {
            limit_high: true,
            ..axis(190.0, None)
        };
        let (controller, mut fake) = focus_ready(at_switch).await;
        controller.send(out_fine());
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_some()).await;
        assert_eq!(
            snapshot.focus.last_error.as_deref(),
            Some("at the outer limit")
        );
        assert_eq!(snapshot.focus.status.limit, Some(FocusLimit::High));
        assert!(logged(&snapshot, LogKind::Warning));
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn a_nudge_without_a_session_is_refused() {
        let controller = spawn();
        controller.send(out_fine());
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_some()).await;
        assert_eq!(
            snapshot.focus.last_error.as_deref(),
            Some("focus: not connected")
        );
    }

    #[tokio::test]
    async fn step_selection_is_published() {
        let controller = spawn();
        assert_eq!(controller.snapshot().borrow().focus.step, StepSize::Fine);
        controller.send(Intent::FocusStep(StepSize::Coarse));
        wait_snapshot(&controller, |s| s.focus.step == StepSize::Coarse).await;
        let degrees = [StepSize::Fine, StepSize::Medium, StepSize::Coarse].map(StepSize::degrees);
        assert_eq!(degrees, [2.0, 10.0, 45.0]);
    }

    fn is_live_view_on(command: &request::Command) -> bool {
        matches!(command, request::Command::LiveView(live_view) if live_view.enabled)
    }

    /// The first commands of a run from a focus of 0°, in either order: live view, and the
    /// run-up to the first angle.
    async fn autofocus_begins(fake: &mut Fake) {
        let mut commands = Vec::new();
        for _ in 0..2 {
            commands.push(next(fake).await);
            fake.accept().await;
        }
        assert!(commands.iter().any(is_live_view_on), "{commands:?}");
        assert!(commands.contains(&go_to(-75.0)), "{commands:?}");
    }

    /// A run on its way to its first angle.
    async fn autofocusing() -> (ControllerHandle, Fake, u16) {
        let (controller, mut fake, port) = connected().await;
        send(&controller, port, with_focus(axis(0.0, None))).await;
        controller.send(Intent::Autofocus);
        autofocus_begins(&mut fake).await;
        wait_snapshot(&controller, |s| s.autofocus_running()).await;
        (controller, fake, port)
    }

    /// Telemetry after every reply of the fake, with the first move ended: a run that is still
    /// there goes on to its first angle.
    fn run_up_ended() -> Telemetry {
        Telemetry {
            telescope_time_us: u64::MAX / 2,
            ..with_focus(axis(-75.0, None))
        }
    }

    #[tokio::test]
    async fn autofocus_turns_live_view_on_and_moves_focus() {
        let (controller, mut fake, port) = autofocusing().await;
        send(&controller, port, run_up_ended()).await;
        assert_eq!(next(&mut fake).await, go_to(-60.0));
        assert!(controller.snapshot().borrow().camera.live_view_on);
    }

    #[tokio::test]
    async fn cancel_stops_focus_and_nothing_follows() {
        let (controller, mut fake, port) = autofocusing().await;
        controller.send(Intent::AutofocusCancel);
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        let snapshot = wait_snapshot(&controller, |s| !s.autofocus_running()).await;
        assert_eq!(snapshot.focus.autofocus, AutofocusView::Stopped);
        send(&controller, port, run_up_ended()).await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn stop_ends_autofocus_too() {
        let (controller, mut fake, port) = autofocusing().await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        send(&controller, port, run_up_ended()).await;
        fake.expect_no_command(QUIET).await;
        assert!(!controller.snapshot().borrow().autofocus_running());
    }

    /// Between two moves nothing else shows that focus may be in use.
    #[tokio::test]
    async fn stop_ends_autofocus_while_it_measures() {
        let (controller, mut fake, port) = autofocusing().await;
        send(&controller, port, run_up_ended()).await;
        assert_eq!(next(&mut fake).await, go_to(-60.0));
        fake.accept().await;
        let measuring = Telemetry {
            telescope_time_us: u64::MAX / 2 + 100_000,
            ..with_focus(axis(-60.0, None))
        };
        send(&controller, port, measuring).await;
        controller.send(Intent::Stop);
        assert!(is_abort(&next(&mut fake).await));
        fake.accept().await;
        assert_eq!(next(&mut fake).await, focus_stop());
        fake.accept().await;
        wait_snapshot(&controller, |s| !s.autofocus_running()).await;
    }

    #[tokio::test]
    async fn turning_live_view_off_ends_autofocus() {
        let (controller, mut fake, _) = autofocusing().await;
        controller.send(Intent::CameraLiveView(false));
        let mut commands = Vec::new();
        for _ in 0..2 {
            commands.push(next(&mut fake).await);
            fake.accept().await;
        }
        assert!(commands.contains(&focus_stop()), "{commands:?}");
        assert!(!commands.iter().any(is_live_view_on), "{commands:?}");
        wait_snapshot(&controller, |s| !s.autofocus_running()).await;
    }

    #[tokio::test]
    async fn nudges_and_photos_wait_for_autofocus() {
        let (controller, mut fake, _) = autofocusing().await;
        controller.send(out_fine());
        let snapshot = wait_snapshot(&controller, |s| s.focus.last_error.is_some()).await;
        assert_eq!(
            snapshot.focus.last_error.as_deref(),
            Some("focus: autofocus is running")
        );
        controller.send(Intent::CameraDir("/photos".into()));
        controller.send(Intent::CameraTakePhoto);
        let snapshot = wait_snapshot(&controller, |s| s.camera.photo != PhotoStatus::Idle).await;
        assert_eq!(
            snapshot.camera.photo,
            PhotoStatus::Failed("autofocus is running".into())
        );
        controller.send(Intent::Autofocus);
        fake.expect_no_command(QUIET).await;
        assert!(controller.snapshot().borrow().autofocus_running());
    }

    #[tokio::test]
    async fn a_refused_move_ends_autofocus_with_the_reason() {
        let (controller, mut fake, port) = autofocusing().await;
        send(&controller, port, run_up_ended()).await;
        assert_eq!(next(&mut fake).await, go_to(-60.0));
        fake.reject(RejectReason::WrongMode).await;
        let snapshot = wait_snapshot(&controller, |s| !s.autofocus_running()).await;
        assert!(
            matches!(&snapshot.focus.autofocus, AutofocusView::Failed(error) if error.contains("refused")),
            "{:?}",
            snapshot.focus.autofocus
        );
    }

    /// After a reboot the angles count from a new zero.
    #[tokio::test]
    async fn a_focus_angle_that_jumped_ends_autofocus() {
        let (controller, mut fake, port) = autofocusing().await;
        let mut jumped = run_up_ended();
        jumped.focus.as_mut().unwrap().epoch = 1;
        send(&controller, port, jumped).await;
        let snapshot = wait_snapshot(&controller, |s| !s.autofocus_running()).await;
        assert_eq!(
            snapshot.focus.autofocus,
            AutofocusView::Failed("the telescope restarted".into())
        );
        fake.expect_no_command(QUIET).await;
    }

    /// A reboot behind a lost link: the new angles count from 0 with the same epoch, so nothing in
    /// the telemetry tells them from the old ones.
    #[tokio::test]
    async fn a_reboot_ends_autofocus() {
        let mut rig = super::reconnect::rig().await;
        let idle = |time_us| Telemetry {
            telescope_time_us: time_us,
            ..with_focus(axis(0.0, None))
        };
        // Sampled before the first move, so the run waits for that to end.
        send_telemetry_to(rig.port, idle(1)).await;
        wait_snapshot(&rig.controller, |s| s.focus.status.angle_deg.is_some()).await;
        rig.controller.send(Intent::Autofocus);
        autofocus_begins(&mut rig.fake).await;
        wait_snapshot(&rig.controller, |s| s.focus.status.target_deg.is_some()).await;
        rig.cut();
        rig.wait_reconnecting().await;
        let mut fake = rig.restore(1_000).await;
        rig.wait_connected().await;
        send_telemetry_to(rig.port, idle(500_000)).await;
        // Live view is asked for again, and nothing else.
        assert!(is_live_view_on(&next(&mut fake).await));
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
        let snapshot = wait_snapshot(&rig.controller, |s| !s.autofocus_running()).await;
        assert_eq!(
            snapshot.focus.autofocus,
            AutofocusView::Failed("the telescope restarted".into())
        );
    }

    /// The stop the session queues for the redial would end a running track as well.
    #[tokio::test]
    async fn cancel_while_the_link_is_down_leaves_the_mount_alone() {
        let mut rig = super::reconnect::rig().await;
        let sample = with_focus(axis(0.0, None));
        send_telemetry_to(rig.port, sample).await;
        wait_snapshot(&rig.controller, |s| s.focus.status.angle_deg.is_some()).await;
        rig.controller.send(Intent::Autofocus);
        autofocus_begins(&mut rig.fake).await;
        wait_snapshot(&rig.controller, |s| s.focus.status.target_deg.is_some()).await;
        rig.cut();
        rig.wait_reconnecting().await;
        rig.controller.send(Intent::AutofocusCancel);
        let snapshot = wait_snapshot(&rig.controller, |s| !s.autofocus_running()).await;
        assert_eq!(snapshot.focus.autofocus, AutofocusView::Stopped);
        let mut fake = rig.restore_running().await;
        assert!(is_live_view_on(&next(&mut fake).await));
        fake.accept().await;
        fake.expect_no_command(QUIET).await;
    }

    #[tokio::test]
    async fn disconnecting_ends_autofocus() {
        let (controller, mut fake, _) = autofocusing().await;
        controller.send(Intent::Disconnect);
        while let Ok(Some(_)) = timeout(QUIET, fake.try_next_command()).await {
            fake.accept().await;
        }
        let snapshot = wait_snapshot_for(Duration::from_secs(5), &controller, |s| {
            s.connection == ConnectionView::Disconnected
        })
        .await;
        assert_eq!(
            snapshot.focus.autofocus,
            AutofocusView::Failed("the link closed".into())
        );
    }

    #[tokio::test]
    async fn autofocus_says_why_it_cannot_start() {
        let failed = |snapshot: &Snapshot| match &snapshot.focus.autofocus {
            AutofocusView::Failed(error) => Some(error.clone()),
            _ => None,
        };
        let controller = spawn();
        controller.send(Intent::Autofocus);
        let snapshot = wait_snapshot(&controller, |s| failed(s).is_some()).await;
        assert_eq!(failed(&snapshot).unwrap(), "not connected");

        let (controller, mut fake, port) = connected().await;
        let mut updating = with_focus(axis(0.0, None));
        updating.set_mode(Mode::Updating);
        send(&controller, port, updating).await;
        controller.send(Intent::Autofocus);
        let snapshot = wait_snapshot(&controller, |s| failed(s).is_some()).await;
        assert_eq!(failed(&snapshot).unwrap(), "the telescope is updating");
        fake.expect_no_command(QUIET).await;
    }
}

mod firmware {
    use super::pointing::send;
    use super::*;
    use ground_core::ota::OtaProgress;
    use ground_core::test_support::synthetic_image;

    fn write_image(dir: &tempfile::TempDir, name: &str, bytes: &[u8]) -> std::path::PathBuf {
        let path = dir.path().join(name);
        std::fs::write(&path, bytes).unwrap();
        path
    }

    #[tokio::test]
    async fn firmware_load_reports_summary_and_errors() {
        let dir = tempfile::tempdir().unwrap();
        let good = write_image(&dir, "good.bin", &synthetic_image("v1.2.3-test", 4096));
        let short = write_image(&dir, "short.bin", &[0xE9; 10]);
        let controller = spawn();

        controller.send(Intent::FirmwareLoad(good.clone()));
        let snapshot = wait_snapshot(&controller, |s| s.firmware.image.is_some()).await;
        let image = snapshot.firmware.image.clone().unwrap();
        assert_eq!(image.version, "v1.2.3-test");
        assert_eq!(image.project, "telescope");
        assert_eq!(image.size, 4096);
        assert_eq!(image.sha256_hex.len(), 64);
        assert_eq!(snapshot.firmware.load_error, None);
        assert_eq!(snapshot.firmware.path, good.display().to_string());

        controller.send(Intent::FirmwareLoad(short.clone()));
        let snapshot = wait_snapshot(&controller, |s| s.firmware.load_error.is_some()).await;
        assert!(snapshot.firmware.image.is_none());
        assert_eq!(snapshot.firmware.path, short.display().to_string());

        controller.send(Intent::FirmwareLoad(dir.path().join("missing.bin")));
        let snapshot = wait_snapshot(&controller, |s| {
            s.firmware
                .load_error
                .as_ref()
                .is_some_and(|e| e.contains("cannot read"))
        })
        .await;
        assert!(snapshot.firmware.image.is_none());
    }

    #[tokio::test]
    async fn firmware_update_runs_and_reports_a_refusal() {
        let dir = tempfile::tempdir().unwrap();
        let path = write_image(&dir, "fw.bin", &synthetic_image("v9", 4096));
        let (controller, mut fake, port) = connected().await;
        send(&controller, port, hold(1_000_000)).await;
        controller.send(Intent::FirmwareLoad(path));
        wait_snapshot(&controller, |s| s.firmware.image.is_some()).await;

        controller.send(Intent::FirmwareUpdate);
        assert!(matches!(
            next(&mut fake).await,
            request::Command::OtaBegin(_)
        ));
        fake.reject(RejectReason::WrongMode).await;
        let snapshot = wait_snapshot(&controller, |s| {
            matches!(s.firmware.progress, Some(OtaProgress::Failed(_)))
        })
        .await;
        assert!(matches!(
            snapshot.firmware.progress,
            Some(OtaProgress::Failed(
                ground_core::ota::OtaError::Refused { .. }
            ))
        ));
    }

    #[tokio::test]
    async fn firmware_update_sends_the_file_as_it_is_now() {
        let dir = tempfile::tempdir().unwrap();
        let path = write_image(&dir, "fw.bin", &synthetic_image("v1", 4096));
        let (controller, mut fake, port) = connected().await;
        send(&controller, port, hold(1_000_000)).await;
        controller.send(Intent::FirmwareLoad(path.clone()));
        wait_snapshot(&controller, |s| s.firmware.image.is_some()).await;

        // A rebuild replaces the file after it was loaded.
        let rebuilt = synthetic_image("v2", 8192);
        std::fs::write(&path, &rebuilt).unwrap();
        controller.send(Intent::FirmwareUpdate);
        let request::Command::OtaBegin(begin) = next(&mut fake).await else {
            panic!("not an OtaBegin");
        };
        assert_eq!(begin.size_bytes, 8192);
        let expected = ground_core::ota::FirmwareImage::parse(path.clone(), rebuilt).unwrap();
        assert_eq!(begin.sha256, expected.sha256.to_vec());
        fake.reject(RejectReason::WrongMode).await;
        let snapshot = wait_snapshot(&controller, |s| {
            matches!(s.firmware.progress, Some(OtaProgress::Failed(_)))
        })
        .await;
        assert_eq!(snapshot.firmware.image.as_ref().unwrap().version, "v2");
    }

    #[tokio::test]
    async fn firmware_update_refuses_a_file_that_no_longer_loads() {
        let dir = tempfile::tempdir().unwrap();
        let path = write_image(&dir, "fw.bin", &synthetic_image("v1", 4096));
        let (controller, mut fake, port) = connected().await;
        send(&controller, port, hold(1_000_000)).await;
        controller.send(Intent::FirmwareLoad(path.clone()));
        wait_snapshot(&controller, |s| s.firmware.image.is_some()).await;

        std::fs::write(&path, [0xE9; 10]).unwrap();
        controller.send(Intent::FirmwareUpdate);
        let snapshot = wait_snapshot(&controller, |s| s.firmware.load_error.is_some()).await;
        assert!(snapshot.firmware.image.is_none());
        assert!(snapshot.firmware.progress.is_none());
        fake.expect_no_command(Duration::from_millis(200)).await;
    }

    /// A controller whose update task has ended with `last` as its final progress, which the
    /// controller has not taken yet; it last saw `Sending`.
    async fn ended_update(last: OtaProgress) -> Controller {
        let (snapshot, _) = watch::channel(Arc::default());
        let mut controller = Controller::new(config(), snapshot, Arc::default());
        let (progress, updates) = watch::channel(OtaProgress::Sending { sent: 0, total: 1 });
        let task = tokio::spawn(async move {
            progress.send_replace(last);
        });
        while !task.is_finished() {
            tokio::task::yield_now().await;
        }
        controller.firmware.progress = Some(OtaProgress::Sending { sent: 0, total: 1 });
        controller.firmware.updates = Some(updates);
        controller.firmware.task = Some(task);
        controller
    }

    #[tokio::test]
    async fn session_close_keeps_an_outcome_not_yet_taken() {
        let mut controller = ended_update(OtaProgress::Done {
            version: "v2".into(),
        })
        .await;
        controller.firmware_session_closed();
        assert!(matches!(
            controller.firmware_view().progress,
            Some(OtaProgress::Done { version }) if version == "v2"
        ));
    }

    #[tokio::test]
    async fn session_close_fails_an_update_that_ended_without_an_outcome() {
        let mut controller = ended_update(OtaProgress::Rebooting).await;
        controller.firmware_session_closed();
        let view = controller.firmware_view();
        assert!(!view.updating(), "{:?}", view.progress);
        assert!(matches!(
            view.progress,
            Some(OtaProgress::Failed(ground_core::ota::OtaError::Session(_)))
        ));
    }

    #[tokio::test]
    async fn firmware_update_without_a_session_does_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let path = write_image(&dir, "fw.bin", &synthetic_image("v9", 4096));
        let controller = spawn();
        controller.send(Intent::FirmwareLoad(path));
        wait_snapshot(&controller, |s| s.firmware.image.is_some()).await;
        controller.send(Intent::FirmwareUpdate);
        let snapshot = wait_snapshot(&controller, |s| {
            s.log
                .iter()
                .any(|e| e.kind == LogKind::Warning && e.text.contains("firmware: not connected"))
        })
        .await;
        assert!(snapshot.firmware.progress.is_none());
    }
}

mod camera {
    use super::reconnect::rig;
    use super::*;
    use starfinder_proto::{
        AxisState, CameraConfig, CameraConfigReply, CameraState, CaptureHeader, CaptureReply,
        LiveView, LiveViewChunk, Message, camera_state, response,
    };
    use tokio::io::AsyncWriteExt;

    const MANUAL: CameraSettings = CameraSettings {
        auto_exposure: false,
        exposure_us: 1_500,
        gain: 2.0,
    };

    /// A 16 × 8 grey JPEG.
    const JPEG: &[u8] = include_bytes!("testdata/grey_16x8.jpg");

    fn is_config(command: &request::Command, settings: CameraSettings) -> bool {
        let expected = CameraConfig {
            auto_exposure: settings.auto_exposure,
            exposure_us: settings.exposure_us,
            gain: settings.gain,
        };
        *command == request::Command::CameraConfig(expected)
    }

    fn is_live_view(command: &request::Command, on: bool) -> bool {
        matches!(command, request::Command::LiveView(LiveView { enabled, .. }) if *enabled == on)
    }

    /// Takes the next command as `settings` and applies them.
    async fn apply_settings(fake: &mut Fake, settings: CameraSettings) {
        let command = next(fake).await;
        assert!(is_config(&command, settings), "{command:?}");
        fake.reply(response::Result::CameraConfig(CameraConfigReply {
            auto_exposure: settings.auto_exposure,
            exposure_us: settings.exposure_us,
            gain: settings.gain,
            exposure_min_us: 81,
            exposure_max_us: 33_270,
            gain_max: 31.0,
        }))
        .await;
    }

    async fn accept_live_view(fake: &mut Fake, on: bool) {
        let command = next(fake).await;
        assert!(is_live_view(&command, on), "{command:?}");
        fake.accept().await;
    }

    #[tokio::test]
    async fn camera_settings_resent_on_reconnect() {
        let mut rig = rig().await;
        rig.controller.send(Intent::CameraSettings(MANUAL));
        apply_settings(&mut rig.fake, MANUAL).await;
        let snapshot = wait_snapshot(&rig.controller, |s| s.camera.limits.is_some()).await;
        assert_eq!(snapshot.camera.limits.unwrap().exposure_max_us, 33_270);
        rig.controller.send(Intent::CameraLiveView(true));
        accept_live_view(&mut rig.fake, true).await;

        rig.cut();
        rig.wait_reconnecting().await;
        // The telescope rebooted: it is back on auto exposure with live view off.
        let mut fake = rig.restore(1_000).await;
        apply_settings(&mut fake, MANUAL).await;
        accept_live_view(&mut fake, true).await;
    }

    fn in_live_view(time_us: u64) -> Telemetry {
        let mut camera = CameraState::default();
        camera.set_state(camera_state::State::LiveView);
        Telemetry {
            camera: Some(camera),
            ..hold(time_us)
        }
    }

    /// Turned off while the link was down: the telescope, which kept running, is told after.
    #[tokio::test]
    async fn live_view_turned_off_while_the_link_is_down_is_sent_after() {
        let mut rig = rig().await;
        rig.controller.send(Intent::CameraLiveView(true));
        accept_live_view(&mut rig.fake, true).await;
        send_telemetry_to(rig.port, in_live_view(rig.clock_now_us())).await;
        wait_snapshot(&rig.controller, |s| s.telemetry.is_some()).await;
        rig.cut();
        rig.wait_reconnecting().await;
        rig.controller.send(Intent::CameraLiveView(false));
        wait_snapshot(&rig.controller, |s| !s.camera.live_view_on).await;

        let mut fake = rig.restore_running().await;
        rig.wait_connected().await;
        send_telemetry_to(rig.port, in_live_view(rig.clock_now_us())).await;
        accept_live_view(&mut fake, false).await;
    }

    #[tokio::test]
    async fn settings_changed_quickly_send_only_the_latest() {
        let (controller, mut fake, _) = connected().await;
        let with = |exposure_us| CameraSettings {
            exposure_us,
            ..MANUAL
        };
        for exposure_us in [100, 200, 300, 400] {
            controller.send(Intent::CameraSettings(with(exposure_us)));
        }
        // The rest waits until the first is answered, by when all have been taken.
        tokio::time::sleep(Duration::from_millis(50)).await;
        apply_settings(&mut fake, with(100)).await;
        apply_settings(&mut fake, with(400)).await;
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn live_view_refused_while_updating_is_sent_again_after() {
        let (controller, mut fake, port) = connected().await;
        let updating = Telemetry {
            mode: Mode::Updating as i32,
            ..hold(1_000_000)
        };
        send_telemetry_to(port, updating).await;
        wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
        controller.send(Intent::CameraLiveView(true));
        assert!(is_live_view(&next(&mut fake).await, true));
        fake.reject(RejectReason::WrongMode).await;
        wait_snapshot(&controller, |s| s.camera.error.is_some()).await;
        fake.expect_no_command(Duration::from_millis(100)).await;

        send_telemetry_to(port, hold(1_100_000)).await;
        accept_live_view(&mut fake, true).await;
        wait_snapshot(&controller, |s| s.camera.error.is_none()).await;
    }

    #[tokio::test]
    async fn live_view_left_on_by_an_earlier_session_is_turned_off() {
        let (_controller, mut fake, port) = connected().await;
        send_telemetry_to(port, in_live_view(1_000_000)).await;
        accept_live_view(&mut fake, false).await;
    }

    #[tokio::test]
    async fn live_view_frames_are_decoded_for_the_page() {
        let live_view_port = free_udp_port();
        let (controller, mut fake, _) = connected_with(ControllerConfig {
            live_view_addr: local(live_view_port),
            ..config()
        })
        .await;
        controller.send(Intent::CameraLiveView(true));
        accept_live_view(&mut fake, true).await;
        let chunk = LiveViewChunk {
            frame_id: 1,
            chunk_index: 0,
            chunk_count: 1,
            data: JPEG.to_vec(),
        };
        let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        socket
            .send_to(&chunk.encode_to_vec(), local(live_view_port))
            .unwrap();
        let snapshot = wait_snapshot(&controller, |s| s.camera.latest_frame.is_some()).await;
        let frame = snapshot.camera.latest_frame.clone().unwrap();
        assert_eq!(frame.size, [16, 8]);
        assert_eq!(frame.rgb.len(), 16 * 8 * 3);
        assert_eq!(snapshot.camera.stats.shown, 1);

        controller.send(Intent::CameraLiveView(false));
        wait_snapshot(&controller, |s| s.camera.latest_frame.is_none()).await;
    }

    /// Answers the next command, a `Capture`, and sends `jpeg` as photo 7.
    async fn serve_photo(fake: &mut Fake, jpeg: &[u8]) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let command = next(fake).await;
        assert!(
            matches!(command, request::Command::Capture(_)),
            "{command:?}"
        );
        fake.reply(response::Result::Capture(CaptureReply {
            capture_id: 7,
            port: listener.local_addr().unwrap().port().into(),
        }))
        .await;
        let (mut stream, _) = timeout(WAIT, listener.accept()).await.unwrap().unwrap();
        let mut bytes = CaptureHeader {
            capture_id: 7,
            size_bytes: jpeg.len() as u32,
        }
        .encode_length_delimited_to_vec();
        bytes.extend_from_slice(jpeg);
        stream.write_all(&bytes).await.unwrap();
    }

    fn files(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
        std::fs::read_dir(dir)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .collect()
    }

    #[tokio::test]
    async fn take_photo_saves_with_metadata() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, mut fake, port) = connected().await;
        let axis = |angle_deg| {
            Some(AxisState {
                angle_deg,
                ..Default::default()
            })
        };
        let telemetry = Telemetry {
            az: axis(10.0),
            el: axis(20.0),
            focus: axis(30.0),
            ..hold(1_000_000)
        };
        send_telemetry_to(port, telemetry).await;
        wait_snapshot(&controller, |s| s.telemetry.is_some()).await;
        controller.send(Intent::CameraDir(dir.path().into()));
        // Pressed right after a change of settings: the photo waits for them.
        controller.send(Intent::CameraSettings(MANUAL));
        controller.send(Intent::CameraTakePhoto);
        apply_settings(&mut fake, MANUAL).await;
        serve_photo(&mut fake, JPEG).await;

        // Saving waits for the disk, which may be busy.
        let saving = Duration::from_secs(20);
        let snapshot = wait_snapshot_for(saving, &controller, |s| {
            matches!(s.camera.photo, PhotoStatus::Saved(_))
        })
        .await;
        let PhotoStatus::Saved(path) = &snapshot.camera.photo else {
            unreachable!()
        };
        assert!(path.to_str().unwrap().ends_with("_untracked.jpg"));
        assert_eq!(std::fs::read(path).unwrap(), JPEG);
        assert_eq!(snapshot.camera.last_photo.as_ref().unwrap().size, [16, 8]);
        let sidecar = std::fs::read_to_string(path.with_extension("json")).unwrap();
        for line in [
            "\"az_axis_deg\": 10.0",
            "\"el_axis_deg\": 20.0",
            "\"focus_deg\": 30.0",
            "\"auto_exposure\": false",
            "\"exposure_us\": 1500",
            "\"gain\": 2.0",
            "\"capture_id\": 7",
            "\"firmware_version\": \"test-fw\"",
        ] {
            assert!(sidecar.contains(line), "{line} not in {sidecar}");
        }
    }

    async fn photo_failure(controller: &ControllerHandle) -> String {
        let snapshot = wait_snapshot(controller, |s| {
            matches!(s.camera.photo, PhotoStatus::Failed(_))
        })
        .await;
        let PhotoStatus::Failed(error) = &snapshot.camera.photo else {
            unreachable!()
        };
        assert!(logged(&snapshot, LogKind::Warning));
        error.clone()
    }

    #[tokio::test]
    async fn take_photo_without_folder_refused() {
        let (controller, mut fake, _) = connected().await;
        controller.send(Intent::CameraTakePhoto);
        assert!(photo_failure(&controller).await.contains("folder"));
        fake.expect_no_command(Duration::from_millis(100)).await;
    }

    #[tokio::test]
    async fn a_corrupt_photo_is_not_saved() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, mut fake, _) = connected().await;
        controller.send(Intent::CameraDir(dir.path().into()));
        controller.send(Intent::CameraTakePhoto);
        serve_photo(&mut fake, &[0; 500]).await;
        assert!(photo_failure(&controller).await.contains("corrupt"));
        assert_eq!(files(dir.path()), Vec::<std::path::PathBuf>::new());
    }

    #[tokio::test]
    async fn a_photo_the_telescope_refuses_fails_with_the_reason() {
        let dir = tempfile::tempdir().unwrap();
        let (controller, mut fake, _) = connected().await;
        controller.send(Intent::CameraDir(dir.path().into()));
        controller.send(Intent::CameraTakePhoto);
        next(&mut fake).await;
        fake.reject(RejectReason::CameraBusy).await;
        assert!(photo_failure(&controller).await.contains("CameraBusy"));
    }
}
