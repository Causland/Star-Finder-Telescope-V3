//! The controller against `telescope-sim`. These never skip: without the simulator binary
//! they fail with the command that builds it.

use ground_core::tracker::TrackPhase;
use ground_ui::controller::{
    AutofocusView, CentreView, ConnectionView, ControllerConfig, ControllerHandle, Dir, Intent,
    LogKind, OrientationView, Snapshot,
};
use starfinder_proto::Mode;
use std::net::{SocketAddr, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::time::{Instant, sleep, timeout};

/// A controller and the task standing in for the UI's frames, which keeps jogs alive.
struct App {
    controller: Arc<ControllerHandle>,
    alive: Arc<AtomicBool>,
    /// The command address of the simulator `start_sim` started.
    sim: Mutex<Option<SocketAddr>>,
}

impl App {
    fn new() -> App {
        App::with_config(ControllerConfig {
            telescope_log_addr: ([127, 0, 0, 1], 0).into(),
            ..ControllerConfig::default()
        })
    }

    fn with_config(config: ControllerConfig) -> App {
        let controller = Arc::new(ControllerHandle::spawn(
            &tokio::runtime::Handle::current(),
            config,
        ));
        let alive = Arc::new(AtomicBool::new(true));
        let flag = alive.clone();
        let intents = controller.clone();
        tokio::spawn(async move {
            while flag.load(Ordering::Relaxed) {
                intents.send(Intent::Heartbeat);
                sleep(Duration::from_millis(30)).await;
            }
        });
        App {
            controller,
            alive,
            sim: Mutex::new(None),
        }
    }

    fn send(&self, intent: Intent) {
        self.controller.send(intent);
    }

    fn snapshot(&self) -> Arc<Snapshot> {
        self.controller.snapshot().borrow().clone()
    }

    async fn wait(&self, within: Duration, f: impl FnMut(&Arc<Snapshot>) -> bool) -> Arc<Snapshot> {
        let mut rx = self.controller.snapshot();
        match timeout(within, rx.wait_for(f)).await {
            Ok(Ok(snapshot)) => snapshot.clone(),
            _ => panic!(
                "snapshot did not match within {within:?}; last: {:#?}",
                self.snapshot()
            ),
        }
    }

    async fn start_sim(&self) -> Arc<Snapshot> {
        self.send(Intent::StartSim);
        let snapshot = self
            .wait(Duration::from_secs(15), |s| {
                matches!(
                    s.connection,
                    ConnectionView::Connected { .. } | ConnectionView::Failed { .. }
                )
            })
            .await;
        assert!(
            matches!(snapshot.connection, ConnectionView::Connected { .. }),
            "StartSim failed: {:?}",
            snapshot.connection
        );
        assert!(snapshot.sim_running);
        if let ConnectionView::Connected { telescope } = snapshot.connection {
            *self.sim.lock().unwrap() = Some(telescope);
        }
        self.wait(Duration::from_secs(3), |s| mode(s) == Some(Mode::Hold))
            .await
    }

    /// Fails unless the simulator `start_sim` started is gone: nothing takes connections
    /// at its command address any more.
    fn assert_sim_gone(&self) {
        if let Some(telescope) = *self.sim.lock().unwrap() {
            let connected = TcpStream::connect_timeout(&telescope, Duration::from_millis(500));
            assert!(
                connected.is_err(),
                "the simulator still listens on {telescope}"
            );
        }
    }

    /// Ends the app: the simulator must be gone afterwards.
    async fn exit(self) {
        let (done, done_rx) = tokio::sync::oneshot::channel();
        self.send(Intent::Exit(done));
        timeout(Duration::from_secs(5), done_rx)
            .await
            .expect("exit did not finish")
            .unwrap();
        self.alive.store(false, Ordering::Relaxed);
        self.assert_sim_gone();
    }
}

fn mode(s: &Snapshot) -> Option<Mode> {
    s.telemetry.as_ref().map(|t| t.mode())
}

fn az(s: &Snapshot) -> f64 {
    s.telemetry
        .as_ref()
        .and_then(|t| t.az.as_ref())
        .map_or(f64::NAN, |a| f64::from(a.angle_deg))
}

#[tokio::test(flavor = "multi_thread")]
async fn start_sim_connects_and_shows_telemetry() {
    let app = App::new();
    let snapshot = app.start_sim().await;
    assert!(snapshot.counters.telemetry_count > 0);
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn the_simulators_log_lines_reach_the_log() {
    let app = App::new();
    app.start_sim().await;
    // A jog changes the mode, which the simulator logs as an event.
    app.send(Intent::SetRate(2.0));
    app.send(Intent::JogPressed(Dir::AzPlus));
    let snapshot = app
        .wait(Duration::from_secs(5), |s| {
            s.log.iter().any(|e| {
                matches!(e.kind, LogKind::Telescope { .. }) && e.text.contains("event: mode")
            })
        })
        .await;
    assert!(snapshot.log.iter().any(|e| e.kind != LogKind::Info));
    app.send(Intent::JogReleased(Dir::AzPlus));
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn disconnect_ends_the_simulator() {
    let app = App::new();
    app.start_sim().await;
    app.send(Intent::Disconnect);
    app.wait(Duration::from_secs(5), |s| {
        s.connection == ConnectionView::Disconnected && !s.sim_running
    })
    .await;
    app.assert_sim_gone();
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn rate_jog_moves_and_release_stops() {
    let app = App::new();
    let start = az(&*app.start_sim().await);
    app.send(Intent::SetRate(5.0));
    app.send(Intent::JogPressed(Dir::AzPlus));
    sleep(Duration::from_secs(2)).await;
    let moved = az(&app.snapshot()) - start;
    assert!(moved >= 5.0, "az moved only {moved}° in 2 s at 5 °/s");

    app.send(Intent::JogReleased(Dir::AzPlus));
    app.wait(Duration::from_secs(1), |s| mode(s) == Some(Mode::Hold))
        .await;
    // The sim's encoder counts 0.348° and jitters by up to two counts (0.695°) when still,
    // so ±0.5° cannot hold for the measured az; the band is two counts (see the task report).
    let held = az(&app.snapshot());
    let mut widest: f64 = 0.0;
    for _ in 0..10 {
        sleep(Duration::from_millis(100)).await;
        widest = widest.max((az(&app.snapshot()) - held).abs());
    }
    assert!(
        widest <= 0.75,
        "measured az moved {widest}° after the release"
    );
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn heartbeat_gap_stops_the_mount() {
    let app = App::new();
    app.start_sim().await;
    app.send(Intent::SetRate(5.0));
    app.send(Intent::JogPressed(Dir::AzPlus));
    app.wait(Duration::from_secs(2), |s| mode(s) == Some(Mode::Manual))
        .await;

    // The UI goes quiet; the controller's watchdog must stop the mount by itself.
    app.alive.store(false, Ordering::Relaxed);
    app.wait(Duration::from_secs(1), |s| mode(s) != Some(Mode::Manual))
        .await;
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn sweep_plot_path_matches_setpoint() {
    let app = App::new();
    app.start_sim().await;
    app.send(Intent::TrackSweep {
        az_rate_dps: 2.0,
        el_rate_dps: 0.0,
        duration: None,
    });
    let began = Instant::now();
    app.wait(Duration::from_secs(5), |s| {
        s.series.az.path.iter().any(|p| p[1].is_finite())
    })
    .await;
    sleep(Duration::from_secs(5).saturating_sub(began.elapsed())).await;
    let snapshot = app.snapshot();
    let az = &snapshot.series.az;
    let first = az.path.iter().find(|p| p[1].is_finite()).unwrap()[0];

    let mut checked = 0;
    for path in &az.path {
        if path[0] < first + 2.0 || !path[1].is_finite() {
            continue;
        }
        // Paired by time: every path point has the setpoint of the same sample.
        let setpoint = az
            .setpoint
            .iter()
            .find(|setpoint| setpoint[0] == path[0])
            .unwrap_or_else(|| panic!("no setpoint at x = {}", path[0]));
        if !setpoint[1].is_finite() {
            continue;
        }
        let error = setpoint[1] - path[1];
        assert!(
            error.abs() <= 0.05,
            "setpoint {} is {error}° from the path {} at x = {}",
            setpoint[1],
            path[1],
            path[0]
        );
        checked += 1;
    }
    assert!(checked > 10, "only {checked} samples to compare");
    app.send(Intent::Stop);
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn missing_sim_is_reported() {
    let app = App::with_config(ControllerConfig {
        sim_binary: Some("/nonexistent/telescope-sim".into()),
        ..ControllerConfig::default()
    });
    app.send(Intent::StartSim);
    let snapshot = app
        .wait(Duration::from_secs(3), |s| {
            matches!(s.connection, ConnectionView::Failed { .. })
        })
        .await;
    let ConnectionView::Failed { error } = &snapshot.connection else {
        unreachable!()
    };
    assert!(error.contains("cmake --build"), "error: {error}");
    assert!(!snapshot.sim_running);
    app.exit().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn link_drop_reconnects_and_keeps_the_track() {
    use ground_core::test_support::relay::Relay;
    use ground_ui::sim::{SimProcess, find_binary};

    let sim = SimProcess::start(&find_binary().expect("telescope-sim binary")).expect("sim starts");
    let relay = Relay::start(sim.telescope).await;
    let app = App::new();
    app.send(Intent::Connect {
        telescope: relay.addr(),
        telemetry: SocketAddr::from(([127, 0, 0, 1], sim.telemetry_port)),
    });
    app.wait(Duration::from_secs(10), |s| {
        matches!(s.connection, ConnectionView::Connected { .. }) && mode(s) == Some(Mode::Hold)
    })
    .await;
    app.send(Intent::TrackSweep {
        az_rate_dps: 2.0,
        el_rate_dps: 0.0,
        duration: None,
    });
    app.wait(Duration::from_secs(5), |s| {
        s.track
            .as_ref()
            .is_some_and(|t| t.phase == TrackPhase::Tracking)
    })
    .await;
    sleep(Duration::from_secs(1)).await;

    // Cut the command link for 2 s.
    relay.refuse(true);
    relay.sever();
    app.wait(Duration::from_secs(5), |s| {
        matches!(s.connection, ConnectionView::Reconnecting { .. })
    })
    .await;
    sleep(Duration::from_secs(2)).await;
    relay.refuse(false);
    let snapshot = app
        .wait(Duration::from_secs(10), |s| {
            matches!(s.connection, ConnectionView::Connected { .. })
                && s.track
                    .as_ref()
                    .is_some_and(|t| t.phase == TrackPhase::Tracking)
        })
        .await;
    assert!(
        snapshot.last_track_end.is_none(),
        "{:?}",
        snapshot.last_track_end
    );
    let logged = |text: &str| snapshot.log.iter().any(|entry| entry.text.contains(text));
    assert!(logged("link lost"), "{:#?}", snapshot.log);
    assert!(logged("reconnected after"), "{:#?}", snapshot.log);
    assert!(!logged("rebooted"), "{:#?}", snapshot.log);

    app.send(Intent::Stop);
    app.wait(Duration::from_secs(5), |s| s.track.is_none())
        .await;
    app.send(Intent::Disconnect);
    app.wait(Duration::from_secs(5), |s| {
        s.connection == ConnectionView::Disconnected
    })
    .await;
    app.exit().await;
}

/// The simulated picture is sharpest at a focus of 40°; the telescope ends a focus move within
/// 3° of its target.
#[tokio::test(flavor = "multi_thread")]
async fn autofocus_finds_the_simulators_best_focus() {
    // On the test disk: the sky is only bright where a target is.
    let app = App::with_config(ControllerConfig {
        telescope_log_addr: ([127, 0, 0, 1], 0).into(),
        sim_sky: false,
        ..ControllerConfig::default()
    });
    app.start_sim().await;
    app.send(Intent::Autofocus);
    let snapshot = app
        .wait(Duration::from_secs(90), |s| {
            matches!(
                s.focus.autofocus,
                AutofocusView::Done { .. } | AutofocusView::Failed(_)
            )
        })
        .await;
    let AutofocusView::Done { angle_deg } = snapshot.focus.autofocus else {
        panic!("{:?}", snapshot.focus.autofocus);
    };
    assert!((angle_deg - 40.0).abs() <= 4.0, "{angle_deg}");
    app.exit().await;
}

/// What a user does under the simulated sky: orient, go to a target, focus on it if it shows, then
/// centre and sync.
#[tokio::test(flavor = "multi_thread")]
async fn centres_and_syncs_on_the_brightest_target_up() {
    let app = App::new();
    app.start_sim().await;
    let fixed = |s: &Snapshot| s.telemetry.as_ref().is_some_and(|t| t.gps.is_some());
    app.wait(Duration::from_secs(15), |s| {
        fixed(s) && !s.pointing.stars.is_empty()
    })
    .await;
    app.send(Intent::Orient);
    let snapshot = app
        .wait(Duration::from_secs(60), |s| {
            matches!(s.pointing.orientation, OrientationView::Oriented { .. })
        })
        .await;
    let row = snapshot
        .pointing
        .stars
        .iter()
        .filter(|row| (20.0..70.0).contains(&row.el_deg))
        .min_by(|a, b| a.magnitude.unwrap().total_cmp(&b.magnitude.unwrap()))
        .expect("a star");
    println!("{row:?}");
    app.send(Intent::GoToTarget(row.target));
    app.wait(Duration::from_secs(60), |s| {
        s.track
            .as_ref()
            .is_some_and(|t| t.phase == TrackPhase::Tracking)
            && !s.pointing.landing
    })
    .await;
    app.send(Intent::Centre);
    let snapshot = app
        .wait(Duration::from_secs(200), |s| {
            matches!(
                s.pointing.centre,
                CentreView::Done { .. } | CentreView::Failed(_)
            )
        })
        .await;
    let CentreView::Done { picture_width_deg } = snapshot.pointing.centre else {
        panic!("{:?}", snapshot.pointing.centre);
    };
    assert!((picture_width_deg - 2.4).abs() < 0.5, "{picture_width_deg}");
    let snapshot = app
        .wait(Duration::from_secs(5), |s| s.pointing.sync.is_some())
        .await;
    let sync = snapshot.pointing.sync.unwrap();
    // The scenario's magnetometer is off by a degree or two of heading.
    assert!(
        sync.az_deg.abs() < 5.0 && sync.el_deg.abs() < 1.0,
        "{sync:?}"
    );
    println!("{sync:?}");
    app.exit().await;
}
