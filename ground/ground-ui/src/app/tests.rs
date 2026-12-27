//! Smoke tests of the pages: each render function is driven with a hand-built snapshot and
//! the intents it returns are collected.

use super::camera::{self, CameraPage};
use super::config::ConfigState;
use super::firmware::{self, FirmwareState};
use super::log::LogState;
use super::{
    EXIT_MARGIN, GroundApp, HeaderState, MotionState, Page, config, header, log, log_color, motion,
    overview, pointing, stop_wins, telemetry,
};
use crate::controller::{
    AutofocusView, CameraLimits, CentreView, ConnectionView, ControllerHandle, Counters,
    DecodedImage, Dir, FocusDir, FocusView, ImageSummary, Intent, JogMode, LogEntry, LogKind,
    OrientationView, PhotoStatus, PointingView, Snapshot, StepSize, TargetRow, TelescopeLevel,
};
use eframe::egui;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use ephemeris::{Body, Target};
use ground_core::autofocus::Progress;
use ground_core::camera::CameraSettings;
use ground_core::centre::Progress as CentreProgress;
use ground_core::config_fields::{Kind, Value, fields, partial_config};
use ground_core::ota::{OtaError, OtaProgress};
use ground_core::pointing::AxisOffset;
use starfinder_proto::{
    AxisState, CameraState, FaultReason, GpsFix, ImuState, LinkStats, Mode, OtaFailure,
    SystemState, Telemetry, TrajectoryState, Vec3, camera_state, fault_reason,
};
use std::sync::Arc;
use std::time::{Duration, UNIX_EPOCH};
use tokio::sync::{mpsc, watch};

/// What a test harness keeps between frames: the page's own state and every intent it
/// returned so far.
struct Collected<S> {
    state: S,
    intents: Vec<Intent>,
}

impl<S> Collected<S> {
    fn new(state: S) -> Self {
        Collected {
            state,
            intents: Vec::new(),
        }
    }
}

fn header_harness(snapshot: Snapshot) -> Harness<'static, Collected<HeaderState>> {
    Harness::new_ui_state(
        move |ui, collected: &mut Collected<HeaderState>| {
            let intents = header::show(ui, &snapshot, &mut collected.state);
            collected.intents.extend(intents);
        },
        Collected::new(HeaderState::default()),
    )
}

fn motion_harness(snapshot: Snapshot) -> Harness<'static, Collected<MotionState>> {
    Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<MotionState>| {
                let intents = motion::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(MotionState::default()),
        )
}

#[test]
fn stop_button_sends_stop() {
    let mut harness = header_harness(Snapshot::default());
    harness.get_by_label("Stop").click();
    harness.run();
    assert!(
        harness
            .state()
            .intents
            .iter()
            .any(|intent| matches!(intent, Intent::Stop)),
        "{:?}",
        harness.state().intents
    );
}

#[test]
fn stop_not_confirmed_is_shown() {
    let snapshot = Snapshot {
        stop_unconfirmed: Some("timeout".into()),
        ..Snapshot::default()
    };
    let mut harness = header_harness(snapshot);
    harness.run();
    harness.get_by_label("STOP NOT CONFIRMED");
}

#[test]
fn arrow_key_press_and_release_on_motion_page() {
    let mut harness = motion_harness(Snapshot::default());
    harness.run();
    harness.key_down(egui::Key::ArrowUp);
    harness.run();
    harness.key_up(egui::Key::ArrowUp);
    harness.run();
    let jogs: Vec<_> = harness
        .state()
        .intents
        .iter()
        .filter(|intent| matches!(intent, Intent::JogPressed(_) | Intent::JogReleased(_)))
        .collect();
    assert!(
        matches!(
            jogs.as_slice(),
            [
                Intent::JogPressed(Dir::ElPlus),
                Intent::JogReleased(Dir::ElPlus)
            ]
        ),
        "{jogs:?}"
    );
}

#[test]
fn step_mode_click_sends_step() {
    let mut harness = motion_harness(connected(None));
    harness.get_by_label("Step").click();
    harness.run();
    harness.get_by_label("az +").click();
    harness.run();
    let intents = &harness.state().intents;
    assert!(
        intents
            .iter()
            .any(|intent| matches!(intent, Intent::Step(Dir::AzPlus))),
        "{intents:?}"
    );
    assert!(
        !intents
            .iter()
            .any(|intent| matches!(intent, Intent::JogPressed(_))),
        "{intents:?}"
    );
}

#[test]
fn overview_renders_without_connection() {
    let snapshot = Snapshot::default();
    let mut harness = Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, header_state: &mut HeaderState| {
                header::show(ui, &snapshot, header_state);
                overview::show(ui, &snapshot);
            },
            HeaderState::default(),
        );
    harness.run();
    harness.get_by_label("Disconnected");
}

#[test]
fn plots_draw_series_with_gaps() {
    // A NaN y marks a gap; it must break the line, not reach the tessellator.
    let mut snapshot = Snapshot::default();
    let with_gap = vec![
        [-2.0, 1.0],
        [-1.5, 1.2],
        [-1.0, f64::NAN],
        [-0.5, 1.4],
        [0.0, 1.5],
    ];
    let series = Arc::make_mut(&mut snapshot.series);
    for axis in [&mut series.az, &mut series.el] {
        axis.path = with_gap.clone();
        axis.setpoint = with_gap.clone();
        axis.measured = with_gap.clone();
        axis.error = with_gap.clone();
    }
    let mut harness = motion_harness(snapshot.clone());
    harness.run();
    let mut harness = Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui(move |ui| {
            overview::show(ui, &snapshot);
        });
    harness.run();
}

/// The header and the Motion page in one frame, as the window draws them. The header shows no
/// connection: the test fonts have no "●".
fn window_harness(snapshot: Snapshot) -> Harness<'static, Collected<(HeaderState, MotionState)>> {
    let header_snapshot = Snapshot {
        connection: ConnectionView::Disconnected,
        ..snapshot.clone()
    };
    Harness::builder()
        .with_size([1200.0, 900.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<(HeaderState, MotionState)>| {
                let (header_state, motion_state) = &mut collected.state;
                let mut intents = header::show(ui, &header_snapshot, header_state);
                intents.extend(motion::show(ui, &snapshot, motion_state));
                collected.intents.extend(intents);
            },
            Collected::new((HeaderState::default(), MotionState::default())),
        )
}

#[test]
fn space_stops_without_pressing_the_focused_button() {
    let mut harness = window_harness(connected(None));
    harness.run();
    harness.get_by_label("Go").focus();
    harness.run();
    assert!(harness.get_by_label("Go").is_focused());
    harness.key_press(egui::Key::Space);
    harness.run();
    let intents = &harness.state().intents;
    assert!(
        intents.iter().any(|intent| matches!(intent, Intent::Stop)),
        "{intents:?}"
    );
    assert!(
        !intents
            .iter()
            .any(|intent| matches!(intent, Intent::GoTo { .. })),
        "{intents:?}"
    );
}

#[test]
fn escape_stops_while_typing_and_space_does_not() {
    let mut harness = window_harness(Snapshot::default());
    harness.run();
    harness
        .get_by_role_and_label(egui::accesskit::Role::TextInput, "telescope")
        .focus();
    harness.run();
    assert!(harness.ctx.text_edit_focused());
    let stops = |harness: &Harness<'_, Collected<(HeaderState, MotionState)>>| {
        let intents = &harness.state().intents;
        intents
            .iter()
            .filter(|intent| matches!(intent, Intent::Stop))
            .count()
    };
    harness.key_press(egui::Key::Space);
    harness.run();
    assert_eq!(stops(&harness), 0, "{:?}", harness.state().intents);
    harness.key_press(egui::Key::Escape);
    harness.run();
    assert_eq!(stops(&harness), 1, "{:?}", harness.state().intents);
}

fn disabled<S>(harness: &Harness<'_, Collected<S>>, label: &str) -> bool {
    harness.get_by_label(label).accesskit_node().is_disabled()
}

#[test]
fn moves_are_greyed_while_a_stop_is_unconfirmed() {
    let mut harness = motion_harness(connected(None));
    harness.run();
    assert!(!disabled(&harness, "Go"));
    assert!(!disabled(&harness, "Start sweep"));

    let snapshot = Snapshot {
        stop_unconfirmed: Some("rejected: Busy".into()),
        ..connected(None)
    };
    let mut harness = motion_harness(snapshot);
    harness.run();
    assert!(disabled(&harness, "Go"));
    assert!(disabled(&harness, "Start sweep"));
    harness.get_by_label("Step").click();
    harness.run();
    assert!(disabled(&harness, "az +"));
    harness.key_press(egui::Key::ArrowUp);
    harness.run();
    let intents = &harness.state().intents;
    assert!(
        !intents.iter().any(|intent| matches!(
            intent,
            Intent::Step(_) | Intent::GoTo { .. } | Intent::TrackSweep { .. }
        )),
        "{intents:?}"
    );
}

#[test]
fn moves_are_greyed_without_a_link() {
    let reconnecting = Snapshot {
        connection: ConnectionView::Reconnecting {
            since: std::time::SystemTime::now(),
            attempts: 1,
        },
        ..Snapshot::default()
    };
    for (snapshot, why) in [
        (Snapshot::default(), "not connected"),
        (
            reconnecting,
            "reconnecting — try again when the link is back",
        ),
    ] {
        let mut harness = motion_harness(snapshot);
        harness.run();
        for label in ["Go", "Start sweep", "az +"] {
            assert!(disabled(&harness, label), "{label}, {why}");
        }
        // The Focus panel may say the same.
        let shown = harness.query_all_by_label(why).count();
        harness.get_by_label("Go").hover();
        harness.run();
        assert_eq!(harness.query_all_by_label(why).count(), shown + 1, "{why}");
        harness.get_by_label("Step").click();
        harness.run();
        assert!(disabled(&harness, "az +"), "{why}");
    }
}

#[test]
fn moves_are_greyed_while_orient_runs() {
    use ground_core::pointing::OrientPhase;
    let mut snapshot = connected(None);
    snapshot.pointing.orientation =
        OrientationView::Orienting(OrientPhase::Spinning { turned_deg: 90.0 });
    let mut harness = motion_harness(snapshot);
    harness.run();
    assert!(disabled(&harness, "Go"));
    assert!(disabled(&harness, "Start sweep"));
    assert!(disabled(&harness, "az +"));
    harness.get_by_label("Go").hover();
    harness.run();
    assert!(
        harness
            .query_by_label("Orient is running — Stop it first")
            .is_some()
    );
    harness.get_by_label("Step").click();
    harness.run();
    assert!(disabled(&harness, "az +"));
    harness.key_press(egui::Key::ArrowUp);
    harness.run();
    let intents = &harness.state().intents;
    assert!(
        !intents.iter().any(|intent| matches!(
            intent,
            Intent::Step(_) | Intent::GoTo { .. } | Intent::TrackSweep { .. }
        )),
        "{intents:?}"
    );
}

#[test]
fn go_to_azimuth_is_wrapped() {
    for (entered, sent) in [(370.0, 10.0), (-30.0, 330.0), (360.0, 0.0)] {
        let mut harness = motion_harness(connected(None));
        harness.state_mut().state.goto_az = entered;
        harness.run();
        harness.get_by_label("Go").click();
        harness.run();
        let az: Vec<f64> = harness
            .state()
            .intents
            .iter()
            .filter_map(|intent| match intent {
                Intent::GoTo { az_deg, .. } => Some(*az_deg),
                _ => None,
            })
            .collect();
        assert_eq!(az, [sent], "entered {entered}");
    }
}

/// The whole window over a handle with no controller behind it.
struct Window {
    harness: Harness<'static, GroundApp>,
    intents: mpsc::UnboundedReceiver<Intent>,
    _snapshots: watch::Sender<Arc<Snapshot>>,
}

impl Window {
    fn new(exit_stop_wait: Duration) -> Window {
        let (handle, intents, snapshots) = ControllerHandle::detached();
        let harness = Harness::builder()
            .with_size([1200.0, 900.0])
            .build_eframe(move |cc| GroundApp::new(cc, handle, exit_stop_wait));
        Window {
            harness,
            intents,
            _snapshots: snapshots,
        }
    }

    /// The intents sent since the last call.
    fn sent(&mut self) -> Vec<Intent> {
        std::iter::from_fn(|| self.intents.try_recv().ok()).collect()
    }

    fn set_focused(&mut self, focused: bool) {
        self.harness
            .input_mut()
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .focused = Some(focused);
    }
}

fn count(intents: &[Intent], f: impl Fn(&Intent) -> bool) -> usize {
    intents.iter().filter(|intent| f(intent)).count()
}

#[test]
fn window_sends_focus_lost_once_on_losing_focus() {
    let mut window = Window::new(Duration::from_secs(1));
    window.harness.step();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::FocusLost)),
        0,
        "{sent:?}"
    );
    window.set_focused(false);
    window.harness.step();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::FocusLost)),
        1,
        "{sent:?}"
    );
    // Focus back, then lost again: told again.
    window.set_focused(true);
    window.harness.step();
    window.set_focused(false);
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::FocusLost)),
        1,
        "{sent:?}"
    );
}

#[test]
fn window_sends_page_changed_on_a_tab_click() {
    let mut window = Window::new(Duration::from_secs(1));
    window.harness.step();
    window.harness.get_by_label("Motion").click();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::PageChanged)),
        1,
        "{sent:?}"
    );
    // The tab already shown changes nothing.
    window.harness.get_by_label("Motion").click();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::PageChanged)),
        0,
        "{sent:?}"
    );
}

#[test]
fn window_sends_a_heartbeat_every_frame_while_a_jog_is_held() {
    let mut window = Window::new(Duration::from_secs(1));
    window.harness.step();
    window.harness.get_by_label("Motion").click();
    window.harness.step();
    window.sent();
    window.harness.key_down(egui::Key::ArrowUp);
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::JogPressed(Dir::ElPlus))),
        1,
        "{sent:?}"
    );
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::Heartbeat)),
        1,
        "{sent:?}"
    );
    for _ in 0..3 {
        window.harness.step();
        let sent = window.sent();
        assert_eq!(
            count(&sent, |i| matches!(i, Intent::Heartbeat)),
            1,
            "{sent:?}"
        );
    }
    window.harness.key_up(egui::Key::ArrowUp);
    window.harness.step();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::JogReleased(Dir::ElPlus))),
        1,
        "{sent:?}"
    );
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::Heartbeat)),
        0,
        "{sent:?}"
    );
}

#[test]
fn window_waits_on_exit_a_margin_past_the_controllers_stop_wait() {
    let wait = Duration::from_millis(400);
    let mut window = Window::new(wait);
    window.harness.step();
    window
        .harness
        .input_mut()
        .viewports
        .entry(egui::ViewportId::ROOT)
        .or_default()
        .events
        .push(egui::ViewportEvent::Close);
    let before = std::time::Instant::now();
    window.harness.step();
    let sent = window.sent();
    assert_eq!(
        count(&sent, |i| matches!(i, Intent::Exit(_))),
        1,
        "{sent:?}"
    );
    let exiting = window.harness.state().exiting.as_ref().expect("exiting");
    let left = exiting.deadline - before;
    // Set during the frame, so at most a frame's time later than `before`.
    assert!(left >= wait + EXIT_MARGIN, "{left:?}");
    assert!(
        left <= wait + EXIT_MARGIN + Duration::from_millis(500),
        "{left:?}"
    );
    assert!(!window.harness.state().may_close);
}

#[test]
fn jogging_with_arrow_keys_does_not_move_widget_focus() {
    let mut harness = motion_harness(Snapshot::default());
    harness.run();
    harness.get_by_label("Go").focus();
    harness.run();
    harness.key_press(egui::Key::ArrowUp);
    harness.run();
    // No widget keeps (or gains) keyboard focus, so a later Space presses nothing.
    let focused = harness.ctx.memory(|m| m.focused());
    assert_eq!(focused, None);
}

#[test]
fn stop_drops_moves_of_the_same_frame() {
    let intents = stop_wins(vec![
        Intent::JogReleased(Dir::AzPlus),
        Intent::SetRate(5.0),
        Intent::Stop,
        Intent::GoTo {
            az_deg: 1.0,
            el_deg: 2.0,
        },
        Intent::Step(Dir::ElPlus),
        Intent::JogPressed(Dir::ElMinus),
        Intent::TrackSweep {
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            duration: None,
        },
        Intent::Nudge {
            daz_deg: 0.5,
            del_deg: 0.0,
        },
        Intent::SetStep(2.0),
        Intent::JogMode(JogMode::Step),
        Intent::FocusLost,
        Intent::PageChanged,
    ]);
    // What changes the UI's state still goes, so the controller agrees with it.
    assert!(
        matches!(
            intents.as_slice(),
            [
                Intent::JogReleased(Dir::AzPlus),
                Intent::SetRate(5.0),
                Intent::Stop,
                Intent::SetStep(2.0),
                Intent::JogMode(JogMode::Step),
                Intent::FocusLost,
                Intent::PageChanged,
            ]
        ),
        "{intents:?}"
    );
    // Without a stop, nothing is dropped.
    assert_eq!(stop_wins(vec![Intent::Step(Dir::ElPlus)]).len(), 1);
}

fn pointer_button(harness: &Harness<'_, Collected<MotionState>>, label: &str, pressed: bool) {
    let pos = harness.get_by_label(label).rect().center();
    harness.event(egui::Event::PointerMoved(pos));
    harness.event(egui::Event::PointerButton {
        pos,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    });
}

fn presses(intents: &[Intent]) -> usize {
    intents
        .iter()
        .filter(|intent| matches!(intent, Intent::JogPressed(Dir::AzPlus)))
        .count()
}

#[test]
fn mouse_held_jog_is_not_pressed_again_after_focus_loss() {
    let mut harness = motion_harness(connected(None));
    harness.run();
    pointer_button(&harness, "az +", true);
    harness.run();
    assert_eq!(presses(&harness.state().intents), 1);
    // What the window does on FocusLost or a page change; the button stays down.
    harness.state_mut().state.forget_held();
    harness.run();
    harness.run();
    assert_eq!(
        presses(&harness.state().intents),
        1,
        "{:?}",
        harness.state().intents
    );
    // Once the pointer is up, a new press jogs again.
    pointer_button(&harness, "az +", false);
    harness.run();
    pointer_button(&harness, "az +", true);
    harness.run();
    assert_eq!(presses(&harness.state().intents), 2);
}

#[test]
fn mouse_held_jog_is_ignored_while_the_window_is_unfocused() {
    let mut harness = motion_harness(connected(None));
    harness.run();
    harness
        .input_mut()
        .viewports
        .entry(egui::ViewportId::ROOT)
        .or_default()
        .focused = Some(false);
    pointer_button(&harness, "az +", true);
    harness.run();
    assert_eq!(
        presses(&harness.state().intents),
        0,
        "{:?}",
        harness.state().intents
    );
}

fn full_telemetry() -> Telemetry {
    let axis = |angle: f32| AxisState {
        angle_deg: angle,
        setpoint_deg: Some(angle + 1.0),
        output_pulse_us: Some(1600),
        feedback_ok: true,
        ..AxisState::default()
    };
    let mut telemetry = Telemetry {
        az: Some(axis(10.0)),
        el: Some(axis(20.0)),
        focus: Some(axis(30.0)),
        horizon_limited: true,
        fault: Some(FaultReason {
            kind: fault_reason::Kind::FeedbackLost as i32,
            axis: starfinder_proto::Axis::Az as i32,
        }),
        trajectory: Some(TrajectoryState {
            trajectory_id: 7,
            points_buffered: 12,
            index: 3,
            time_to_end_us: 4_000_000,
        }),
        gps: Some(GpsFix {
            lat_deg: 51.5,
            lon_deg: -0.25,
            alt_m: 35.0,
            utc_unix_ms: 1_700_000_000_000,
            age_us: 2_000_000,
        }),
        imu: Some(ImuState {
            mag_ut: Some(Vec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            }),
            accel_g: Some(Vec3 {
                x: 0.5,
                y: 0.25,
                z: 0.75,
            }),
            tube_elevation_deg: 44.5,
            plausible: true,
        }),
        system: Some(SystemState {
            firmware_version: "fw-1.2.3".into(),
            free_heap_bytes: 123 * 1024,
            link: Some(LinkStats {
                reconnects: 21,
                bytes_in: 22,
                bytes_out: 23,
                udp_drops: 24,
            }),
            config_unsaved: true,
            log_lines_dropped: 25,
            ota_confirmed: true,
            tick_overruns: 26,
            ..SystemState::default()
        }),
        telescope_time_us: 3_723_000_000,
        ..Telemetry::default()
    };
    telemetry.set_mode(Mode::Fault);
    telemetry
}

fn connected(telemetry: Option<Telemetry>) -> Snapshot {
    Snapshot {
        connection: ConnectionView::Connected {
            telescope: "127.0.0.1:8000".parse().unwrap(),
        },
        time_sync: Some(ground_core::time_sync::TimeSyncEstimate {
            telescope_us: 0,
            utc: UNIX_EPOCH,
            rtt: Duration::from_millis(2),
        }),
        telemetry,
        counters: Counters {
            telemetry_count: 11,
            decode_errors: 2,
            receive_errors: 3,
            out_of_order: 4,
            clock_resets: 5,
            telemetry_lagged: 6,
        },
        ..Snapshot::default()
    }
}

fn telemetry_harness(snapshot: Snapshot) -> Harness<'static> {
    Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui(move |ui| telemetry::show(ui, &snapshot))
}

#[test]
fn telemetry_page_lists_every_field() {
    let mut harness = telemetry_harness(connected(Some(full_telemetry())));
    harness.run();
    for label in [
        "mode",
        "fault",
        "horizon limited",
        "uptime",
        "az angle",
        "az epoch",
        "el epoch",
        "focus epoch",
        "az setpoint",
        "az pulse",
        "az feedback",
        "az limits",
        "el angle",
        "el setpoint",
        "el pulse",
        "el feedback",
        "el limits",
        "focus angle",
        "focus setpoint",
        "focus pulse",
        "focus feedback",
        "focus limits",
        "trajectory id",
        "trajectory buffered",
        "trajectory index",
        "trajectory time to end",
        "GPS status",
        "GPS UTC",
        "GPS latitude",
        "GPS longitude",
        "GPS altitude",
        "GPS fix age",
        "IMU elevation",
        "IMU plausible",
        "IMU mag µT",
        "IMU accel g",
        "config source",
        "config unsaved",
        "log lines dropped",
        "OTA confirmed",
        "tick overruns",
        "link reconnects",
        "link bytes in",
        "link bytes out",
        "link UDP drops",
        "sync uncertainty",
        "sync rtt",
        "firmware",
        "free heap",
        "telemetry count",
        "decode errors",
        "receive errors",
        "out of order",
        "clock resets",
        "telemetry lagged",
    ] {
        harness.get_by_label(label);
    }
    harness.get_by_label("FAULT");
    harness.get_by_label("fw-1.2.3");
    harness.get_by_label("123 kB");
    harness.get_by_label("11");
    harness.get_by_label("1:02:03");
    harness.get_by_label("2023-11-14 22:13:20");
    harness.get_by_label("1.00, 2.00, 3.00");
    harness.get_by_label("0.50, 0.25, 0.75");
    for n in ["21", "22", "23", "24", "25", "26"] {
        harness.get_by_label(n);
    }
    harness.get_by_label("±1.0 ms");
    harness.get_by_label("2.0 ms");
}

#[test]
fn gps_absent_is_shown() {
    let mut telemetry = full_telemetry();
    telemetry.gps = None;
    let mut harness = telemetry_harness(connected(Some(telemetry)));
    harness.run();
    harness.get_by_label("no fix");
}

#[test]
fn telemetry_page_renders_without_telemetry() {
    let mut harness = telemetry_harness(Snapshot::default());
    harness.run();
    harness.get_by_label("mode");
}

fn entry(kind: LogKind, text: &str, secs: u64) -> LogEntry {
    LogEntry {
        at: UNIX_EPOCH + Duration::from_secs(secs),
        kind,
        text: text.into(),
    }
}

fn log_snapshot() -> Snapshot {
    Snapshot {
        log: vec![
            entry(LogKind::Info, "info-one", 1),
            entry(LogKind::Rejected, "rejected-one", 2),
            entry(LogKind::Command, "command-one", 3),
            entry(LogKind::Rejected, "rejected-two", 4),
            entry(telescope(TelescopeLevel::Warn), "W (9) event: limit hit", 5),
        ]
        .into(),
        ..Snapshot::default()
    }
}

fn telescope(level: TelescopeLevel) -> LogKind {
    LogKind::Telescope { level }
}

fn log_harness(filter: Option<LogKind>) -> Harness<'static, Collected<LogState>> {
    let snapshot = log_snapshot();
    Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<LogState>| {
                let intents = log::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(LogState { filter }),
        )
}

#[test]
fn log_filter_hides_other_kinds() {
    let mut harness = log_harness(Some(LogKind::Rejected));
    harness.run();
    harness.get_by_label("rejected-one");
    harness.get_by_label("rejected-two");
    assert!(harness.query_by_label("info-one").is_none());
    assert!(harness.query_by_label("command-one").is_none());
}

#[test]
fn log_without_filter_shows_everything() {
    let mut harness = log_harness(None);
    harness.run();
    for text in ["info-one", "rejected-one", "command-one", "rejected-two"] {
        harness.get_by_label(text);
    }
}

#[test]
fn log_filter_button_selects_kind() {
    let mut harness = log_harness(None);
    harness.run();
    harness.get_by_label("Command").click();
    harness.run();
    assert_eq!(harness.state().state.filter, Some(LogKind::Command));
    assert!(harness.query_by_label("info-one").is_none());
    harness.get_by_label("command-one");
}

#[test]
fn log_page_has_save_button_and_telescope_filter() {
    let mut harness = log_harness(None);
    harness.run();
    harness.get_by_label("Telescope").click();
    harness.run();
    assert!(matches!(
        harness.state().state.filter,
        Some(LogKind::Telescope { .. })
    ));
    harness.get_by_label("W (9) event: limit hit");
    assert!(harness.query_by_label("info-one").is_none());
    harness.get_by_label("Save").click();
    harness.run();
    assert!(
        harness
            .state()
            .intents
            .iter()
            .any(|i| matches!(i, Intent::SaveLog))
    );
}

#[test]
fn telescope_errors_are_styled_as_warnings() {
    let warning = log_color(LogKind::Warning);
    assert_eq!(log_color(telescope(TelescopeLevel::Error)), warning);
    assert_eq!(log_color(telescope(TelescopeLevel::Warn)), warning);
    assert_ne!(log_color(telescope(TelescopeLevel::Info)), warning);
    assert_ne!(log_color(telescope(TelescopeLevel::Debug)), warning);
}

fn log_page(snapshot: Snapshot) -> Harness<'static, Collected<LogState>> {
    let mut harness = Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<LogState>| {
                let intents = log::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(LogState::default()),
        );
    harness.run();
    harness
}

#[test]
fn a_full_history_lays_out_only_the_rows_in_view() {
    let entries: Vec<LogEntry> = (0..10_000)
        .map(|n| entry(LogKind::Info, &format!("history-entry-{n}"), n))
        .collect();
    let snapshot = Snapshot {
        log: entries.into(),
        ..Snapshot::default()
    };
    let harness = log_page(snapshot);
    let laid_out = harness
        .query_all_by_label_contains("history-entry-")
        .count();
    assert!(laid_out > 0 && laid_out < 100, "{laid_out} rows laid out");
    // Newest first.
    harness.get_by_label("history-entry-9999");
}

#[test]
fn log_rows_are_drawn_at_the_height_show_rows_assumes() {
    let entries: Vec<LogEntry> = (0..10_000)
        .map(|n| entry(LogKind::Info, &format!("history-entry-{n}"), n))
        .collect();
    let harness = log_page(Snapshot {
        log: entries.into(),
        ..Snapshot::default()
    });
    // What `show_rows` steps by: the row height and the item spacing.
    let mut expected = 0.0;
    Harness::new_ui(|ui| expected = log::row_height(ui) + ui.spacing().item_spacing.y).run();
    for n in (9_990..9_999).rev() {
        let upper = harness.get_by_label(&format!("history-entry-{n}")).rect();
        let lower = harness
            .get_by_label(&format!("history-entry-{}", n - 1))
            .rect();
        let stride = lower.top() - upper.top();
        assert!(
            (stride - expected).abs() < 0.01,
            "rows {n} and {}: stride {stride}, show_rows assumes {expected}",
            n - 1
        );
    }
}

#[test]
fn log_page_shows_discarded_count_when_nonzero() {
    let mut snapshot = log_snapshot();
    assert!(
        log_page(snapshot.clone())
            .query_by_label_contains("discarded")
            .is_none()
    );
    snapshot.log.discarded = 5;
    log_page(snapshot).get_by_label_contains("5 older entries discarded");
}

#[test]
fn log_lines_dropped_is_shown_when_nonzero() {
    let mut telemetry = full_telemetry();
    telemetry.system.as_mut().unwrap().log_lines_dropped = 0;
    let quiet = Snapshot {
        telemetry: Some(telemetry),
        ..log_snapshot()
    };
    assert!(log_page(quiet).query_by_label_contains("dropped").is_none());
    // `full_telemetry` has 25 dropped.
    let busy = Snapshot {
        telemetry: Some(full_telemetry()),
        ..log_snapshot()
    };
    log_page(busy).get_by_label_contains("25 telescope log lines dropped");
}

/// Connected, with a fix, and the given orientation and targets.
fn pointing_snapshot(orientation: OrientationView, targets: Vec<TargetRow>) -> Snapshot {
    Snapshot {
        connection: ConnectionView::Connected {
            telescope: "127.0.0.1:4500".parse().unwrap(),
        },
        telemetry: Some(Telemetry {
            mode: Mode::Hold as i32,
            gps: Some(GpsFix {
                lat_deg: 40.0,
                lon_deg: -100.0,
                ..GpsFix::default()
            }),
            ..Telemetry::default()
        }),
        pointing: PointingView {
            orientation,
            targets,
            ..PointingView::default()
        },
        ..Snapshot::default()
    }
}

fn tracking_status() -> ground_core::tracker::TrackerStatus {
    ground_core::tracker::TrackerStatus {
        phase: ground_core::tracker::TrackPhase::Tracking,
        trajectory_id: 1,
        uploads: 1,
        points_uploaded: 60,
        last_point_us: None,
        buffered_horizon: None,
        retries: 0,
        last_error: None,
    }
}

fn oriented_view() -> OrientationView {
    OrientationView::Oriented {
        heading_deg: 20.4,
        pitch_deg: 1.5,
        roll_deg: -1.0,
        bias_residual_ut: 0.3,
        at: UNIX_EPOCH + Duration::from_secs(75_840),
    }
}

fn target(body: Body, el_deg: f64, reachable: bool) -> TargetRow {
    TargetRow {
        target: body.into(),
        az_deg: 141.0,
        el_deg,
        reachable,
        magnitude: None,
    }
}

fn pointing_harness(snapshot: Snapshot) -> Harness<'static, Collected<String>> {
    star_harness(snapshot, "")
}

fn star_harness(snapshot: Snapshot, filter: &str) -> Harness<'static, Collected<String>> {
    Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<String>| {
                let intents = pointing::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(filter.to_string()),
        )
}

/// A star's row as the controller lists it.
fn star(name: &str, el_deg: f64, magnitude: f64) -> TargetRow {
    TargetRow {
        target: Target::stars().find(|t| t.name() == name).unwrap(),
        az_deg: 200.0,
        el_deg,
        reachable: true,
        magnitude: Some(magnitude),
    }
}

fn with_stars(stars: Vec<TargetRow>) -> Snapshot {
    let mut snapshot = pointing_snapshot(oriented_view(), vec![target(Body::Moon, 38.2, true)]);
    snapshot.pointing.stars = stars;
    snapshot
}

fn two_stars() -> Vec<TargetRow> {
    vec![star("Arcturus", 40.0, -0.05), star("Vega", 62.5, 0.03)]
}

#[test]
fn stars_section_shows_count_and_rows() {
    let mut harness = pointing_harness(with_stars(two_stars()));
    harness.run();
    harness.get_by_label("Stars (2 up)");
    harness.get_by_label("Vega");
    harness.get_by_label("Arcturus");
    assert_eq!(harness.query_all_by_label_contains("mag").count(), 2);
}

#[test]
fn star_filter_is_case_insensitive_and_trimmed() {
    let mut harness = star_harness(with_stars(two_stars()), "  VEG ");
    harness.run();
    harness.get_by_label("Vega");
    assert!(harness.query_by_label("Arcturus").is_none());
}

#[test]
fn star_filter_with_no_match_says_so() {
    let mut harness = star_harness(with_stars(two_stars()), "zzz");
    harness.run();
    harness.get_by_label_contains("no star matches");
    assert!(harness.query_by_label("Vega").is_none());
}

#[test]
fn no_stars_up_says_so() {
    let mut harness = pointing_harness(with_stars(Vec::new()));
    harness.run();
    harness.get_by_label("Stars (0 up)");
    harness.get_by_label_contains("no named stars in reach");
}

#[test]
fn no_gps_fix_hides_the_stars_section() {
    let mut snapshot = with_stars(Vec::new());
    snapshot.pointing.targets.clear();
    let mut harness = pointing_harness(snapshot);
    harness.run();
    harness.get_by_label_contains("no GPS fix");
    assert!(
        harness
            .query_all_by_label_contains("Stars (")
            .next()
            .is_none()
    );
}

#[test]
fn gear_play_text_round_trips() {
    let play = AxisOffset {
        az_deg: 0.25,
        el_deg: 0.1,
    };
    let text = super::pointing::gear_play_text(play);
    assert_eq!(super::pointing::parse_gear_play(&text), play);
}

#[test]
fn bad_gear_play_text_is_zero() {
    let parse = super::pointing::parse_gear_play;
    for bad in ["", "x 1", "0.2", "NaN 0"] {
        assert_eq!(parse(bad), AxisOffset::default(), "{bad:?}");
    }
    let clamped = AxisOffset {
        az_deg: 0.0,
        el_deg: 0.6,
    };
    assert_eq!(parse("-1 9"), clamped);
}

#[test]
fn gear_play_shows_the_controllers_value() {
    let mut snapshot = with_stars(two_stars());
    snapshot.pointing.gear_play = AxisOffset {
        az_deg: 0.25,
        el_deg: 0.1,
    };
    let mut harness = pointing_harness(snapshot);
    harness.run();
    harness.get_by_label("Gear play");
    harness.get_by_value("0.25°");
    harness.get_by_value("0.10°");
    assert!(harness.state().intents.is_empty());
}

#[test]
fn sync_is_greyed_while_landing() {
    let mut snapshot = with_stars(two_stars());
    snapshot.pointing.tracking = Some(Body::Moon.into());
    snapshot.track = Some(tracking_status());
    assert_eq!(super::pointing::sync_blocked(&snapshot), None);
    snapshot.pointing.landing = true;
    assert_eq!(
        super::pointing::sync_blocked(&snapshot).as_deref(),
        Some("still settling on the target")
    );
}

/// The Pointing page of a telescope that follows the Moon.
fn following() -> Snapshot {
    let mut snapshot = with_stars(two_stars());
    snapshot.pointing.tracking = Some(Body::Moon.into());
    snapshot.track = Some(tracking_status());
    snapshot
}

#[test]
fn centre_button_starts_and_cancels() {
    let mut harness = pointing_harness(following());
    harness.get_by_label("Centre and sync").click();
    harness.run();
    assert!(matches!(harness.state().intents[..], [Intent::Centre]));

    let mut snapshot = following();
    snapshot.pointing.centre = CentreView::Running(CentreProgress::Searching {
        looked: 2,
        places: 33,
    });
    let mut harness = pointing_harness(snapshot);
    harness.get_by_label("looking for it: place 3 of 33");
    assert!(harness.query_by_label("Centre and sync").is_none());
    assert!(disabled(&harness, "Sync on Moon"));
    harness.get_by_label("Cancel centring").click();
    harness.run();
    assert!(matches!(
        harness.state().intents[..],
        [Intent::CentreCancel]
    ));
}

#[test]
fn centring_shows_how_it_ended_and_why_it_cannot_start() {
    for (view, text) in [
        (
            CentreView::Done {
                picture_width_deg: 2.42,
            },
            "centred; the picture is 2.4° wide",
        ),
        (CentreView::Stopped, "centring stopped"),
        (
            CentreView::Failed("the target left the picture".into()),
            "centring: the target left the picture",
        ),
    ] {
        let mut snapshot = following();
        snapshot.pointing.centre = view;
        let harness = pointing_harness(snapshot);
        harness.get_by_label(text);
        assert!(!disabled(&harness, "Centre and sync"));
    }
    let mut snapshot = following();
    snapshot.pointing.landing = true;
    assert!(disabled(&pointing_harness(snapshot), "Centre and sync"));
    let harness = pointing_harness(with_stars(two_stars()));
    assert!(disabled(&harness, "Centre and sync"));
}

#[test]
fn a_stop_frame_drops_a_centring_start() {
    let kept = stop_wins(vec![Intent::Stop, Intent::Centre]);
    assert!(matches!(kept[..], [Intent::Stop]));
}

#[test]
fn star_go_sends_goto_star() {
    let mut harness = pointing_harness(with_stars(two_stars()));
    harness.run();
    // Go buttons top to bottom: the Moon, Arcturus, Vega.
    harness.query_all_by_label("Go").nth(2).unwrap().click();
    harness.run();
    let vega = Target::stars().find(|t| t.name() == "Vega").unwrap();
    let intents = &harness.state().intents;
    assert!(
        matches!(intents.as_slice(), [Intent::GoToTarget(t)] if *t == vega),
        "{intents:?}"
    );
}

#[test]
fn tracked_star_hidden_by_filter_keeps_sync_label() {
    let mut snapshot = with_stars(two_stars());
    snapshot.pointing.tracking = Some(Target::stars().find(|t| t.name() == "Vega").unwrap());
    let mut harness = star_harness(snapshot, "arc");
    harness.run();
    harness.get_by_label("Sync on Vega");
    assert!(harness.query_by_label("Vega").is_none());
}

/// Whether each Go button, top to bottom, is enabled.
fn go_enabled(harness: &Harness<'_, Collected<String>>) -> Vec<bool> {
    harness
        .query_all_by_label("Go")
        .map(|node| !node.accesskit_node().is_disabled())
        .collect()
}

#[test]
fn pointing_page_lists_targets_and_greys_unreachable() {
    let targets = vec![
        target(Body::Moon, 38.2, true),
        target(Body::Mars, -12.0, false),
    ];
    let mut harness = pointing_harness(pointing_snapshot(oriented_view(), targets));
    harness.run();
    harness.get_by_label("Moon");
    harness.get_by_label("Mars");
    harness.get_by_label("out of reach");
    assert_eq!(go_enabled(&harness), [true, false]);
    harness.query_all_by_label("Go").next().unwrap().click();
    harness.run();
    let intents = &harness.state().intents;
    assert!(
        matches!(
            intents.as_slice(),
            [Intent::GoToTarget(Target::Body(Body::Moon))]
        ),
        "{intents:?}"
    );
}

#[test]
fn go_is_disabled_until_oriented() {
    let targets = vec![
        target(Body::Moon, 38.2, true),
        target(Body::Jupiter, 52.9, true),
    ];
    let snapshot = pointing_snapshot(OrientationView::NotOriented { reason: None }, targets);
    let mut harness = pointing_harness(snapshot);
    harness.run();
    assert_eq!(go_enabled(&harness), [false, false]);
    assert!(
        !harness
            .get_by_label("Orient")
            .accesskit_node()
            .is_disabled()
    );
    let sync = harness.get_by_role_and_label(egui::accesskit::Role::Button, "Sync");
    assert!(sync.accesskit_node().is_disabled());
}

#[test]
fn header_shows_utc_warning() {
    let warning = "GPS time is 5.0 s ahead of this computer's clock";
    let mut snapshot = Snapshot::default();
    snapshot.pointing.utc_warning = Some(warning.into());
    let mut harness = header_harness(snapshot);
    harness.run();
    harness.get_by_label(warning);
}

#[test]
fn sync_is_disabled_while_a_stop_is_unconfirmed() {
    let mut snapshot = pointing_snapshot(oriented_view(), vec![target(Body::Moon, 38.2, true)]);
    snapshot.pointing.tracking = Some(Body::Moon.into());
    snapshot.track = Some(tracking_status());
    let sync = |snapshot: Snapshot| {
        let mut harness = pointing_harness(snapshot);
        harness.run();
        harness
            .get_by_label("Sync on Moon")
            .accesskit_node()
            .is_disabled()
    };
    assert!(!sync(snapshot.clone()));
    snapshot.stop_unconfirmed = Some("rejected: Busy".into());
    assert!(sync(snapshot));
}

#[test]
fn go_is_disabled_without_a_fix() {
    let mut snapshot = pointing_snapshot(oriented_view(), vec![target(Body::Moon, 38.2, true)]);
    snapshot.telemetry.as_mut().unwrap().gps = None;
    let mut harness = pointing_harness(snapshot);
    harness.run();
    assert_eq!(go_enabled(&harness), [false]);
}

#[test]
fn header_shows_reconnecting_with_seconds() {
    let snapshot = Snapshot {
        connection: ConnectionView::Reconnecting {
            since: std::time::SystemTime::now() - Duration::from_secs(7),
            attempts: 4,
        },
        ..Snapshot::default()
    };
    let started = std::time::Instant::now();
    let mut harness = header_harness(snapshot);
    harness.run();
    // Seconds since the link was lost, counted by the clock. The first frame can take
    // seconds on a loaded machine, so any count from 7 s to 7 s plus that time is right.
    let longest = 7 + started.elapsed().as_secs() + 1;
    let shown = (7..=longest).any(|secs| {
        harness
            .query_by_label(&format!("Reconnecting… ({secs} s)"))
            .is_some()
    });
    assert!(shown, "no count from 7 s to {longest} s");
    // Stop stays usable, and the link can be given up.
    harness.get_by_label("Disconnect").click();
    harness.run();
    assert!(
        harness
            .state()
            .intents
            .iter()
            .any(|intent| matches!(intent, Intent::Disconnect))
    );
}

#[test]
fn reconnecting_greys_orient_and_says_why() {
    let snapshot = Snapshot {
        connection: ConnectionView::Reconnecting {
            since: std::time::SystemTime::now(),
            attempts: 1,
        },
        ..Snapshot::default()
    };
    let mut harness = pointing_harness(snapshot);
    harness.run();
    assert!(
        harness
            .get_by_label("Orient")
            .accesskit_node()
            .is_disabled()
    );
    harness.get_by_label("Orient").hover();
    harness.run();
    assert!(
        harness
            .query_by_label("reconnecting — try again when the link is back")
            .is_some()
    );
}

fn config_snapshot(staged: &[(&'static str, Value)]) -> Snapshot {
    let edits = fields()
        .iter()
        .map(|f| {
            let value = match f.kind {
                Kind::F64 => Value::F64(1.0),
                Kind::F32 => Value::F32(1.0),
                Kind::U32 => Value::U32(1),
                Kind::U64 => Value::U64(1),
                Kind::Bool => Value::Bool(false),
                Kind::Enum(_) => Value::Enum(3),
            };
            (f.path, value)
        })
        .collect();
    let mut snapshot = connected(None);
    snapshot.config.telescope = Some(partial_config(&edits));
    snapshot.config.staged = staged.iter().copied().collect();
    snapshot
}

fn config_harness(snapshot: Snapshot) -> Harness<'static, Collected<ConfigState>> {
    let mut harness = Harness::builder()
        .with_size([1200.0, 800.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<ConfigState>| {
                let intents = config::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(ConfigState::default()),
        );
    harness.run();
    harness
}

fn open_az_pid(harness: &mut Harness<'static, Collected<ConfigState>>) {
    harness.get_by_label("Az").click();
    harness.run();
    harness.get_by_label("PID").click();
    harness.run();
}

fn enabled(harness: &Harness<'static, Collected<ConfigState>>, label: &str) -> bool {
    !harness.get_by_label(label).accesskit_node().is_disabled()
}

#[test]
fn config_page_shows_not_connected_without_a_config() {
    let harness = config_harness(Snapshot::default());
    harness.get_by_label("not connected");
    assert!(harness.query_by_label("Az").is_none());

    let mut loading = Snapshot::default();
    loading.config.busy = Some(crate::controller::ConfigOp::Load);
    config_harness(loading).get_by_label("loading…");
}

#[test]
fn a_config_that_failed_to_load_can_be_loaded_again() {
    let mut snapshot = connected(None);
    snapshot.config.notice = Some("loading the config failed: no".into());
    let mut harness = config_harness(snapshot);
    assert!(harness.query_by_label("not connected").is_none());
    harness.get_by_label("the config is not loaded");
    harness.get_by_label("loading the config failed: no");
    harness.get_by_label("Reload").click();
    harness.run();
    assert!(matches!(
        harness.state().intents[..],
        [Intent::ConfigReload]
    ));
}

#[test]
fn every_group_is_listed() {
    let harness = config_harness(config_snapshot(&[]));
    for name in [
        "Az",
        "El",
        "Focus",
        "Supervisor",
        "IMU",
        "Network",
        "GPS",
        "Log forwarder",
    ] {
        harness.get_by_label(name);
    }
}

/// Replace the text of the editor labelled `label`.
fn type_into(harness: &mut Harness<'static, Collected<ConfigState>>, label: &str, text: &str) {
    let role = egui::accesskit::Role::TextInput;
    harness.get_by_role_and_label(role, label).click();
    harness.run();
    harness.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    harness.run();
    harness.get_by_role_and_label(role, label).type_text(text);
    harness.run();
}

#[test]
fn typing_a_value_stages_it() {
    let mut harness = config_harness(config_snapshot(&[]));
    open_az_pid(&mut harness);
    type_into(&mut harness, "kp", "0.9");
    assert!(harness.state().intents.iter().any(|i| matches!(
        i,
        Intent::ConfigStage { path: "az.pid.kp", value: Value::F64(v) } if *v == 0.9
    )));
}

#[test]
fn unparsable_entry_is_shown_and_not_staged() {
    let mut harness = config_harness(config_snapshot(&[]));
    open_az_pid(&mut harness);
    type_into(&mut harness, "kp", "1,5");
    let intents = &harness.state().intents;
    assert!(
        !intents.iter().any(|i| matches!(
            i,
            Intent::ConfigStage { path: "az.pid.kp", value: Value::F64(v) } if *v == 1.5
        )),
        "{intents:?}"
    );
    assert!(
        intents
            .iter()
            .any(|i| matches!(i, Intent::ConfigUnstage("az.pid.kp")))
    );
    assert!(harness.state().state.errors.contains_key("az.pid.kp"));
    harness.get_by_label_contains("expected a finite number");
}

#[test]
fn apply_shows_the_staged_count_and_sends_apply() {
    let mut harness = config_harness(config_snapshot(&[
        ("az.pid.kp", Value::F64(2.0)),
        ("el.pid.kp", Value::F64(3.0)),
    ]));
    harness.get_by_label("Apply 2 changes").click();
    harness.run();
    assert!(
        harness
            .state()
            .intents
            .iter()
            .any(|i| matches!(i, Intent::ConfigApply))
    );
    let one = config_harness(config_snapshot(&[("az.pid.kp", Value::F64(2.0))]));
    one.get_by_label("Apply 1 change");
}

#[test]
fn reboot_fields_carry_the_tag() {
    let mut harness = config_harness(config_snapshot(&[]));
    harness.get_by_label("Az").click();
    harness.run();
    harness.get_by_label("gear_ratio");
    assert!(harness.get_all_by_label("reboot").count() > 0);
}

#[test]
fn reset_needs_a_confirmation() {
    let mut harness = config_harness(config_snapshot(&[]));
    harness.get_by_label("Reset to defaults…").click();
    harness.run();
    let resets = |h: &Harness<'static, Collected<ConfigState>>| {
        h.state()
            .intents
            .iter()
            .filter(|i| matches!(i, Intent::ConfigReset))
            .count()
    };
    assert_eq!(resets(&harness), 0);
    harness.get_by_label("Confirm reset").click();
    harness.run();
    assert_eq!(resets(&harness), 1);
}

#[test]
fn actions_are_disabled_while_disconnected() {
    let mut snapshot = config_snapshot(&[("az.pid.kp", Value::F64(2.0))]);
    snapshot.connection = ConnectionView::Reconnecting {
        since: UNIX_EPOCH,
        attempts: 1,
    };
    let harness = config_harness(snapshot);
    for label in ["Apply 1 change", "Save", "Reload", "Reset to defaults…"] {
        assert!(!enabled(&harness, label), "{label}");
    }
    harness.get_by_label("Az");
}

#[test]
fn enum_field_is_a_combo_box() {
    let mut harness = config_harness(config_snapshot(&[]));
    harness.get_by_label("Log forwarder").click();
    harness.run();
    harness.get_by_label("min_level");
    harness
        .get_by_role_and_label(egui::accesskit::Role::ComboBox, "min_level")
        .click();
    harness.run();
    for name in ["ERROR", "WARN", "DEBUG", "VERBOSE"] {
        harness.get_by_label(name);
    }
    assert!(harness.query_by_label("UNSPECIFIED").is_none());
    harness.get_by_label("ERROR").click();
    harness.run();
    assert!(harness.state().intents.iter().any(|i| matches!(
        i,
        Intent::ConfigStage {
            path: "log_forwarder.min_level",
            value: Value::Enum(1)
        }
    )));
}

#[test]
fn export_asks_before_overwriting() {
    let mut snapshot = config_snapshot(&[]);
    snapshot.config.files = vec![crate::controller::ConfigFile {
        name: "bench".into(),
        modified: UNIX_EPOCH,
    }];
    let mut harness = config_harness(snapshot);
    harness.get_by_label("Export…").click();
    harness.run();
    harness.state_mut().state.export_name = "bench".into();
    harness.run();
    harness.get_by_label("Export").click();
    harness.run();
    let exports = |h: &Harness<'static, Collected<ConfigState>>| {
        h.state()
            .intents
            .iter()
            .filter(|i| matches!(i, Intent::ConfigExport { .. }))
            .count()
    };
    assert_eq!(exports(&harness), 0);
    harness.get_by_label("Overwrite bench.toml?").click();
    harness.run();
    assert!(harness.state().intents.iter().any(|i| matches!(
        i,
        Intent::ConfigExport { name, overwrite: true } if name == "bench"
    )));
}

#[test]
fn import_lists_files_and_sends_the_chosen_one() {
    let mut snapshot = config_snapshot(&[]);
    snapshot.config.files = vec![crate::controller::ConfigFile {
        name: "bench".into(),
        modified: UNIX_EPOCH,
    }];
    let mut harness = config_harness(snapshot);
    harness.get_by_label("Import…").click();
    harness.run();
    harness.get_by_label("bench").click();
    harness.run();
    let intents = &harness.state().intents;
    assert!(intents.iter().any(|i| matches!(i, Intent::ConfigListFiles)));
    assert!(
        intents
            .iter()
            .any(|i| matches!(i, Intent::ConfigImport(n) if n == "bench"))
    );
}

#[test]
fn rejection_in_a_closed_group_is_shown_and_its_row_opened() {
    let mut snapshot = config_snapshot(&[("az.pid.kp", Value::F64(-1.0))]);
    snapshot.config.rejected = Some((Some("az.pid.kp"), "ConfigInvalid: az.pid.kp".into()));
    let mut harness = config_harness(snapshot);
    harness.run();
    harness.get_by_label("rejected: ConfigInvalid: az.pid.kp");
    // Az and its PID group were opened for the row and its mark.
    harness.get_by_role_and_label(egui::accesskit::Role::TextInput, "kp");
    harness.get_by_label("ConfigInvalid: az.pid.kp");
    // Only once: the user can close the group again.
    harness.get_by_label("PID").click();
    harness.run();
    harness.run();
    assert!(
        harness
            .query_by_role_and_label(egui::accesskit::Role::TextInput, "kp")
            .is_none()
    );
    harness.get_by_label("rejected: ConfigInvalid: az.pid.kp");
}

#[test]
fn reload_or_import_drops_an_unparsable_entry() {
    let shown = ground_core::config_fields::format(Value::F64(1.0), Kind::F64);
    for action in ["Reload", "Import"] {
        let mut snapshot = config_snapshot(&[]);
        snapshot.config.files = vec![crate::controller::ConfigFile {
            name: "bench".into(),
            modified: UNIX_EPOCH,
        }];
        let mut harness = config_harness(snapshot);
        open_az_pid(&mut harness);
        type_into(&mut harness, "kp", "1,5");
        assert!(harness.state().state.errors.contains_key("az.pid.kp"));
        if action == "Reload" {
            harness.get_by_label("Reload").click();
        } else {
            harness.get_by_label("Import…").click();
            harness.run();
            harness.get_by_label("bench").click();
        }
        harness.run();
        harness.run();
        assert!(harness.state().state.errors.is_empty(), "{action}");
        assert!(
            harness
                .query_by_label_contains("expected a finite number")
                .is_none(),
            "{action}"
        );
        let kp = harness.get_by_role_and_label(egui::accesskit::Role::TextInput, "kp");
        assert_eq!(kp.value().as_deref(), Some(shown.as_str()), "{action}");
    }
}

fn focus_snapshot(step: StepSize) -> Snapshot {
    Snapshot {
        focus: FocusView {
            step,
            ..FocusView::default()
        },
        ..connected(None)
    }
}

/// For the key tests, which render the header: it draws a glyph the test fonts lack when
/// connected. The keys do not depend on the connection.
fn focus_keys_snapshot(step: StepSize) -> Snapshot {
    Snapshot {
        connection: ConnectionView::Disconnected,
        ..focus_snapshot(step)
    }
}

fn focus_nudges(intents: &[Intent]) -> Vec<(FocusDir, StepSize)> {
    intents
        .iter()
        .filter_map(|intent| match intent {
            Intent::FocusNudge { dir, step } => Some((*dir, *step)),
            _ => None,
        })
        .collect()
}

#[test]
fn bracket_keys_nudge_focus_with_the_selected_step() {
    let mut harness = window_harness(focus_keys_snapshot(StepSize::Fine));
    harness.run();
    harness.key_press(egui::Key::CloseBracket);
    harness.run();
    assert_eq!(
        focus_nudges(&harness.state().intents),
        [(FocusDir::Out, StepSize::Fine)]
    );
    let mut harness = window_harness(focus_keys_snapshot(StepSize::Medium));
    harness.run();
    harness.key_press(egui::Key::OpenBracket);
    harness.run();
    assert_eq!(
        focus_nudges(&harness.state().intents),
        [(FocusDir::In, StepSize::Medium)]
    );
}

#[test]
fn shift_bracket_is_a_coarse_nudge() {
    let mut harness = window_harness(focus_keys_snapshot(StepSize::Fine));
    harness.run();
    let shift = egui::Modifiers::SHIFT;
    // Layouts report the bracket itself or the curly bracket with Shift.
    harness.key_press_modifiers(shift, egui::Key::OpenBracket);
    harness.run();
    harness.key_press_modifiers(shift, egui::Key::CloseCurlyBracket);
    harness.run();
    harness.key_press_modifiers(shift, egui::Key::CloseBracket);
    harness.run();
    assert_eq!(
        focus_nudges(&harness.state().intents),
        [
            (FocusDir::In, StepSize::Coarse),
            (FocusDir::Out, StepSize::Coarse),
            (FocusDir::Out, StepSize::Coarse),
        ]
    );
}

#[test]
fn held_key_sends_one_nudge() {
    let mut harness = window_harness(focus_keys_snapshot(StepSize::Fine));
    harness.run();
    harness.key_down(egui::Key::CloseBracket);
    harness.run();
    // The OS repeats a held key: press events with `repeat` set.
    for _ in 0..5 {
        harness.event(egui::Event::Key {
            key: egui::Key::CloseBracket,
            pressed: true,
            repeat: true,
            modifiers: egui::Modifiers::NONE,
            physical_key: None,
        });
        harness.run();
    }
    harness.key_up(egui::Key::CloseBracket);
    harness.run();
    assert_eq!(
        focus_nudges(&harness.state().intents),
        [(FocusDir::Out, StepSize::Fine)]
    );
}

#[test]
fn bracket_keys_are_ignored_while_typing() {
    let mut harness = window_harness(focus_keys_snapshot(StepSize::Fine));
    harness.run();
    harness
        .get_by_role_and_label(egui::accesskit::Role::TextInput, "telescope")
        .focus();
    harness.run();
    assert!(harness.ctx.text_edit_focused());
    harness.key_press(egui::Key::OpenBracket);
    harness.run();
    harness.key_press_modifiers(egui::Modifiers::SHIFT, egui::Key::CloseBracket);
    harness.run();
    assert!(
        focus_nudges(&harness.state().intents).is_empty(),
        "{:?}",
        harness.state().intents
    );
}

#[test]
fn focus_buttons_send_the_selected_step() {
    let mut harness = motion_harness(focus_snapshot(StepSize::Medium));
    harness.run();
    harness.get_by_label("In (−)").click();
    harness.run();
    harness.get_by_label("Out (+)").click();
    harness.run();
    harness.get_by_label("Coarse 45°").click();
    harness.run();
    let intents = &harness.state().intents;
    assert_eq!(
        focus_nudges(intents),
        [
            (FocusDir::In, StepSize::Medium),
            (FocusDir::Out, StepSize::Medium)
        ]
    );
    assert!(
        intents
            .iter()
            .any(|i| matches!(i, Intent::FocusStep(StepSize::Coarse))),
        "{intents:?}"
    );
}

#[test]
fn focus_status_shows_moving_and_limit() {
    use ground_core::focus::{FocusLimit, FocusStatus};
    let mut snapshot = focus_snapshot(StepSize::Fine);
    snapshot.focus.status = FocusStatus {
        angle_deg: Some(12.04),
        target_deg: Some(22.0),
        moving: true,
        limit: Some(FocusLimit::Low),
        feedback_ok: true,
    };
    snapshot.focus.last_error = Some("Orient is running".into());
    let mut harness = motion_harness(snapshot);
    harness.run();
    harness.get_by_label("12.0° → 22.0° (moving)");
    harness.get_by_label("at the inner limit");
    harness.get_by_label("Orient is running");

    let mut snapshot = focus_snapshot(StepSize::Fine);
    snapshot.focus.status.angle_deg = Some(190.0);
    snapshot.focus.status.limit = Some(FocusLimit::High);
    let mut harness = motion_harness(snapshot);
    harness.run();
    harness.get_by_label("190.0°");
    harness.get_by_label("at the outer limit");
}

#[test]
fn focus_buttons_are_disabled_when_not_connected() {
    let mut harness = motion_harness(Snapshot::default());
    harness.run();
    assert!(disabled(&harness, "In (−)"));
    assert!(disabled(&harness, "Out (+)"));
    harness.get_by_label("not connected");
    let mut harness = motion_harness(focus_snapshot(StepSize::Fine));
    harness.run();
    assert!(!disabled(&harness, "In (−)"));
}

#[test]
fn a_stop_frame_drops_focus_nudges() {
    let nudge = Intent::FocusNudge {
        dir: FocusDir::Out,
        step: StepSize::Fine,
    };
    let kept = stop_wins(vec![
        Intent::Stop,
        nudge,
        Intent::FocusStep(StepSize::Coarse),
    ]);
    assert!(
        kept.iter().all(|i| !matches!(i, Intent::FocusNudge { .. })),
        "{kept:?}"
    );
    // The step choice still goes, like the other settings.
    assert!(kept.iter().any(|i| matches!(i, Intent::FocusStep(_))));
}

fn firmware_harness(snapshot: Snapshot) -> Harness<'static, Collected<FirmwareState>> {
    Harness::builder()
        .with_size([1000.0, 600.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<FirmwareState>| {
                let intents = firmware::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(FirmwareState::default()),
        )
}

fn firmware_snapshot(mode: Mode, with_image: bool, progress: Option<OtaProgress>) -> Snapshot {
    let mut telemetry = full_telemetry();
    telemetry.set_mode(mode);
    let mut snapshot = connected(Some(telemetry));
    if with_image {
        snapshot.firmware.image = Some(ImageSummary {
            version: "v1.4.0-13-gdef5678".into(),
            project: "telescope".into(),
            size: 1_213_456,
            sha256_hex: "3f9a".repeat(16),
        });
    }
    snapshot.firmware.progress = progress;
    snapshot
}

fn update_disabled(harness: &Harness<'_, Collected<FirmwareState>>) -> bool {
    harness
        .get_by_label("Update")
        .accesskit_node()
        .is_disabled()
}

#[test]
fn firmware_update_disabled_outside_hold() {
    let harness = firmware_harness(firmware_snapshot(Mode::Manual, true, None));
    assert!(update_disabled(&harness));
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, false, None));
    assert!(update_disabled(&harness));
    let running = Some(OtaProgress::Sending {
        sent: 10,
        total: 100,
    });
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, true, running));
    assert!(update_disabled(&harness));
    let mut disconnected = firmware_snapshot(Mode::Hold, true, None);
    disconnected.connection = ConnectionView::Disconnected;
    let harness = firmware_harness(disconnected);
    assert!(update_disabled(&harness));
}

#[test]
fn firmware_update_enabled_in_hold_sends_the_intent() {
    let mut harness = firmware_harness(firmware_snapshot(Mode::Hold, true, None));
    assert!(!update_disabled(&harness));
    harness.get_by_label("Update").click();
    harness.run();
    assert!(
        harness
            .state()
            .intents
            .iter()
            .any(|i| matches!(i, Intent::FirmwareUpdate))
    );
}

#[test]
fn firmware_reload_sends_the_typed_path() {
    let mut harness = firmware_harness(firmware_snapshot(Mode::Hold, false, None));
    harness.state_mut().state.path = "/tmp/telescope.bin".into();
    harness.run();
    harness.get_by_label("Reload").click();
    harness.run();
    assert!(harness.state().intents.iter().any(
        |i| matches!(i, Intent::FirmwareLoad(p) if p == std::path::Path::new("/tmp/telescope.bin"))
    ));
}

#[test]
fn firmware_page_shows_failure_text() {
    let failed = OtaProgress::Failed(OtaError::Telescope(OtaFailure::Hash));
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, true, Some(failed)));
    harness.get_by_label_contains("hash mismatch (telescope back in Hold)");
    let rolled = OtaProgress::Failed(OtaError::RolledBack {
        running: "v0.9".into(),
    });
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, true, Some(rolled)));
    harness.get_by_label_contains("rolled back: telescope still runs v0.9");
}

#[test]
fn firmware_page_shows_image_running_version_and_progress() {
    let sending = OtaProgress::Sending {
        sent: 600_000,
        total: 1_200_000,
    };
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, true, Some(sending)));
    harness.get_by_label_contains("fw-1.2.3");
    harness.get_by_label_contains("v1.4.0-13-gdef5678");
    harness.get_by_label_contains("1213456 bytes");
    harness.get_by_label_contains("50 %");
    let done = OtaProgress::Done {
        version: "v1.4.0-13-gdef5678".into(),
    };
    let harness = firmware_harness(firmware_snapshot(Mode::Hold, true, Some(done)));
    harness.get_by_label_contains("Reconnected, running v1.4.0-13-gdef5678");
    let harness = firmware_harness(firmware_snapshot(
        Mode::Hold,
        true,
        Some(OtaProgress::Rebooting),
    ));
    harness.get_by_label_contains("Rebooting");
}

#[test]
fn firmware_page_shows_a_load_error() {
    let mut snapshot = firmware_snapshot(Mode::Hold, false, None);
    snapshot.firmware.load_error = Some("not an ESP32 app image".into());
    let harness = firmware_harness(snapshot);
    harness.get_by_label_contains("not an ESP32 app image");
}

fn camera_harness(
    snapshot: Snapshot,
    settings: CameraSettings,
) -> Harness<'static, Collected<CameraPage>> {
    let page = CameraPage {
        settings,
        ..CameraPage::default()
    };
    Harness::builder()
        .with_size([1000.0, 1200.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<CameraPage>| {
                let intents = camera::show(ui, &snapshot, &mut collected.state);
                collected.intents.extend(intents);
            },
            Collected::new(page),
        )
}

const MANUAL: CameraSettings = CameraSettings {
    auto_exposure: false,
    exposure_us: 2_000,
    gain: 2.0,
};

/// Connected in Hold with the sensor's limits known and a folder chosen.
fn camera_snapshot() -> Snapshot {
    let mut snapshot = connected(Some(full_telemetry()));
    snapshot.telemetry.as_mut().unwrap().set_mode(Mode::Hold);
    snapshot.camera.dir = Some("/photos".into());
    snapshot.camera.limits = Some(CameraLimits {
        exposure_min_us: 81,
        exposure_max_us: 33_270,
        gain_max: 31.0,
    });
    snapshot
}

#[test]
fn camera_page_controls_emit_intents() {
    let mut harness = camera_harness(camera_snapshot(), MANUAL);
    for label in ["Live view", "Auto exposure", "Take photo"] {
        harness.get_by_label(label).click();
        harness.run();
    }
    let intents = &harness.state().intents;
    let auto = CameraSettings {
        auto_exposure: true,
        ..MANUAL
    };
    assert!(
        matches!(
            intents.as_slice(),
            [
                Intent::CameraLiveView(true),
                Intent::CameraSettings(settings),
                Intent::CameraTakePhoto,
            ] if *settings == auto
        ),
        "{intents:?}"
    );

    harness.get_by_label("Save to").focus();
    harness.run();
    harness.get_by_label("Save to").type_text("/tmp/astro");
    harness.run();
    assert!(
        matches!(harness.state().intents.last(), Some(Intent::CameraDir(dir))
            if dir == std::path::Path::new("/tmp/astro")),
        "{:?}",
        harness.state().intents
    );
}

#[test]
fn take_photo_disabled_rules() {
    let photo_disabled = |snapshot| disabled(&camera_harness(snapshot, MANUAL), "Take photo");
    assert!(!photo_disabled(camera_snapshot()));

    let mut snapshot = camera_snapshot();
    snapshot.connection = ConnectionView::Disconnected;
    assert!(photo_disabled(snapshot), "not connected");
    let mut snapshot = camera_snapshot();
    snapshot
        .telemetry
        .as_mut()
        .unwrap()
        .set_mode(Mode::Updating);
    assert!(photo_disabled(snapshot), "updating");
    let mut snapshot = camera_snapshot();
    snapshot.camera.photo = PhotoStatus::Taking;
    assert!(photo_disabled(snapshot), "one in progress");
    let mut snapshot = camera_snapshot();
    snapshot.camera.dir = None;
    assert!(photo_disabled(snapshot), "no folder");
}

fn focusing() -> AutofocusView {
    AutofocusView::Running(Progress {
        measured: 7,
        best_deg: Some(36.14),
    })
}

#[test]
fn autofocus_button_starts_and_cancels() {
    let mut harness = camera_harness(camera_snapshot(), MANUAL);
    harness.get_by_label("Autofocus").click();
    harness.run();
    assert!(matches!(
        harness.state().intents.as_slice(),
        [Intent::Autofocus]
    ));

    let mut snapshot = camera_snapshot();
    snapshot.focus.autofocus = focusing();
    let mut harness = camera_harness(snapshot, MANUAL);
    harness.get_by_label("focusing: 7 angles measured, sharpest at 36.1°");
    assert!(harness.query_by_label("Autofocus").is_none());
    assert!(disabled(&harness, "Take photo"));
    harness.get_by_label("Cancel autofocus").click();
    harness.run();
    assert!(matches!(
        harness.state().intents.as_slice(),
        [Intent::AutofocusCancel]
    ));
}

#[test]
fn autofocus_shows_how_it_ended_and_why_it_cannot_start() {
    for (view, text) in [
        (
            AutofocusView::Done { angle_deg: 40.72 },
            "in focus at 40.7°",
        ),
        (AutofocusView::Stopped, "autofocus stopped"),
        (
            AutofocusView::Failed("no peak".into()),
            "autofocus: no peak",
        ),
    ] {
        let mut snapshot = camera_snapshot();
        snapshot.focus.autofocus = view;
        let harness = camera_harness(snapshot, MANUAL);
        harness.get_by_label(text);
        assert!(!disabled(&harness, "Autofocus"));
    }
    let mut snapshot = camera_snapshot();
    snapshot.camera.photo = PhotoStatus::Taking;
    assert!(disabled(&camera_harness(snapshot, MANUAL), "Autofocus"));
    let mut snapshot = camera_snapshot();
    snapshot.connection = ConnectionView::Disconnected;
    assert!(disabled(&camera_harness(snapshot, MANUAL), "Autofocus"));
}

#[test]
fn focus_buttons_wait_for_autofocus() {
    let mut snapshot = focus_snapshot(StepSize::Fine);
    snapshot.focus.autofocus = focusing();
    let harness = motion_harness(snapshot);
    assert!(disabled(&harness, "In (−)"));
    assert!(disabled(&harness, "Out (+)"));
}

#[test]
fn a_stop_frame_drops_an_autofocus_start() {
    let kept = stop_wins(vec![Intent::Stop, Intent::Autofocus]);
    assert!(matches!(kept.as_slice(), [Intent::Stop]), "{kept:?}");
}

#[test]
fn sliders_disabled_in_auto() {
    let sliders_disabled = |settings| {
        let harness = camera_harness(camera_snapshot(), settings);
        ["Exposure", "Gain"].map(|label| {
            harness
                .get_by_role_and_label(egui::accesskit::Role::Slider, label)
                .accesskit_node()
                .is_disabled()
        })
    };
    assert_eq!(sliders_disabled(CameraSettings::default()), [true, true]);
    assert_eq!(sliders_disabled(MANUAL), [false, false]);
}

#[test]
fn camera_page_shows_pictures_and_outcomes() {
    let picture = |side: usize| {
        Some(Arc::new(DecodedImage {
            size: [side, side],
            rgb: vec![200; side * side * 3],
        }))
    };
    let mut snapshot = camera_snapshot();
    snapshot.camera.live_view_on = true;
    snapshot.camera.latest_frame = picture(64);
    snapshot.camera.last_photo = picture(128);
    snapshot.camera.photo = PhotoStatus::Failed("disk full".into());
    snapshot.camera.error = Some("live view: refused".into());
    let mut harness = camera_harness(snapshot, MANUAL);
    harness.run();
    harness.get_by_label_contains("disk full");
    harness.get_by_label("live view: refused");
    assert!(
        harness.state().intents.is_empty(),
        "drawing changes nothing"
    );
    let mut snapshot = camera_snapshot();
    snapshot.camera.photo = PhotoStatus::Saved("/photos/a_Moon.jpg".into());
    camera_harness(snapshot, MANUAL).get_by_label_contains("/photos/a_Moon.jpg");
}

#[test]
fn camera_settings_are_remembered() {
    let page = CameraPage {
        settings: MANUAL,
        ..CameraPage::default()
    };
    let restored = CameraPage::restore(Some("/photos".into()), Some(page.settings_text()));
    assert_eq!(restored.settings, MANUAL);
    assert_eq!(restored.dir, "/photos");
    for bad in ["", "manual", "manual x 1", "manual 5 NaN", "manual 5 0"] {
        let restored = CameraPage::restore(None, Some(bad.into()));
        assert_eq!(restored.settings, CameraSettings::default(), "{bad:?}");
    }
}

#[test]
fn telemetry_page_shows_the_camera() {
    let mut telemetry = full_telemetry();
    let mut camera = CameraState {
        frames_sent: 41,
        frames_dropped: 42,
        photos_failed: 43,
        exposure_us: 1_500,
        gain: 2.0,
        ..CameraState::default()
    };
    camera.set_state(camera_state::State::LiveView);
    telemetry.camera = Some(camera);
    let snapshot = connected(Some(telemetry));
    let harness = Harness::builder()
        .with_size([1200.0, 1600.0])
        .build_ui(move |ui| telemetry::show(ui, &snapshot));
    for label in ["camera", "frames sent", "frames dropped", "photos failed"] {
        harness.get_by_label(label);
    }
    for value in ["live view", "41", "42", "43", "1.50 ms ×2.0"] {
        harness.get_by_label(value);
    }
}

/// A telescope in the middle of a track, with something to show on every page.
fn busy_snapshot() -> Snapshot {
    let mut snapshot = connected(Some(full_telemetry()));
    snapshot.stop_unconfirmed = Some("no reply".into());
    snapshot.sim_running = true;
    snapshot.log = log_snapshot().log;
    snapshot.pointing = with_stars(vec![star("Vega", 60.0, 0.0)]).pointing;
    snapshot.pointing.utc_warning = Some("the laptop clock is 3.1 s off GPS".into());
    snapshot.config = config_snapshot(&[("az.pid.kp", Value::F32(2.0))]).config;
    snapshot.focus = focus_snapshot(StepSize::Medium).focus;
    snapshot.firmware = firmware_snapshot(Mode::Hold, true, None).firmware;
    snapshot.camera = camera_snapshot().camera;
    snapshot
}

/// The harness panics on a character none of the installed fonts has.
#[test]
fn every_page_draws_with_the_themes_fonts() {
    let (handle, _intents, snapshots) = ControllerHandle::detached();
    let mut harness = Harness::builder()
        .with_size([1400.0, 900.0])
        .build_eframe(move |cc| GroundApp::new(cc, handle, Duration::from_secs(1)));
    snapshots.send(Arc::new(busy_snapshot())).unwrap();
    for page in Page::TABS {
        harness.state_mut().page = page;
        harness.run_steps(3);
    }
    let heading = harness.ctx.global_style().text_styles[&egui::TextStyle::Heading].clone();
    assert_eq!(heading.family, egui::FontFamily::Name("display".into()));
}

#[test]
fn the_window_is_dark_whatever_the_desktop_prefers() {
    let (handle, _intents, _snapshots) = ControllerHandle::detached();
    let mut harness = Harness::builder()
        .with_theme(egui::Theme::Light)
        .build_eframe(move |cc| GroundApp::new(cc, handle, Duration::from_secs(1)));
    harness.run_steps(2);
    assert!(harness.ctx.global_style().visuals.dark_mode);
}

/// Stop, the warning beside it and every tab stay inside the smallest window.
#[test]
fn stop_is_in_reach_in_the_smallest_window() {
    let (handle, _intents, snapshots) = ControllerHandle::detached();
    let size = egui::vec2(900.0, 600.0);
    let mut harness = Harness::builder()
        .with_size(size)
        .build_eframe(move |cc| GroundApp::new(cc, handle, Duration::from_secs(1)));
    snapshots.send(Arc::new(busy_snapshot())).unwrap();
    harness.run_steps(3);
    let window = egui::Rect::from_min_size(egui::Pos2::ZERO, size);
    for label in ["Stop", "STOP NOT CONFIRMED", "Disconnect", "Log"] {
        let rect = harness.get_by_label(label).rect();
        assert!(window.contains_rect(rect), "{label} at {rect:?}");
    }
    let stop = harness.get_by_label("Stop").rect();
    let disconnect = harness.get_by_label("Disconnect").rect();
    assert!(!stop.intersects(disconnect), "{stop:?} over {disconnect:?}");
}

/// The narrow Overview keeps the status clear of the plots.
#[test]
fn the_overview_fits_the_smallest_window() {
    let snapshot = connected(Some(full_telemetry()));
    let mut harness = Harness::builder()
        .with_size([884.0, 440.0])
        .build_ui(move |ui| {
            overview::show(ui, &snapshot);
        });
    harness.run_steps(3);
    let trajectory = harness.get_by_label_contains("12 buffered").rect();
    let az = harness.get_by_label("Az").rect();
    assert!(
        trajectory.right() < az.left(),
        "{trajectory:?} under {az:?}"
    );
}

/// More stars than fit scroll inside the card, which stays in the window.
#[test]
fn a_long_star_list_stays_in_the_window() {
    let up = Target::stars().map(|target| TargetRow {
        target,
        az_deg: 200.0,
        el_deg: 40.0,
        reachable: true,
        magnitude: Some(1.0),
    });
    let snapshot = with_stars(up.collect());
    assert!(snapshot.pointing.stars.len() > 40);
    let mut harness = Harness::builder()
        .with_size([1200.0, 700.0])
        .build_ui_state(
            move |ui, bottom: &mut f32| {
                pointing::show(ui, &snapshot, &mut String::new());
                *bottom = ui.min_rect().bottom();
            },
            0.0,
        );
    harness.run_steps(3);
    assert!(*harness.state() <= 700.0, "{}", harness.state());
}
