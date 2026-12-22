//! Smoke tests of the pages: each render function is driven with a hand-built snapshot and
//! the intents it returns are collected.

use super::{HeaderState, MotionState, header, motion, overview, stop_wins};
use crate::controller::{Dir, Intent, Snapshot};
use eframe::egui;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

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
    let mut harness = motion_harness(Snapshot::default());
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
    for axis in [&mut snapshot.series.az, &mut snapshot.series.el] {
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

/// The header and the Motion page in one frame, as the window draws them.
fn window_harness(snapshot: Snapshot) -> Harness<'static, Collected<(HeaderState, MotionState)>> {
    Harness::builder()
        .with_size([1200.0, 900.0])
        .build_ui_state(
            move |ui, collected: &mut Collected<(HeaderState, MotionState)>| {
                let (header_state, motion_state) = &mut collected.state;
                let mut intents = header::show(ui, &snapshot, header_state);
                intents.extend(motion::show(ui, &snapshot, motion_state));
                collected.intents.extend(intents);
            },
            Collected::new((HeaderState::default(), MotionState::default())),
        )
}

#[test]
fn space_stops_without_pressing_the_focused_button() {
    let mut harness = window_harness(Snapshot::default());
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
        Intent::Stop,
        Intent::GoTo {
            az_deg: 1.0,
            el_deg: 2.0,
        },
        Intent::Step(Dir::ElPlus),
        Intent::JogPressed(Dir::ElMinus),
        Intent::FocusLost,
    ]);
    assert!(
        matches!(
            intents.as_slice(),
            [
                Intent::JogReleased(Dir::AzPlus),
                Intent::Stop,
                Intent::FocusLost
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
    let mut harness = motion_harness(Snapshot::default());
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
    let mut harness = motion_harness(Snapshot::default());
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
