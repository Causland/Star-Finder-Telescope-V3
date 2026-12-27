//! The Motion page: jog (rate or step), go-to, track sweep and nudge on the left; the az/el
//! plots, the error plot and the track's status on the right.
//!
//! Arrow keys jog on this page only, and only while no text field has focus: up is
//! elevation increasing, right is azimuth increasing. A key's release is always handled,
//! even when a text field took focus while it was held.

use super::widgets::button;
use super::{live, plots, theme, track_grid, track_running, value};
use crate::controller::{
    ConnectionView, Dir, FocusDir, Intent, JogMode, JogView, Motion, Refusal, Snapshot, StepSize,
};
use eframe::egui::{self, RichText};
use ground_core::focus::FocusLimit;
use std::time::Duration;

/// The page's own state. Jog mode, rate and step live here and are sent to the controller
/// when they change: the UI is the only one that sets them.
pub struct MotionState {
    mode: JogMode,
    rate_dps: f64,
    step_deg: f64,
    /// Arrow keys held in Rate mode.
    keys: Vec<Dir>,
    /// Jog buttons held in Rate mode.
    buttons: Vec<Dir>,
    /// Directions sent as `JogPressed` and not yet released.
    sent: Vec<Dir>,
    /// Set when the held jog was forgotten (focus loss, page change): pointer-held jog
    /// buttons are ignored until every pointer button is up, as the button may still
    /// read as held.
    buttons_latched: bool,
    /// Kept in [0, 360).
    pub(super) goto_az: f64,
    goto_el: f64,
    sweep_az_dps: f64,
    sweep_el_dps: f64,
    sweep_duration_s: f64,
    sweep_until_stopped: bool,
    nudge_deg: f64,
}

impl Default for MotionState {
    fn default() -> Self {
        let jog = JogView::default();
        MotionState {
            mode: jog.mode,
            rate_dps: jog.rate_dps,
            step_deg: jog.step_deg,
            keys: Vec::new(),
            buttons: Vec::new(),
            sent: Vec::new(),
            buttons_latched: false,
            goto_az: 0.0,
            goto_el: 45.0,
            sweep_az_dps: 0.5,
            sweep_el_dps: 0.0,
            sweep_duration_s: 30.0,
            sweep_until_stopped: false,
            nudge_deg: 0.5,
        }
    }
}

impl MotionState {
    /// A rate jog was asked for and not released yet.
    pub fn holding(&self) -> bool {
        !self.sent.is_empty()
    }

    /// The controller releases the jog on its own (page change, focus loss): forget what
    /// is held, so a later key-up sends nothing.
    pub fn forget_held(&mut self) {
        self.keys.clear();
        self.buttons.clear();
        self.sent.clear();
        self.buttons_latched = true;
    }
}

const RATE_PRESETS: [f64; 6] = [0.1, 0.5, 1.0, 2.0, 5.0, 10.0];
const STEP_PRESETS: [f64; 4] = [0.1, 1.0, 5.0, 10.0];

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut MotionState) -> Vec<Intent> {
    let mut intents = Vec::new();
    let mut interlocks = snapshot.interlocks();
    interlocks.jog_held |= state.holding();
    let blocked = Blocked {
        jog: interlocks.refusal(Motion::Jog).map(Refusal::text),
        moves: interlocks.refusal(Motion::Move).map(Refusal::text),
        start: interlocks.refusal(Motion::Start).map(Refusal::text),
        nudge: !track_running(snapshot) || interlocks.jog_held || interlocks.centring,
    };
    // A button held while it is greyed (the link dropped, say) must be pressed again: the jog
    // does not start by itself once the reason has passed.
    state.buttons_latched |= blocked.jog.is_some();
    if state.buttons_latched && !ui.input(|i| i.pointer.any_down()) {
        state.buttons_latched = false;
    }
    // A held mouse button does not jog while the window is unfocused or latched.
    let buttons_live = !state.buttons_latched && ui.input(|i| i.viewport().focused) != Some(false);
    arrow_keys(ui, state, blocked.moves.is_some(), &mut intents);

    egui::Panel::left("motion-controls")
        .resizable(false)
        .show_separator_line(false)
        .frame(egui::Frame::NONE.inner_margin(egui::Margin {
            right: 10,
            ..egui::Margin::ZERO
        }))
        .exact_size(446.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                controls(ui, snapshot, state, blocked, buttons_live, &mut intents);
            });
        });
    let bare = egui::Frame::NONE;
    egui::CentralPanel::default().frame(bare).show(ui, |ui| {
        let plot_height = ((ui.available_height() - 265.0) / 3.0 - theme::CARD_HEIGHT).max(80.0);
        plots::axis(
            ui,
            "motion-az",
            "Az",
            None,
            &snapshot.series.az,
            plot_height,
            true,
        );
        plots::axis(
            ui,
            "motion-el",
            "El",
            None,
            &snapshot.series.el,
            plot_height,
            true,
        );
        plots::error(ui, "motion-error", &snapshot.series, plot_height);
        theme::card(ui, "Track", |ui| track_grid(ui, "motion-track", snapshot));
    });

    // The rate jog asked for: every held key and button, while in Rate mode.
    let mut wanted: Vec<Dir> = Vec::new();
    if state.mode == JogMode::Rate {
        for dir in state.keys.iter().chain(&state.buttons) {
            if !wanted.contains(dir) {
                wanted.push(*dir);
            }
        }
    }
    for dir in state.sent.clone() {
        if !wanted.contains(&dir) {
            state.sent.retain(|d| *d != dir);
            intents.push(Intent::JogReleased(dir));
        }
    }
    for dir in wanted {
        if !state.sent.contains(&dir) {
            state.sent.push(dir);
            intents.push(Intent::JogPressed(dir));
        }
    }
    intents
}

/// Why controls are greyed out, if they are.
#[derive(Clone, Copy)]
struct Blocked {
    /// The rate jog buttons.
    jog: Option<&'static str>,
    /// Step and go-to.
    moves: Option<&'static str>,
    /// The sweep.
    start: Option<&'static str>,
    nudge: bool,
}

/// Arrow key presses (not repeats) and releases this frame; no step while `moves_blocked`.
fn arrow_keys(ui: &egui::Ui, state: &mut MotionState, moves_blocked: bool, out: &mut Vec<Intent>) {
    let typing = ui.ctx().text_edit_focused();
    let events = ui.input(|i| i.events.clone());
    let jog_keys = events.iter().any(|event| {
        matches!(event, egui::Event::Key { key, pressed: true, .. } if key_dir(*key).is_some())
    });
    if jog_keys && !typing {
        // The arrows jog: no widget gets them, and egui's arrow-key focus navigation
        // (already applied this frame) is undone, so jogging never leaves a button
        // focused for Space (Stop) to press.
        ui.ctx().input_mut(|i| {
            for key in [
                egui::Key::ArrowUp,
                egui::Key::ArrowDown,
                egui::Key::ArrowLeft,
                egui::Key::ArrowRight,
            ] {
                i.consume_key(egui::Modifiers::NONE, key);
            }
        });
        ui.memory_mut(|m| {
            if let Some(id) = m.focused() {
                m.surrender_focus(id);
            }
        });
    }
    for event in events {
        let egui::Event::Key {
            key,
            pressed,
            repeat,
            ..
        } = event
        else {
            continue;
        };
        let Some(dir) = key_dir(key) else {
            continue;
        };
        if !pressed {
            // Handled even while typing: the key may have been pressed before.
            state.keys.retain(|d| *d != dir);
        } else if !repeat && !typing {
            match state.mode {
                JogMode::Rate => {
                    if !state.keys.contains(&dir) {
                        state.keys.push(dir);
                    }
                }
                JogMode::Step => {
                    if !moves_blocked {
                        out.push(Intent::Step(dir));
                    }
                }
            }
        }
    }
}

fn key_dir(key: egui::Key) -> Option<Dir> {
    match key {
        egui::Key::ArrowUp => Some(Dir::ElPlus),
        egui::Key::ArrowDown => Some(Dir::ElMinus),
        egui::Key::ArrowRight => Some(Dir::AzPlus),
        egui::Key::ArrowLeft => Some(Dir::AzMinus),
        _ => None,
    }
}

fn dir_label(dir: Dir) -> &'static str {
    match dir {
        Dir::AzPlus => "az +",
        Dir::AzMinus => "az −",
        Dir::ElPlus => "el +",
        Dir::ElMinus => "el −",
    }
}

/// The left column.
fn controls(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut MotionState,
    blocked: Blocked,
    buttons_live: bool,
    intents: &mut Vec<Intent>,
) {
    let keys = theme::hint(match state.mode {
        JogMode::Rate => "hold a button or an arrow key",
        JogMode::Step => "each click or arrow key moves one step",
    });
    theme::card_with(ui, "Jog", keys, |ui| {
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| jog(ui, state, blocked, buttons_live, intents));
            ui.vertical(|ui| position(ui, snapshot));
        });
        jog_amounts(ui, state, intents);
    });
    theme::card(ui, "Go to", |ui| go_to(ui, state, blocked, intents));
    let from = theme::hint("from the current position");
    theme::card_with(ui, "Track sweep", from, |ui| {
        sweep(ui, state, blocked, intents)
    });
    let what = theme::hint("offset the running track's path");
    theme::card_with(ui, "Nudge", what, |ui| nudge(ui, state, blocked, intents));
    let keys = theme::hint("keys: [ ]  (Shift: coarse)");
    theme::card_with(ui, "Focus", keys, |ui| focus(ui, snapshot, intents));
}

/// The Jog section: its mode and the arrow buttons.
fn jog(
    ui: &mut egui::Ui,
    state: &mut MotionState,
    blocked: Blocked,
    buttons_live: bool,
    intents: &mut Vec<Intent>,
) {
    ui.horizontal(|ui| {
        for (mode, name) in [(JogMode::Rate, "Rate"), (JogMode::Step, "Step")] {
            if ui.selectable_label(state.mode == mode, name).clicked() && state.mode != mode {
                state.mode = mode;
                // Release what is held before the mode changes.
                state.keys.clear();
                state.buttons.clear();
                intents.extend(state.sent.drain(..).map(Intent::JogReleased));
                intents.push(Intent::JogMode(mode));
            }
        }
    });

    state.buttons.clear();
    egui::Grid::new("jog-arrows")
        .spacing([6.0, 6.0])
        .show(ui, |ui| {
            let cells = [
                [None, Some(Dir::ElPlus), None],
                [Some(Dir::AzMinus), None, Some(Dir::AzPlus)],
                [None, Some(Dir::ElMinus), None],
            ];
            for row in cells {
                for cell in row {
                    match cell {
                        Some(dir) => jog_button(ui, dir, state, blocked, buttons_live, intents),
                        None => {
                            ui.label("");
                        }
                    }
                }
                ui.end_row();
            }
        });
}

/// The jog rate and the step size, each with its presets.
fn jog_amounts(ui: &mut egui::Ui, state: &mut MotionState, intents: &mut Vec<Intent>) {
    egui::Grid::new("jog-amounts")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(theme::name("rate"));
            ui.horizontal(|ui| {
                let mut rate = state.rate_dps;
                ui.add(
                    egui::DragValue::new(&mut rate)
                        .range(0.1..=10.0)
                        .speed(0.05)
                        .suffix(" °/s"),
                );
                for preset in RATE_PRESETS {
                    if ui.small_button(format!("{preset}")).clicked() {
                        rate = preset;
                    }
                }
                if rate != state.rate_dps {
                    state.rate_dps = rate;
                    intents.push(Intent::SetRate(rate));
                }
            });
            ui.end_row();
            ui.label(theme::name("step size"));
            ui.horizontal(|ui| {
                let mut step = state.step_deg;
                ui.add(
                    egui::DragValue::new(&mut step)
                        .range(0.01..=10.0)
                        .speed(0.05)
                        .suffix(" °"),
                );
                for preset in STEP_PRESETS {
                    if ui.small_button(format!("{preset}")).clicked() {
                        step = preset;
                    }
                }
                if step != state.step_deg {
                    state.step_deg = step;
                    intents.push(Intent::SetStep(step));
                }
            });
            ui.end_row();
        });
}

/// The Go to section.
fn go_to(ui: &mut egui::Ui, state: &mut MotionState, blocked: Blocked, intents: &mut Vec<Intent>) {
    ui.horizontal(|ui| {
        ui.label(theme::name("az"));
        ui.add(
            egui::DragValue::new(&mut state.goto_az)
                .speed(0.1)
                .suffix(" °"),
        );
        state.goto_az = wrap_az(state.goto_az);
        ui.label(theme::name("el"));
        ui.add(
            egui::DragValue::new(&mut state.goto_el)
                .range(-90.0..=90.0)
                .speed(0.1)
                .suffix(" °"),
        );
        if button(ui, egui::Button::new("Go"), blocked.moves).clicked() {
            intents.push(Intent::GoTo {
                az_deg: wrap_az(state.goto_az),
                el_deg: state.goto_el,
            });
        }
    });
}

/// The Track sweep section.
fn sweep(ui: &mut egui::Ui, state: &mut MotionState, blocked: Blocked, intents: &mut Vec<Intent>) {
    ui.horizontal(|ui| {
        ui.label(theme::name("az"));
        ui.add(
            egui::DragValue::new(&mut state.sweep_az_dps)
                .range(-10.0..=10.0)
                .speed(0.01)
                .suffix(" °/s"),
        );
        ui.label(theme::name("el"));
        ui.add(
            egui::DragValue::new(&mut state.sweep_el_dps)
                .range(-10.0..=10.0)
                .speed(0.01)
                .suffix(" °/s"),
        );
    });
    ui.horizontal(|ui| {
        ui.label(theme::name("duration"));
        ui.add_enabled(
            !state.sweep_until_stopped,
            egui::DragValue::new(&mut state.sweep_duration_s)
                .range(1.0..=3600.0)
                .speed(1.0)
                .suffix(" s"),
        );
        ui.checkbox(&mut state.sweep_until_stopped, "until stopped");
        if button(ui, egui::Button::new("Start sweep"), blocked.start).clicked() {
            intents.push(Intent::TrackSweep {
                az_rate_dps: state.sweep_az_dps,
                el_rate_dps: state.sweep_el_dps,
                duration: (!state.sweep_until_stopped)
                    .then(|| Duration::from_secs_f64(state.sweep_duration_s)),
            });
        }
    });
}

/// The Nudge section.
fn nudge(ui: &mut egui::Ui, state: &mut MotionState, blocked: Blocked, intents: &mut Vec<Intent>) {
    ui.horizontal(|ui| {
        ui.add(
            egui::DragValue::new(&mut state.nudge_deg)
                .range(0.01..=5.0)
                .speed(0.01)
                .suffix(" °"),
        );
        let nudge = state.nudge_deg;
        for (label, daz, del) in [
            ("Δaz −", -nudge, 0.0),
            ("Δaz +", nudge, 0.0),
            ("Δel −", 0.0, -nudge),
            ("Δel +", 0.0, nudge),
        ] {
            if ui
                .add_enabled(!blocked.nudge, egui::Button::new(label))
                .clicked()
            {
                intents.push(Intent::Nudge {
                    daz_deg: daz,
                    del_deg: del,
                });
            }
        }
    });
}

/// The Focus section: status line, In/Out buttons and the step choice. The keys `[` and `]`
/// are handled with the header's.
fn focus(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    let connected = matches!(snapshot.connection, ConnectionView::Connected { .. });
    let status = &snapshot.focus.status;
    ui.horizontal_wrapped(|ui| {
        if !connected {
            ui.label(RichText::new("not connected").weak());
            return;
        }
        let Some(angle) = status.angle_deg else {
            ui.label(RichText::new("no focus telemetry").weak());
            return;
        };
        let mut text = format!("{angle:.1}°");
        if let (true, Some(target)) = (status.moving, status.target_deg) {
            text += &format!(" → {target:.1}° (moving)");
        } else if status.moving {
            text += " (moving)";
        }
        ui.label(value(text, true));
        match status.limit {
            Some(FocusLimit::Low) => {
                ui.colored_label(theme::WARN, "at the inner limit");
            }
            Some(FocusLimit::High) => {
                ui.colored_label(theme::WARN, "at the outer limit");
            }
            None => {}
        }
    });
    if let Some(error) = &snapshot.focus.last_error {
        ui.colored_label(theme::ERROR, error);
    }
    let can_nudge = connected && !snapshot.autofocus_running();
    let step = snapshot.focus.step;
    ui.horizontal(|ui| {
        for (label, dir) in [("In (−)", FocusDir::In), ("Out (+)", FocusDir::Out)] {
            if ui
                .add_enabled(can_nudge, egui::Button::new(label))
                .clicked()
            {
                intents.push(Intent::FocusNudge { dir, step });
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label(theme::name("step"));
        for (choice, label) in [
            (StepSize::Fine, "Fine 2°"),
            (StepSize::Medium, "Medium 10°"),
            (StepSize::Coarse, "Coarse 45°"),
        ] {
            if ui.radio(step == choice, label).clicked() && step != choice {
                intents.push(Intent::FocusStep(choice));
            }
        }
    });
}

/// One arrow button: held in Rate mode, clicked in Step mode.
fn jog_button(
    ui: &mut egui::Ui,
    dir: Dir,
    state: &mut MotionState,
    blocked: Blocked,
    buttons_live: bool,
    intents: &mut Vec<Intent>,
) {
    let arrow = egui::Button::new(dir_label(dir))
        .min_size(egui::vec2(60.0, 36.0))
        .selected(state.sent.contains(&dir));
    match state.mode {
        JogMode::Rate => {
            let response = button(ui, arrow, blocked.jog);
            if buttons_live && response.is_pointer_button_down_on() {
                state.buttons.push(dir);
            }
        }
        JogMode::Step => {
            if button(ui, arrow, blocked.moves).clicked() {
                intents.push(Intent::Step(dir));
            }
        }
    }
}

/// An azimuth wrapped into [0, 360).
fn wrap_az(az_deg: f64) -> f64 {
    let wrapped = az_deg.rem_euclid(360.0);
    // A tiny negative angle rounds up to 360.
    if wrapped >= 360.0 { 0.0 } else { wrapped }
}

/// Measured and commanded position, and the next step's origin.
fn position(ui: &mut egui::Ui, snapshot: &Snapshot) {
    let live = live(snapshot);
    let telemetry = snapshot.telemetry.as_ref();
    egui::Grid::new("motion-position")
        .num_columns(3)
        .show(ui, |ui| {
            ui.label("");
            ui.label(theme::name("measured"));
            ui.label(theme::name("setpoint"));
            ui.end_row();
            for (name, axis) in [
                ("az", telemetry.and_then(|t| t.az.as_ref())),
                ("el", telemetry.and_then(|t| t.el.as_ref())),
            ] {
                ui.label(theme::name(name));
                ui.label(value(
                    axis.map_or("—".into(), |a| format!("{:.3}°", a.angle_deg)),
                    live,
                ));
                ui.label(value(
                    axis.and_then(|a| a.setpoint_deg)
                        .map_or("—".into(), |s| format!("{s:.3}°")),
                    live,
                ));
                ui.end_row();
            }
            ui.label(theme::name("step from"));
            ui.label(value(
                snapshot
                    .jog
                    .step_target
                    .map_or("—".into(), |(az, el)| format!("{az:.3}°, {el:.3}°")),
                true,
            ));
            ui.end_row();
        });
}
