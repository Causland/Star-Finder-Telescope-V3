//! The header on every page: addresses and connect, link and telescope state, and Stop.

use super::pointing::orient_phase_text;
use super::{fault_text, live, mode_color, mode_name, theme, value};
use crate::controller::{ConnectionView, FocusDir, Intent, OrientationView, Snapshot, StepSize};
use crate::times::hour_minute;
use eframe::egui::{self, Color32, RichText};
use ground_core::session::{SessionConfig, UdpBind};
use std::net::SocketAddr;
use std::time::SystemTime;

pub struct HeaderState {
    /// The telescope address field.
    pub telescope: String,
    /// The telemetry bind address field.
    pub telemetry: String,
    /// Why the last Connect was not sent.
    pub error: Option<String>,
}

impl Default for HeaderState {
    fn default() -> Self {
        let config = SessionConfig::default();
        let telemetry = match config.telemetry {
            UdpBind::Addr(addr) => addr.to_string(),
            UdpBind::Socket(_) => String::new(),
        };
        HeaderState {
            telescope: config.telescope.to_string(),
            telemetry,
            error: None,
        }
    }
}

/// The narrowest header that has room for the app's name and the Stop hint.
const ROOMY_WIDTH: f32 = 1150.0;

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut HeaderState) -> Vec<Intent> {
    let mut intents = Vec::new();
    // Space stops, unless it is typed into a text field; Esc always stops, also while
    // typing. Both are consumed (repeats too), so they never also act on the widget that
    // has keyboard focus.
    let space = !ui.ctx().text_edit_focused() && take_key(ui, egui::Key::Space);
    let escape = take_key(ui, egui::Key::Escape);
    if space || escape {
        intents.push(Intent::Stop);
    }
    // `[` / `]` nudge focus, unless typed into a text field.
    if !ui.ctx().text_edit_focused() {
        for (dir, shift) in take_focus_keys(ui) {
            let step = if shift {
                StepSize::Coarse
            } else {
                snapshot.focus.step
            };
            intents.push(Intent::FocusNudge { dir, step });
        }
    }
    let busy = matches!(
        snapshot.connection,
        ConnectionView::Connected { .. }
            | ConnectionView::Connecting
            | ConnectionView::Reconnecting { .. }
    );
    let roomy = ui.available_width() >= ROOMY_WIDTH;
    ui.horizontal(|ui| {
        if roomy {
            theme::brand(ui);
            ui.separator();
        }
        let label = ui.label(theme::name("telescope")).id;
        ui.add_enabled(
            !busy,
            egui::TextEdit::singleline(&mut state.telescope).desired_width(130.0),
        )
        .labelled_by(label);
        let label = ui.label(theme::name("telemetry bind")).id;
        ui.add_enabled(
            !busy,
            egui::TextEdit::singleline(&mut state.telemetry).desired_width(110.0),
        )
        .labelled_by(label);
        if busy {
            if ui.button("Disconnect").clicked() {
                intents.push(Intent::Disconnect);
            }
        } else if ui.button("Connect").clicked() {
            match parse(state) {
                Ok((telescope, telemetry)) => {
                    state.error = None;
                    intents.push(Intent::Connect {
                        telescope,
                        telemetry,
                    });
                }
                Err(error) => state.error = Some(error),
            }
        }
        if ui
            .add_enabled(!busy, egui::Button::new("Start simulator"))
            .on_hover_text("start telescope-sim on free ports and connect to it")
            .clicked()
        {
            intents.push(Intent::StartSim);
        }
        if let Some(error) = &state.error {
            ui.colored_label(theme::ERROR, error);
        }

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let stop = egui::Button::new(RichText::new("Stop").strong().color(Color32::WHITE))
                .fill(theme::STOP)
                .stroke(egui::Stroke::new(1.0, theme::ERROR))
                .min_size(egui::vec2(96.0, 32.0));
            if ui
                .add(stop)
                .on_hover_text("Stop all motion (Space, or Esc while typing)")
                .clicked()
            {
                intents.push(Intent::Stop);
            }
            if let Some(error) = &snapshot.stop_unconfirmed {
                theme::pill(ui, "STOP NOT CONFIRMED", theme::ERROR).on_hover_text(error);
            } else if roomy {
                ui.label(RichText::new("Space / Esc = Stop").weak());
            }
        });
    });
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        // A label that does not fit moves to the next line whole.
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
        connection_label(ui, snapshot);
        ui.separator();
        let live = live(snapshot);
        match &snapshot.time_sync {
            Some(sync) if live => {
                let rtt_ms = sync.rtt.as_secs_f64() * 1e3;
                ui.label(format!("sync ±{:.1} ms (rtt {rtt_ms:.1} ms)", rtt_ms / 2.0));
            }
            _ => {
                ui.label(RichText::new("sync —").weak());
            }
        }
        ui.separator();
        let telemetry = snapshot.telemetry.as_ref();
        ui.label(theme::name("mode"));
        match telemetry {
            Some(t) if live => theme::pill(ui, mode_name(t.mode()), mode_color(t.mode())),
            _ => ui.label(value(telemetry.map_or("—", |t| mode_name(t.mode())), false)),
        };
        ui.separator();
        ui.label(theme::name("fault"));
        let fault = telemetry.map_or("—".into(), fault_text);
        if live && fault != "—" {
            theme::pill(ui, fault, theme::ERROR);
        } else {
            ui.label(value(fault, live));
        }
        ui.separator();
        ui.label(theme::name("firmware"));
        ui.label(value(
            telemetry
                .and_then(|t| t.system.as_ref())
                .map_or("—", |s| s.firmware_version.as_str()),
            live,
        ));
        if snapshot.sim_running {
            ui.separator();
            ui.label("simulator running");
        }
        ui.separator();
        orientation_label(ui, snapshot);
        if let Some(warning) = &snapshot.pointing.utc_warning {
            ui.separator();
            ui.colored_label(theme::WARN, warning);
        }
    });
    intents
}

/// Not oriented, orienting, oriented, or stale (with why, on hover).
fn orientation_label(ui: &mut egui::Ui, snapshot: &Snapshot) {
    match &snapshot.pointing.orientation {
        OrientationView::NotOriented { reason: None } => {
            ui.label(RichText::new("not oriented").weak());
        }
        OrientationView::NotOriented {
            reason: Some(reason),
        } => {
            ui.colored_label(theme::WARN, "orientation stale")
                .on_hover_text(reason);
        }
        OrientationView::Orienting(phase) => {
            ui.label(orient_phase_text(phase));
        }
        OrientationView::Oriented { at, .. } => {
            ui.label(format!("oriented {} UTC", hour_minute(*at)));
        }
    }
}

/// Consumes this frame's presses of `key`; true if one of them was a fresh press (not a
/// repeat).
fn take_key(ui: &egui::Ui, key: egui::Key) -> bool {
    ui.ctx().input_mut(|i| {
        let fresh = i.events.iter().any(|event| {
            matches!(
                event,
                egui::Event::Key { key: k, pressed: true, repeat: false, modifiers, .. }
                    if *k == key && modifiers.matches_logically(egui::Modifiers::NONE)
            )
        });
        let consumed = i.consume_key(egui::Modifiers::NONE, key);
        fresh && consumed
    })
}

/// Consumes this frame's `[` and `]` key events, repeats too, and returns the direction of
/// each fresh press (not repeat) and whether Shift was down. With Shift some layouts report the
/// curly bracket as the key, so both are taken. A press with Ctrl, Alt or Command is left
/// alone.
fn take_focus_keys(ui: &egui::Ui) -> Vec<(FocusDir, bool)> {
    use egui::Key::{CloseBracket, CloseCurlyBracket, OpenBracket, OpenCurlyBracket};
    let dir = |key| match key {
        OpenBracket | OpenCurlyBracket => Some(FocusDir::In),
        CloseBracket | CloseCurlyBracket => Some(FocusDir::Out),
        _ => None,
    };
    ui.ctx().input_mut(|i| {
        let mut found = Vec::new();
        i.events.retain(|event| {
            let egui::Event::Key {
                key,
                pressed,
                repeat,
                modifiers,
                ..
            } = event
            else {
                return true;
            };
            let Some(d) = dir(*key) else {
                return true;
            };
            if modifiers.ctrl || modifiers.alt || modifiers.command || modifiers.mac_cmd {
                return true;
            }
            if *pressed && !*repeat {
                found.push((d, modifiers.shift));
            }
            false
        });
        found
    })
}

fn connection_label(ui: &mut egui::Ui, snapshot: &Snapshot) {
    match &snapshot.connection {
        ConnectionView::Disconnected => {
            ui.label("Disconnected");
        }
        ConnectionView::Connecting => {
            ui.label("Connecting…");
        }
        ConnectionView::Connected { telescope } => {
            theme::pill(ui, format!("● Connected {telescope}"), theme::GOOD);
        }
        ConnectionView::Reconnecting { since, attempts } => {
            let down = SystemTime::now().duration_since(*since).unwrap_or_default();
            ui.colored_label(theme::WARN, format!("Reconnecting… ({} s)", down.as_secs()))
                .on_hover_text(format!("attempt {attempts}"));
        }
        ConnectionView::Closed { reason } => {
            ui.colored_label(theme::WARN, format!("Closed: {reason}"));
        }
        ConnectionView::Failed { error } => {
            ui.colored_label(theme::ERROR, format!("Failed: {error}"));
        }
    }
}

fn parse(state: &HeaderState) -> Result<(SocketAddr, SocketAddr), String> {
    let telescope = state
        .telescope
        .trim()
        .parse()
        .map_err(|_| format!("telescope address {:?} is not ip:port", state.telescope))?;
    let telemetry = state
        .telemetry
        .trim()
        .parse()
        .map_err(|_| format!("telemetry address {:?} is not ip:port", state.telemetry))?;
    Ok((telescope, telemetry))
}
