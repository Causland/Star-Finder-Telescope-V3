//! The Pointing page: the orientation and Orient, and the sync, on the left; the targets
//! with a Go for each on the right.
//!
//! A button the controller would refuse is greyed, and its hover says why.

use super::track_running;
use crate::controller::{ConnectionView, Intent, OrientationView, Snapshot, TargetRow};
use eframe::egui::{self, Color32, RichText};
use ground_core::pointing::OrientPhase;
use ground_core::tracker::TrackPhase;
use std::time::{SystemTime, UNIX_EPOCH};

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, star_filter: &mut String) -> Vec<Intent> {
    let mut intents = Vec::new();
    egui::Panel::left("pointing-left")
        .resizable(false)
        .exact_size(360.0)
        .show(ui, |ui| {
            ui.group(|ui| {
                ui.set_width(ui.available_width());
                orientation(ui, snapshot, &mut intents);
            });
            ui.group(|ui| {
                ui.set_width(ui.available_width());
                sync(ui, snapshot, &mut intents);
            });
        });
    egui::CentralPanel::default().show(ui, |ui| {
        ui.group(|ui| {
            ui.set_width(ui.available_width());
            targets(ui, snapshot, star_filter, &mut intents);
        });
    });
    intents
}

fn orientation(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    ui.heading("Orientation");
    match &snapshot.pointing.orientation {
        OrientationView::NotOriented { reason: None } => {
            ui.label("not oriented");
        }
        OrientationView::NotOriented {
            reason: Some(reason),
        } => {
            ui.colored_label(Color32::YELLOW, format!("not oriented: {reason}"));
        }
        OrientationView::Orienting(phase) => {
            ui.label(orient_phase_text(phase));
        }
        OrientationView::Oriented {
            heading_deg,
            pitch_deg,
            roll_deg,
            bias_residual_ut,
            at,
        } => {
            ui.label(format!("oriented {} UTC", time_of_day(*at)));
            ui.label(
                RichText::new(format!(
                    "heading {heading_deg:.1}°  tilt {:.1}° (pitch {pitch_deg:+.1}° roll \
                     {roll_deg:+.1}°)",
                    pitch_deg.hypot(*roll_deg)
                ))
                .monospace(),
            );
            ui.label(RichText::new(format!("bias fit ±{bias_residual_ut:.1} µT")).monospace());
        }
    }
    ui.horizontal(|ui| {
        if button(
            ui,
            "Orient",
            orient_blocked(snapshot),
            "spin a full turn in azimuth, then take a quiet reading; Stop cancels",
        ) {
            intents.push(Intent::Orient);
        }
        ui.label(RichText::new("(spin + quiet reading)").weak());
    });
}

fn sync(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    ui.heading("Sync");
    let pointing = &snapshot.pointing;
    match pointing.tracking {
        Some(target) => ui.label(format!("tracking {}", target.name())),
        None => ui.label(RichText::new("not following a target").weak()),
    };
    match pointing.sync {
        Some(sync) => ui.label(
            RichText::new(format!(
                "offsets az {:+.2}°  el {:+.2}°",
                sync.az_deg, sync.el_deg
            ))
            .monospace(),
        ),
        None => ui.label(RichText::new("no sync").weak()),
    };
    ui.horizontal(|ui| {
        let label = match pointing.tracking {
            Some(target) => format!("Sync on {}", target.name()),
            None => "Sync".into(),
        };
        if button(
            ui,
            &label,
            sync_blocked(snapshot),
            "centre the target (nudges), then sync: the offset applies to every target",
        ) {
            intents.push(Intent::Sync);
        }
        let clear = pointing
            .sync
            .is_none()
            .then(|| "no sync to clear".to_string());
        if button(ui, "Clear sync", clear, "drop the sync offset") {
            intents.push(Intent::ClearSync);
        }
    });
}

fn targets(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    star_filter: &mut String,
    intents: &mut Vec<Intent>,
) {
    ui.heading("Targets");
    if snapshot.pointing.targets.is_empty() {
        ui.label(RichText::new("no GPS fix: the targets need the location").weak());
        return;
    }
    egui::Grid::new("pointing-targets")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            for row in &snapshot.pointing.targets {
                let text = |text: String| {
                    let text = RichText::new(text).monospace();
                    if row.reachable { text } else { text.weak() }
                };
                ui.label(row.target.name());
                ui.label(text(format!("el {:5.1}°", row.el_deg)));
                ui.label(text(format!("az {:5.1}°", row.az_deg)));
                if row.reachable {
                    ui.label("");
                } else {
                    ui.label(RichText::new("below reach").weak());
                }
                if button(
                    ui,
                    "Go",
                    go_blocked(snapshot, row),
                    "go to it and follow it until it sets or you Stop",
                ) {
                    intents.push(Intent::GoToTarget(row.target));
                }
                ui.end_row();
            }
        });
    stars(ui, snapshot, star_filter, intents);
}

/// The reachable named stars whose name contains the filter, ignoring case and the
/// filter's surrounding spaces.
fn stars(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    star_filter: &mut String,
    intents: &mut Vec<Intent>,
) {
    let stars = &snapshot.pointing.stars;
    ui.separator();
    ui.horizontal(|ui| {
        ui.heading(format!("Stars ({} up)", stars.len()));
        let label = ui.label("filter");
        ui.text_edit_singleline(star_filter).labelled_by(label.id);
    });
    if stars.is_empty() {
        ui.label(RichText::new("no named stars above reach").weak());
        return;
    }
    let needle = star_filter.trim().to_lowercase();
    let mut shown = stars
        .iter()
        .filter(|row| row.target.name().to_lowercase().contains(&needle))
        .peekable();
    if shown.peek().is_none() {
        ui.label(RichText::new("no star matches the filter").weak());
        return;
    }
    egui::Grid::new("pointing-stars")
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            for row in shown {
                ui.label(row.target.name());
                ui.label(RichText::new(format!("el {:5.1}°", row.el_deg)).monospace());
                ui.label(RichText::new(format!("az {:5.1}°", row.az_deg)).monospace());
                let magnitude = row
                    .magnitude
                    .map_or(String::new(), |m| format!("mag {m:4.1}"));
                ui.label(RichText::new(magnitude).monospace());
                if button(
                    ui,
                    "Go",
                    go_blocked(snapshot, row),
                    "go to it and follow it until it sets or you Stop",
                ) {
                    intents.push(Intent::GoToTarget(row.target));
                }
                ui.end_row();
            }
        });
}

/// A button, greyed with `blocked` as its hover when that is set.
fn button(ui: &mut egui::Ui, text: &str, blocked: Option<String>, hover: &str) -> bool {
    let response = ui.add_enabled(blocked.is_none(), egui::Button::new(text));
    let response = match &blocked {
        Some(reason) => response.on_disabled_hover_text(reason),
        None => response.on_hover_text(hover),
    };
    response.clicked()
}

/// Why nothing that moves the mount, or changes the path it follows, may be sent now, if
/// so: not connected or reconnecting, a jog held, a stop unconfirmed, or Orient running.
fn command_blocked(snapshot: &Snapshot) -> Option<String> {
    let reason = if matches!(snapshot.connection, ConnectionView::Reconnecting { .. }) {
        "reconnecting"
    } else if !matches!(snapshot.connection, ConnectionView::Connected { .. }) {
        "not connected"
    } else if !snapshot.jog.held.is_empty() {
        "release the jog first"
    } else if snapshot.stop_unconfirmed.is_some() {
        "stop not confirmed yet"
    } else if matches!(snapshot.pointing.orientation, OrientationView::Orienting(_)) {
        "Orient is running"
    } else {
        return None;
    };
    Some(reason.into())
}

/// Why nothing that moves the mount may start now, if so: `command_blocked`, or a track
/// running.
fn move_blocked(snapshot: &Snapshot) -> Option<String> {
    command_blocked(snapshot)
        .or_else(|| track_running(snapshot).then(|| "a track is running — Stop it first".into()))
}

/// "no GPS fix" when the latest telemetry has no fix (or there is none): Orient and Go need
/// the location.
fn no_fix(snapshot: &Snapshot) -> Option<String> {
    let fix = snapshot.telemetry.as_ref().is_some_and(|t| t.gps.is_some());
    (!fix).then(|| "no GPS fix".into())
}

pub(super) fn orient_blocked(snapshot: &Snapshot) -> Option<String> {
    move_blocked(snapshot).or_else(|| no_fix(snapshot))
}

pub(super) fn go_blocked(snapshot: &Snapshot, row: &TargetRow) -> Option<String> {
    move_blocked(snapshot).or_else(|| match &snapshot.pointing.orientation {
        OrientationView::Oriented { .. } if row.reachable => no_fix(snapshot),
        OrientationView::Oriented { .. } => Some("below the telescope's reach".into()),
        OrientationView::NotOriented {
            reason: Some(reason),
        } => Some(format!("not oriented: {reason}")),
        _ => Some("not oriented — Orient first".into()),
    })
}

pub(super) fn sync_blocked(snapshot: &Snapshot) -> Option<String> {
    if let Some(reason) = command_blocked(snapshot) {
        return Some(reason);
    }
    if snapshot.pointing.tracking.is_none() {
        return Some("not following a target".into());
    }
    let tracking = snapshot
        .track
        .as_ref()
        .is_some_and(|t| t.phase == TrackPhase::Tracking);
    (!tracking).then(|| "the track is not running yet".into())
}

pub(super) fn orient_phase_text(phase: &OrientPhase) -> String {
    match phase {
        OrientPhase::Spinning { turned_deg } => {
            format!("orienting: spinning, {:.0}° turned", turned_deg.abs())
        }
        OrientPhase::Settling => "orienting: settling".into(),
        OrientPhase::Reading => "orienting: quiet reading".into(),
    }
}

/// HH:MM in UTC.
pub(super) fn time_of_day(at: SystemTime) -> String {
    let secs = at.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    format!("{:02}:{:02}", secs / 3600 % 24, secs / 60 % 60)
}
