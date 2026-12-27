//! The Pointing page: the orientation and Orient, and the sync, on the left; the targets
//! with a Go for each on the right.
//!
//! A button the controller would refuse is greyed, and its hover says why.

use super::{theme, widgets};
use crate::controller::{CentreView, Intent, Motion, OrientationView, Snapshot, TargetRow};
use crate::times::hour_minute;
use eframe::egui::{self, RichText};
use ground_core::centre::Progress;
use ground_core::pointing::{AxisOffset, MAX_GEAR_PLAY_DEG, OrientPhase};
use ground_core::tracker::TrackPhase;

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, star_filter: &mut String) -> Vec<Intent> {
    let mut intents = Vec::new();
    egui::Panel::left("pointing-left")
        .resizable(false)
        .show_separator_line(false)
        .frame(egui::Frame::NONE.inner_margin(egui::Margin {
            right: 10,
            ..egui::Margin::ZERO
        }))
        .exact_size(370.0)
        .show(ui, |ui| {
            theme::card(ui, "Orientation", |ui| {
                orientation(ui, snapshot, &mut intents);
            });
            theme::card(ui, "Sync", |ui| sync(ui, snapshot, &mut intents));
        });
    let bare = egui::Frame::NONE;
    egui::CentralPanel::default().frame(bare).show(ui, |ui| {
        theme::card(ui, "Targets", |ui| {
            targets(ui, snapshot, star_filter, &mut intents);
        });
    });
    intents
}

fn orientation(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    match &snapshot.pointing.orientation {
        OrientationView::NotOriented { reason: None } => {
            ui.label("not oriented");
        }
        OrientationView::NotOriented {
            reason: Some(reason),
        } => {
            ui.colored_label(theme::WARN, format!("not oriented: {reason}"));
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
            ui.label(format!("oriented {} UTC", hour_minute(*at)));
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
            .then(|| "no sync to clear".to_string())
            .or_else(|| {
                snapshot
                    .centring()
                    .then(|| "centring is running".to_string())
            });
        if button(ui, "Clear sync", clear, "drop the sync offset") {
            intents.push(Intent::ClearSync);
        }
    });
    centre(ui, snapshot, intents);
    gear_play(ui, pointing.gear_play, intents);
}

/// The Centre button, or Cancel while it runs, and how the run is going or ended.
fn centre(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    let view = &snapshot.pointing.centre;
    if let CentreView::Running(progress) = view {
        if ui.button("Cancel centring").clicked() {
            intents.push(Intent::CentreCancel);
        }
        ui.label(match progress {
            Progress::Searching { places: 0, .. } => "looking for it in the live view".into(),
            Progress::Searching { looked, places } => {
                format!("looking for it: place {} of {places}", looked + 1)
            }
            Progress::Learning => "making small moves to see how the camera sits".into(),
            Progress::Approaching { off_deg } => format!("{off_deg:.2}° from the middle"),
        });
        return;
    }
    if button(
        ui,
        "Centre and sync",
        snapshot.centre_refusal().map(Into::into),
        "find the target in the live view, bring it to the middle, then sync on it; focus first",
    ) {
        intents.push(Intent::Centre);
    }
    match view {
        CentreView::Idle | CentreView::Running(_) => {}
        CentreView::Done { picture_width_deg } => {
            ui.label(format!(
                "centred; the picture is {picture_width_deg:.1}° wide"
            ));
        }
        CentreView::Stopped => {
            ui.label("centring stopped");
        }
        CentreView::Failed(error) => {
            ui.colored_label(theme::ERROR, format!("centring: {error}"));
        }
    }
}

fn gear_play(ui: &mut egui::Ui, before: AxisOffset, intents: &mut Vec<Intent>) {
    let mut play = before;
    ui.horizontal(|ui| {
        ui.label("Gear play").on_hover_text(
            "how far each axis rocks with its servo held; used from the next Go or Sync. Leave \
             el at 0 if one end of the tube is heavier",
        );
        for (axis, deg) in [("az", &mut play.az_deg), ("el", &mut play.el_deg)] {
            ui.label(axis);
            ui.add(
                egui::DragValue::new(deg)
                    .range(0.0..=MAX_GEAR_PLAY_DEG)
                    .speed(0.005)
                    .fixed_decimals(2)
                    .suffix("°"),
            );
        }
    });
    if play != before {
        intents.push(Intent::SetGearPlay(play));
    }
}

/// The gear play as stored: `<az> <el>`, in degrees.
pub(super) fn gear_play_text(play: AxisOffset) -> String {
    format!("{} {}", play.az_deg, play.el_deg)
}

/// Reads [`gear_play_text`]: each value within its range, and none at all from anything else.
pub(super) fn parse_gear_play(text: &str) -> AxisOffset {
    let values: Option<Vec<f64>> = text
        .split_whitespace()
        .map(|word| word.parse().ok().filter(|deg: &f64| deg.is_finite()))
        .collect();
    match values.as_deref() {
        Some(&[az_deg, el_deg]) => AxisOffset {
            az_deg: az_deg.clamp(0.0, MAX_GEAR_PLAY_DEG),
            el_deg: el_deg.clamp(0.0, MAX_GEAR_PLAY_DEG),
        },
        _ => AxisOffset::default(),
    }
}

fn targets(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    star_filter: &mut String,
    intents: &mut Vec<Intent>,
) {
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
                    ui.label(RichText::new("out of reach").weak());
                }
                if button(
                    ui,
                    "Go",
                    go_blocked(snapshot, row),
                    "go to it and follow it until it leaves the telescope's reach or you Stop",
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
        ui.label(RichText::new("no named stars in reach").weak());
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
    let height = ui.available_height() - theme::GAP;
    let scroll = egui::ScrollArea::vertical().auto_shrink([false, true]);
    scroll.max_height(height).show(ui, |ui| {
        let grid = egui::Grid::new("pointing-stars")
            .num_columns(5)
            .striped(true);
        grid.show(ui, |ui| {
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
                    "go to it and follow it until it leaves the telescope's reach or you Stop",
                ) {
                    intents.push(Intent::GoToTarget(row.target));
                }
                ui.end_row();
            }
        });
    });
}

/// Draws a button, greyed with `blocked` as its hover when that is set, else with `hover`;
/// returns whether it was clicked.
fn button(ui: &mut egui::Ui, text: &str, blocked: Option<String>, hover: &str) -> bool {
    let response = widgets::button(ui, egui::Button::new(text), blocked.as_deref());
    // A greyed button shows no enabled hover.
    response.on_hover_text(hover).clicked()
}

/// Why `command` may not be sent now, if so.
fn blocked(snapshot: &Snapshot, command: Motion) -> Option<String> {
    let refusal = snapshot.interlocks().refusal(command);
    refusal.map(|refusal| refusal.text().into())
}

/// "no GPS fix" when the latest telemetry has no fix (or there is none): Orient and Go need
/// the location.
fn no_fix(snapshot: &Snapshot) -> Option<String> {
    let fix = snapshot.telemetry.as_ref().is_some_and(|t| t.gps.is_some());
    (!fix).then(|| "no GPS fix".into())
}

pub(super) fn orient_blocked(snapshot: &Snapshot) -> Option<String> {
    blocked(snapshot, Motion::Start).or_else(|| no_fix(snapshot))
}

pub(super) fn go_blocked(snapshot: &Snapshot, row: &TargetRow) -> Option<String> {
    blocked(snapshot, Motion::Start).or_else(|| match &snapshot.pointing.orientation {
        OrientationView::Oriented { .. } if row.reachable => no_fix(snapshot),
        OrientationView::Oriented { .. } => Some("out of the telescope's reach".into()),
        OrientationView::NotOriented {
            reason: Some(reason),
        } => Some(format!("not oriented: {reason}")),
        _ => Some("not oriented — Orient first".into()),
    })
}

pub(super) fn sync_blocked(snapshot: &Snapshot) -> Option<String> {
    if let Some(reason) = blocked(snapshot, Motion::Move) {
        return Some(reason);
    }
    if snapshot.pointing.tracking.is_none() {
        return Some("not following a target".into());
    }
    let tracking = snapshot
        .track
        .as_ref()
        .is_some_and(|t| t.phase == TrackPhase::Tracking);
    if !tracking {
        return Some("the track is not running yet".into());
    }
    let landing = snapshot.pointing.landing;
    landing.then(|| "still settling on the target".into())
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
