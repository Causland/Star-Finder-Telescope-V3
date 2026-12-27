//! The Overview page, read-only: telescope status on the left, small az/el plots in the
//! centre, the track and the recent log on the right.

use super::widgets::{limits_text, yes_no};
use super::{fault_text, live, log_line, mode_name, plots, theme, track_grid, value};
use crate::controller::{Intent, Snapshot};
use eframe::egui::{self, RichText};
use starfinder_proto::AxisState;

/// How many log lines the page shows.
const RECENT_LOG: usize = 15;

/// The narrowest page that has room for three columns.
const THREE_COLUMNS_WIDTH: f32 = 1150.0;

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot) -> Vec<Intent> {
    // The height in view: inside the scroll area it is endless.
    let height = (ui.available_height() / 2.0 - theme::CARD_HEIGHT - 10.0).clamp(80.0, 320.0);
    if ui.available_width() >= THREE_COLUMNS_WIDTH {
        ui.columns(3, |columns| {
            theme::card(&mut columns[0], "Status", |ui| status(ui, snapshot));
            angles(&mut columns[1], snapshot, height);
            track_and_log(&mut columns[2], snapshot);
        });
    } else {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.columns(2, |columns| {
                theme::card(&mut columns[0], "Status", |ui| status(ui, snapshot));
                angles(&mut columns[1], snapshot, height);
                track_and_log(&mut columns[1], snapshot);
            });
        });
    }
    Vec::new()
}

/// Each axis's plot, with its angle now in large figures.
fn angles(ui: &mut egui::Ui, snapshot: &Snapshot, height: f32) {
    let t = snapshot.telemetry.as_ref();
    let (az, el) = (t.and_then(|t| t.az.as_ref()), t.and_then(|t| t.el.as_ref()));
    let series = &snapshot.series;
    for (id, title, axis, series) in [
        ("overview-az", "Az", az, &series.az),
        ("overview-el", "El", el, &series.el),
    ] {
        let angle = axis.map(|a| value(format!("{:.3}°", a.angle_deg), live(snapshot)));
        plots::axis(ui, id, title, angle, series, height, false);
    }
}

fn track_and_log(ui: &mut egui::Ui, snapshot: &Snapshot) {
    theme::card(ui, "Track", |ui| track_grid(ui, "overview-track", snapshot));
    theme::card(ui, "Recent log", |ui| {
        for entry in snapshot.log.iter().rev().take(RECENT_LOG) {
            log_line(ui, entry);
        }
    });
}

fn status(ui: &mut egui::Ui, snapshot: &Snapshot) {
    let live = live(snapshot);
    if !live && snapshot.telemetry.is_some() {
        ui.label(RichText::new("last telemetry before the link went down").weak());
    }
    let t = snapshot.telemetry.as_ref();
    egui::Grid::new("overview-status")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            let mut row = |name: &str, text: String| {
                ui.label(theme::name(name));
                ui.label(value(text, live));
                ui.end_row();
            };
            row("mode", t.map_or("—", |t| mode_name(t.mode())).into());
            row("fault", t.map_or("—".into(), fault_text));
            row(
                "horizon limited",
                t.map_or("—".into(), |t| yes_no(t.horizon_limited)),
            );
            for (name, axis) in [
                ("az", t.and_then(|t| t.az.as_ref())),
                ("el", t.and_then(|t| t.el.as_ref())),
            ] {
                row(name, axis.map_or("—".into(), angle_text));
                row(
                    &format!("{name} feedback ok"),
                    axis.map_or("—".into(), |a| yes_no(a.feedback_ok)),
                );
            }
            row(
                "el limits",
                t.and_then(|t| t.el.as_ref())
                    .map_or("—".into(), limits_text),
            );
            row(
                "trajectory",
                t.and_then(|t| t.trajectory.as_ref())
                    .map_or("—".into(), |tr| {
                        format!(
                            "id {} · {} buffered · {:.1} s to end",
                            tr.trajectory_id,
                            tr.points_buffered,
                            tr.time_to_end_us as f64 / 1e6
                        )
                    }),
            );
            row(
                "GPS fix age",
                t.map_or("—".into(), |t| {
                    t.gps.as_ref().map_or("no fix".into(), |gps| {
                        format!("{:.1} s", gps.age_us as f64 / 1e6)
                    })
                }),
            );
            row(
                "IMU plausible",
                t.and_then(|t| t.imu.as_ref())
                    .map_or("—".into(), |imu| yes_no(imu.plausible)),
            );
            row(
                "free heap",
                t.and_then(|t| t.system.as_ref())
                    .map_or("—".into(), |s| format!("{} kB", s.free_heap_bytes / 1024)),
            );
            row(
                "telemetry count",
                snapshot.counters.telemetry_count.to_string(),
            );
        });
}

fn angle_text(axis: &AxisState) -> String {
    match axis.setpoint_deg {
        Some(setpoint) => format!("{:.3}° (set {setpoint:.3}°)", axis.angle_deg),
        None => format!("{:.3}° (no setpoint)", axis.angle_deg),
    }
}
