//! The Overview page, read-only: telescope status on the left, small az/el plots in the
//! centre, the track and the recent log on the right.

use super::{fault_text, live, log_line, mode_name, plots, track_grid, value};
use crate::controller::{Intent, Snapshot};
use eframe::egui::{self, RichText};
use starfinder_proto::AxisState;

/// How many log lines the page shows.
const RECENT_LOG: usize = 15;

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot) -> Vec<Intent> {
    ui.columns(3, |columns| {
        status(&mut columns[0], snapshot);
        let ui = &mut columns[1];
        let height = ((ui.available_height() - 60.0) / 2.0).clamp(80.0, 260.0);
        plots::axis(ui, "overview-az", "Az", &snapshot.series.az, height, false);
        plots::axis(ui, "overview-el", "El", &snapshot.series.el, height, false);
        let ui = &mut columns[2];
        ui.strong("Track");
        track_grid(ui, "overview-track", snapshot);
        ui.separator();
        ui.strong("Recent log");
        for entry in snapshot.log.iter().rev().take(RECENT_LOG) {
            log_line(ui, entry);
        }
    });
    Vec::new()
}

fn status(ui: &mut egui::Ui, snapshot: &Snapshot) {
    let live = live(snapshot);
    ui.strong("Status");
    if !live && snapshot.telemetry.is_some() {
        ui.label(RichText::new("last telemetry before the link went down").weak());
    }
    let t = snapshot.telemetry.as_ref();
    egui::Grid::new("overview-status")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            let mut row = |name: &str, text: String| {
                ui.label(name);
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

fn limits_text(axis: &AxisState) -> String {
    match (axis.limit_low, axis.limit_high) {
        (false, false) => "clear".into(),
        (true, false) => "LOW".into(),
        (false, true) => "HIGH".into(),
        (true, true) => "LOW + HIGH".into(),
    }
}

fn yes_no(b: bool) -> String {
    if b { "yes" } else { "no" }.into()
}
