//! The Telemetry/System page, read-only: every field of the latest telemetry and the
//! session's counters. Values are dimmed, and "—", when the link is not live.

use super::{fault_text, live, mode_name, value};
use crate::controller::Snapshot;
use eframe::egui::{self, RichText};
use starfinder_proto::AxisState;

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot) {
    let live = live(snapshot);
    if !live && snapshot.telemetry.is_some() {
        ui.label(RichText::new("last telemetry before the link went down").weak());
    }
    let t = snapshot.telemetry.as_ref();
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.columns(3, |columns| {
            section(
                &mut columns[0],
                "Telescope",
                "telemetry-state",
                live,
                |row| {
                    row("mode", t.map_or("—", |t| mode_name(t.mode())).into());
                    row("fault", t.map_or("—".into(), fault_text));
                    row(
                        "horizon limited",
                        t.map_or("—".into(), |t| yes_no(t.horizon_limited)),
                    );
                    for (name, axis) in [
                        ("az", t.and_then(|t| t.az.as_ref())),
                        ("el", t.and_then(|t| t.el.as_ref())),
                        ("focus", t.and_then(|t| t.focus.as_ref())),
                    ] {
                        axis_rows(row, name, axis);
                    }
                },
            );
            let ui = &mut columns[1];
            section(ui, "Trajectory", "telemetry-trajectory", live, |row| {
                let tr = t.and_then(|t| t.trajectory.as_ref());
                row(
                    "trajectory id",
                    tr.map_or("—".into(), |tr| tr.trajectory_id.to_string()),
                );
                row(
                    "trajectory buffered",
                    tr.map_or("—".into(), |tr| tr.points_buffered.to_string()),
                );
                row(
                    "trajectory index",
                    tr.map_or("—".into(), |tr| tr.index.to_string()),
                );
                row(
                    "trajectory time to end",
                    tr.map_or("—".into(), |tr| {
                        format!("{:.2} s", tr.time_to_end_us as f64 / 1e6)
                    }),
                );
            });
            ui.add_space(8.0);
            section(ui, "GPS", "telemetry-gps", live, |row| {
                // Telemetry without a fix says so; no telemetry at all says nothing.
                let gps = t.map(|t| t.gps.as_ref());
                // "no fix" once, on the first row.
                let field =
                    |absent: &str, f: &dyn Fn(&starfinder_proto::GpsFix) -> String| match gps {
                        None | Some(None) => absent.to_string(),
                        Some(Some(gps)) => f(gps),
                    };
                let no_fix = if gps == Some(None) { "no fix" } else { "—" };
                row(
                    "GPS latitude",
                    field(no_fix, &|g| format!("{:.5}°", g.lat_deg)),
                );
                row(
                    "GPS longitude",
                    field("—", &|g| format!("{:.5}°", g.lon_deg)),
                );
                row("GPS altitude", field("—", &|g| format!("{:.1} m", g.alt_m)));
                row(
                    "GPS fix age",
                    field("—", &|g| format!("{:.1} s", g.age_us as f64 / 1e6)),
                );
            });
            ui.add_space(8.0);
            section(ui, "IMU", "telemetry-imu", live, |row| {
                let imu = t.and_then(|t| t.imu.as_ref());
                row(
                    "IMU elevation",
                    imu.map_or("—".into(), |i| format!("{:.2}°", i.tube_elevation_deg)),
                );
                row(
                    "IMU plausible",
                    imu.map_or("—".into(), |i| yes_no(i.plausible)),
                );
            });
            let ui = &mut columns[2];
            section(ui, "System", "telemetry-system", live, |row| {
                let system = t.and_then(|t| t.system.as_ref());
                row(
                    "firmware",
                    system.map_or("—".into(), |s| s.firmware_version.clone()),
                );
                row(
                    "free heap",
                    system.map_or("—".into(), |s| format!("{} kB", s.free_heap_bytes / 1024)),
                );
            });
            ui.add_space(8.0);
            // The counters are the app's own, live whatever the link does.
            section(ui, "Session counters", "telemetry-counters", true, |row| {
                let c = &snapshot.counters;
                row("telemetry count", c.telemetry_count.to_string());
                row("decode errors", c.decode_errors.to_string());
                row("receive errors", c.receive_errors.to_string());
                row("out of order", c.out_of_order.to_string());
                row("clock resets", c.clock_resets.to_string());
            });
        });
    });
}

type Row<'a> = &'a mut dyn FnMut(&str, String);

fn section(ui: &mut egui::Ui, title: &str, id: &str, live: bool, fill: impl FnOnce(Row<'_>)) {
    ui.strong(title);
    egui::Grid::new(id)
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            fill(&mut |name: &str, text: String| {
                ui.label(name);
                ui.label(value(text, live));
                ui.end_row();
            });
        });
}

fn axis_rows(row: Row<'_>, name: &str, axis: Option<&AxisState>) {
    let dash = || "—".to_string();
    row(
        &format!("{name} angle"),
        axis.map_or_else(dash, |a| format!("{:.3}°", a.angle_deg)),
    );
    row(
        &format!("{name} setpoint"),
        axis.map_or_else(dash, |a| {
            a.setpoint_deg.map_or("none".into(), |s| format!("{s:.3}°"))
        }),
    );
    row(
        &format!("{name} pulse"),
        axis.map_or_else(dash, |a| {
            a.output_pulse_us
                .map_or("stopped".into(), |p| format!("{p} µs"))
        }),
    );
    row(
        &format!("{name} feedback"),
        axis.map_or_else(dash, |a| if a.feedback_ok { "ok" } else { "LOST" }.into()),
    );
    row(
        &format!("{name} limits"),
        axis.map_or_else(dash, |a| match (a.limit_low, a.limit_high) {
            (false, false) => "clear".into(),
            (true, false) => "LOW".into(),
            (false, true) => "HIGH".into(),
            (true, true) => "LOW + HIGH".into(),
        }),
    );
}

fn yes_no(b: bool) -> String {
    if b { "yes" } else { "no" }.into()
}
