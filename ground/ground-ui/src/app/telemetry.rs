//! The Telemetry/System page, read-only: every field of the latest telemetry and the
//! session's counters. Values are dimmed, and "—", when the link is not live.

use super::{fault_text, live, mode_name, value};
use crate::controller::Snapshot;
use eframe::egui::{self, RichText};
use starfinder_proto::system_state::ConfigSource;
use starfinder_proto::{AxisState, CameraState, LinkStats, SystemState, Vec3, camera_state};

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
                    row(
                        "fault",
                        t.map_or("—".into(), |t| {
                            if t.fault.is_some() {
                                fault_text(t)
                            } else {
                                "none".into()
                            }
                        }),
                    );
                    row(
                        "uptime",
                        t.map_or("—".into(), |t| uptime_text(t.telescope_time_us)),
                    );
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
                row(
                    "GPS status",
                    match gps {
                        None => "—",
                        Some(None) => "no fix",
                        Some(Some(_)) => "fix",
                    }
                    .into(),
                );
                let field = |f: &dyn Fn(&starfinder_proto::GpsFix) -> String| {
                    gps.flatten().map_or("—".to_string(), f)
                };
                row("GPS latitude", field(&|g| format!("{:.5}°", g.lat_deg)));
                row("GPS longitude", field(&|g| format!("{:.5}°", g.lon_deg)));
                row("GPS altitude", field(&|g| format!("{:.1} m", g.alt_m)));
                row("GPS UTC", field(&|g| utc_text(g.utc_unix_ms)));
                row(
                    "GPS fix age",
                    field(&|g| format!("{:.1} s", g.age_us as f64 / 1e6)),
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
                row(
                    "IMU mag µT",
                    imu.and_then(|i| i.mag_ut.as_ref()).map_or("—".into(), vec3),
                );
                row(
                    "IMU accel g",
                    imu.and_then(|i| i.accel_g.as_ref())
                        .map_or("—".into(), vec3),
                );
            });
            ui.add_space(8.0);
            section(ui, "Camera", "telemetry-camera", live, |row| {
                let camera = t.and_then(|t| t.camera.as_ref());
                let text = |f: &dyn Fn(&CameraState) -> String| camera.map_or("—".to_string(), f);
                row("camera", text(&|c| camera_state_name(c.state()).into()));
                row("camera settings", text(&camera_settings));
                row("frames sent", text(&|c| c.frames_sent.to_string()));
                row("frames dropped", text(&|c| c.frames_dropped.to_string()));
                row("photos failed", text(&|c| c.photos_failed.to_string()));
            });
            let ui = &mut columns[2];
            section(ui, "System", "telemetry-system", live, |row| {
                let s = t.and_then(|t| t.system.as_ref());
                let text = |f: &dyn Fn(&SystemState) -> String| s.map_or("—".to_string(), f);
                row("firmware", text(&|s| s.firmware_version.clone()));
                row(
                    "free heap",
                    text(&|s| format!("{} kB", s.free_heap_bytes / 1024)),
                );
                row(
                    "config source",
                    text(&|s| {
                        match s.config_source() {
                            ConfigSource::Unspecified => "—",
                            ConfigSource::Stored => "stored",
                            ConfigSource::Defaults => "defaults",
                        }
                        .into()
                    }),
                );
                row("config unsaved", text(&|s| yes_no(s.config_unsaved)));
                row(
                    "log lines dropped",
                    text(&|s| s.log_lines_dropped.to_string()),
                );
                row("OTA confirmed", text(&|s| yes_no(s.ota_confirmed)));
                row("tick overruns", text(&|s| s.tick_overruns.to_string()));
                let link = |f: &dyn Fn(&LinkStats) -> String| {
                    s.and_then(|s| s.link.as_ref()).map_or("—".to_string(), f)
                };
                row("link reconnects", link(&|l| l.reconnects.to_string()));
                row("link bytes in", link(&|l| l.bytes_in.to_string()));
                row("link bytes out", link(&|l| l.bytes_out.to_string()));
                row("link UDP drops", link(&|l| l.udp_drops.to_string()));
            });
            ui.add_space(8.0);
            section(ui, "Time sync", "telemetry-sync", live, |row| {
                let sync = snapshot.time_sync.as_ref();
                row(
                    "sync uncertainty",
                    sync.map_or("—".into(), |s| {
                        format!("±{:.1} ms", s.rtt.as_secs_f64() * 1e3 / 2.0)
                    }),
                );
                row(
                    "sync rtt",
                    sync.map_or("—".into(), |s| {
                        format!("{:.1} ms", s.rtt.as_secs_f64() * 1e3)
                    }),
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
                row("telemetry lagged", c.telemetry_lagged.to_string());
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
        &format!("{name} epoch"),
        axis.map_or_else(dash, |a| a.epoch.to_string()),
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

fn vec3(v: &Vec3) -> String {
    format!("{:.2}, {:.2}, {:.2}", v.x, v.y, v.z)
}

/// Telescope time since boot, as h:mm:ss.
fn uptime_text(us: u64) -> String {
    let secs = us / 1_000_000;
    format!("{}:{:02}:{:02}", secs / 3600, secs / 60 % 60, secs % 60)
}

/// A UTC time of day and date from Unix milliseconds.
fn utc_text(unix_ms: i64) -> String {
    let secs = unix_ms.div_euclid(1000);
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    // Civil date from days since 1970-01-01 (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}",
        rem / 3600,
        rem / 60 % 60,
        rem % 60
    )
}

fn camera_state_name(state: camera_state::State) -> &'static str {
    match state {
        camera_state::State::Unspecified => "—",
        camera_state::State::Idle => "idle",
        camera_state::State::LiveView => "live view",
        camera_state::State::Capturing => "taking a photo",
    }
}

fn camera_settings(camera: &CameraState) -> String {
    if camera.auto_exposure {
        return "auto".into();
    }
    let ms = f64::from(camera.exposure_us) / 1e3;
    format!("{ms:.2} ms ×{:.1}", camera.gain)
}
