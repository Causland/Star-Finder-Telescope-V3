//! The Firmware page: pick an image file, check what it is, and send it to the telescope.
//! Update is enabled only in Hold with an image loaded.

use super::{live, value};
use crate::controller::{ConnectionView, FirmwareView, Intent, Snapshot};
use eframe::egui::{self, RichText};
use ground_core::ota::{OtaError, OtaProgress};
use starfinder_proto::{Mode, OtaFailure};
use std::path::PathBuf;

#[derive(Clone, Debug, Default)]
pub struct FirmwareState {
    /// The image path as typed; remembered between runs.
    pub path: String,
}

/// The text shown for a failed update.
pub fn error_text(error: &OtaError) -> String {
    match error {
        OtaError::NotInHold => "the telescope must be in Hold to update".into(),
        OtaError::Refused(reason) => format!("the telescope refused the update ({reason:?})"),
        OtaError::Connect(text) => format!("cannot open the OTA connection: {text}"),
        OtaError::Send(text) => format!("sending the image failed: {text}"),
        OtaError::Telescope(OtaFailure::Hash) => "hash mismatch (telescope back in Hold)".into(),
        OtaError::Telescope(OtaFailure::Timeout) => {
            "the telescope got no data in time (back in Hold)".into()
        }
        OtaError::Telescope(OtaFailure::TooLong) => {
            "more bytes arrived than announced (telescope back in Hold)".into()
        }
        OtaError::Telescope(reason) => format!("{reason:?} failed on the telescope (back in Hold)"),
        OtaError::Timeout => "the telescope reported no outcome in time".into(),
        OtaError::RolledBack { running } => {
            format!("rolled back: telescope still runs {running}")
        }
        OtaError::Session(error) => error.to_string(),
    }
}

fn kib(bytes: usize) -> String {
    format!("{:.0} KiB", bytes as f64 / 1024.0)
}

/// Whether Update may be pressed.
fn can_update(snapshot: &Snapshot) -> bool {
    let hold = snapshot
        .telemetry
        .as_ref()
        .is_some_and(|t| t.mode() == Mode::Hold);
    snapshot.firmware.image.is_some()
        && matches!(snapshot.connection, ConnectionView::Connected { .. })
        && hold
        && !snapshot.firmware.updating()
}

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut FirmwareState) -> Vec<Intent> {
    let mut intents = Vec::new();
    let live = live(snapshot);
    let system = snapshot.telemetry.as_ref().and_then(|t| t.system.as_ref());
    egui::Grid::new("firmware_running")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label("Running");
            ui.label(value(
                system.map_or("—", |s| s.firmware_version.as_str()),
                live,
            ));
            ui.end_row();
            ui.label("OTA confirmed");
            ui.label(value(
                system.map_or("—", |s| if s.ota_confirmed { "yes" } else { "no" }),
                live,
            ));
            ui.end_row();
        });
    ui.add_space(8.0);

    let firmware = &snapshot.firmware;
    ui.horizontal(|ui| {
        ui.label("Image");
        let edit = ui.add(
            egui::TextEdit::singleline(&mut state.path)
                .desired_width(520.0)
                .hint_text("path to telescope.bin"),
        );
        let entered = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        if (ui.button("Reload").clicked() || entered) && !state.path.trim().is_empty() {
            intents.push(Intent::FirmwareLoad(PathBuf::from(state.path.trim())));
        }
    });
    image_rows(ui, firmware);
    ui.add_space(8.0);

    if ui
        .add_enabled(can_update(snapshot), egui::Button::new("Update"))
        .clicked()
    {
        intents.push(Intent::FirmwareUpdate);
    }
    ui.add_space(8.0);
    progress_rows(ui, firmware);
    intents
}

fn image_rows(ui: &mut egui::Ui, firmware: &FirmwareView) {
    if let Some(error) = &firmware.load_error {
        ui.colored_label(egui::Color32::from_rgb(255, 120, 80), error);
    }
    if let Some(image) = &firmware.image {
        let sha = &image.sha256_hex[..image.sha256_hex.len().min(8)];
        ui.label(
            RichText::new(format!(
                "{} · {} · {} bytes · sha256 {sha}…",
                image.project, image.version, image.size
            ))
            .monospace(),
        );
    }
}

fn progress_rows(ui: &mut egui::Ui, firmware: &FirmwareView) {
    match &firmware.progress {
        None => {}
        Some(OtaProgress::Sending { sent, total }) => {
            let fraction = if *total == 0 {
                0.0
            } else {
                *sent as f32 / *total as f32
            };
            ui.add(egui::ProgressBar::new(fraction).text(format!(
                "Sending {:.0} %  {} / {}",
                fraction * 100.0,
                kib(*sent),
                kib(*total)
            )));
        }
        Some(OtaProgress::Rebooting) => {
            ui.label("Rebooting…");
        }
        Some(OtaProgress::Done { version }) => {
            ui.label(format!("Reconnected, running {version}, confirmed"));
        }
        Some(OtaProgress::Failed(error)) => {
            ui.colored_label(
                egui::Color32::from_rgb(255, 120, 80),
                format!("Failed: {}", error_text(error)),
            );
        }
    }
}
