//! The Camera page: live view, exposure and gain, and taking photos.

use super::theme::{self, ERROR};
use crate::controller::{
    AutofocusView, ConnectionView, DecodedImage, Intent, PhotoStatus, Snapshot,
};
use eframe::egui::{self, RichText, TextureHandle, TextureOptions};
use ground_core::camera::CameraSettings;
use starfinder_proto::Mode;
use std::sync::Arc;

/// A picture and its texture, uploaded once.
pub(super) struct Shown {
    image: Arc<DecodedImage>,
    texture: TextureHandle,
}

/// The page's own state.
#[derive(Default)]
pub struct CameraPage {
    /// The folder for photos as typed; remembered between runs.
    pub dir: String,
    /// Exposure and gain as set here; remembered between runs.
    pub settings: CameraSettings,
    pub(super) frame: Option<Shown>,
    pub(super) photo: Option<Shown>,
}

/// Largest size the last photo is drawn at.
const PHOTO_SIZE: egui::Vec2 = egui::vec2(400.0, 300.0);
/// Largest size live view is drawn at: one screen point per pixel.
const LIVE_VIEW_SIZE: egui::Vec2 = egui::vec2(640.0, 480.0);

impl CameraPage {
    /// The page as remembered from an earlier run; what is missing or unreadable is default.
    pub fn restore(dir: Option<String>, settings: Option<String>) -> Self {
        CameraPage {
            dir: dir.unwrap_or_default(),
            settings: settings
                .and_then(|text| parse_settings(&text))
                .unwrap_or_default(),
            ..Default::default()
        }
    }

    /// The settings as stored: `auto|manual <exposure µs> <gain>`.
    pub fn settings_text(&self) -> String {
        let CameraSettings {
            auto_exposure,
            exposure_us,
            gain,
        } = self.settings;
        let mode = if auto_exposure { "auto" } else { "manual" };
        format!("{mode} {exposure_us} {gain}")
    }
}

fn parse_settings(text: &str) -> Option<CameraSettings> {
    let mut words = text.split_whitespace();
    let auto_exposure = match words.next()? {
        "auto" => true,
        "manual" => false,
        _ => return None,
    };
    Some(CameraSettings {
        auto_exposure,
        exposure_us: words.next()?.parse().ok()?,
        gain: words.next()?.parse().ok().filter(|gain| *gain >= 1.0)?,
    })
}

/// Draws `image` no larger than `max`, uploading it when it is not the one in `shown`.
fn picture(
    ui: &mut egui::Ui,
    shown: &mut Option<Shown>,
    image: &Arc<DecodedImage>,
    name: &str,
    max: egui::Vec2,
) {
    if !shown.as_ref().is_some_and(|s| Arc::ptr_eq(&s.image, image)) {
        let pixels = egui::ColorImage::from_rgb(image.size, &image.rgb);
        match shown {
            Some(shown) => {
                shown.texture.set(pixels, TextureOptions::LINEAR);
                shown.image = image.clone();
            }
            None => {
                *shown = Some(Shown {
                    image: image.clone(),
                    texture: ui.ctx().load_texture(name, pixels, TextureOptions::LINEAR),
                });
            }
        }
    }
    if let Some(shown) = shown {
        ui.add(egui::Image::new(&shown.texture).max_size(max));
    }
}

fn connected(snapshot: &Snapshot) -> bool {
    matches!(snapshot.connection, ConnectionView::Connected { .. })
}

/// Why Take photo cannot be pressed, if it cannot.
fn photo_blocked(snapshot: &Snapshot) -> Option<&'static str> {
    let updating = snapshot
        .telemetry
        .as_ref()
        .is_some_and(|t| t.mode() == Mode::Updating);
    if !connected(snapshot) {
        Some("not connected")
    } else if updating {
        Some("the telescope is updating")
    } else if snapshot.camera.photo == PhotoStatus::Taking {
        Some("taking a photo…")
    } else if snapshot.autofocus_running() {
        Some("autofocus is running")
    } else if snapshot.centring() {
        Some("centring is running")
    } else if snapshot.camera.dir.is_none() {
        Some("choose a folder to save in")
    } else {
        None
    }
}

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut CameraPage) -> Vec<Intent> {
    egui::ScrollArea::vertical()
        .show(ui, |ui| page(ui, snapshot, state))
        .inner
}

/// The narrowest page that has room for the controls beside the picture.
const SIDE_BY_SIDE_WIDTH: f32 = 1120.0;

fn page(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut CameraPage) -> Vec<Intent> {
    let mut intents = Vec::new();
    let out = &mut intents;
    if ui.available_width() >= SIDE_BY_SIDE_WIDTH {
        ui.columns(2, |columns| {
            theme::card(&mut columns[0], "Picture", |ui| {
                live_view(ui, snapshot, state, out);
            });
            let ui = &mut columns[1];
            theme::card(ui, "Settings", |ui| settings(ui, snapshot, state, out));
            theme::card(ui, "Photos", |ui| photos(ui, snapshot, state, out));
        });
    } else {
        theme::card(ui, "Picture", |ui| live_view(ui, snapshot, state, out));
        theme::card(ui, "Settings", |ui| settings(ui, snapshot, state, out));
        theme::card(ui, "Photos", |ui| photos(ui, snapshot, state, out));
    }
    intents
}

fn live_view(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut CameraPage,
    intents: &mut Vec<Intent>,
) {
    let camera = &snapshot.camera;
    match &camera.latest_frame {
        Some(frame) => picture(ui, &mut state.frame, frame, "live_view", LIVE_VIEW_SIZE),
        None => {
            state.frame = None;
            ui.weak(if camera.live_view_on {
                "waiting for live view…"
            } else {
                "live view is off"
            });
        }
    }
    ui.horizontal(|ui| {
        let mut on = camera.live_view_on;
        if ui
            .add_enabled(
                connected(snapshot),
                egui::Checkbox::new(&mut on, "Live view"),
            )
            .changed()
        {
            intents.push(Intent::CameraLiveView(on));
        }
        let stats = camera.stats;
        let counts = format!("shown {}  dropped {}", stats.shown, stats.dropped);
        ui.label(RichText::new(counts).monospace());
    });
    autofocus(ui, snapshot, intents);
}

fn settings(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut CameraPage,
    intents: &mut Vec<Intent>,
) {
    let before = state.settings;
    settings_rows(ui, snapshot, &mut state.settings);
    if state.settings != before {
        intents.push(Intent::CameraSettings(state.settings));
    }
    if let Some(error) = &snapshot.camera.error {
        ui.colored_label(ERROR, error);
    }
}

fn photos(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut CameraPage,
    intents: &mut Vec<Intent>,
) {
    let camera = &snapshot.camera;
    ui.horizontal(|ui| {
        let label = ui.label("Save to");
        let edit = egui::TextEdit::singleline(&mut state.dir)
            .desired_width((ui.available_width() - 20.0).min(520.0))
            .hint_text("folder for photos");
        if ui.add(edit).labelled_by(label.id).changed() {
            intents.push(Intent::CameraDir(state.dir.trim().into()));
        }
    });
    let blocked = photo_blocked(snapshot);
    ui.horizontal(|ui| {
        let button = ui.add_enabled(blocked.is_none(), egui::Button::new("Take photo"));
        if button.clicked() {
            intents.push(Intent::CameraTakePhoto);
        }
        if let Some(why) = blocked {
            ui.weak(why);
        }
    });
    match &camera.photo {
        PhotoStatus::Idle | PhotoStatus::Taking => {}
        PhotoStatus::Saved(path) => {
            ui.label(format!("Saved {}", path.display()));
        }
        PhotoStatus::Failed(error) => {
            ui.colored_label(ERROR, format!("Photo failed: {error}"));
        }
    }
    if let Some(photo) = &camera.last_photo {
        picture(ui, &mut state.photo, photo, "last_photo", PHOTO_SIZE);
    }
}

/// The Autofocus button, or Cancel while it runs, and how the run is going or ended.
fn autofocus(ui: &mut egui::Ui, snapshot: &Snapshot, intents: &mut Vec<Intent>) {
    ui.horizontal(|ui| {
        if let AutofocusView::Running(progress) = &snapshot.focus.autofocus {
            if ui.button("Cancel autofocus").clicked() {
                intents.push(Intent::AutofocusCancel);
            }
            let mut text = format!("focusing: {} angles measured", progress.measured);
            if let Some(best) = progress.best_deg {
                text += &format!(", sharpest at {best:.1}°");
            }
            ui.label(text);
            return;
        }
        let refusal = snapshot.autofocus_refusal();
        let button = ui
            .add_enabled(refusal.is_none(), egui::Button::new("Autofocus"))
            .on_hover_text("Follow the target first: it must stay in the picture for a minute.");
        if button.clicked() {
            intents.push(Intent::Autofocus);
        }
        if let Some(why) = refusal {
            ui.weak(why);
        }
        match &snapshot.focus.autofocus {
            AutofocusView::Idle | AutofocusView::Running(_) => {}
            AutofocusView::Done { angle_deg } => {
                ui.label(format!("in focus at {angle_deg:.1}°"));
            }
            AutofocusView::Stopped => {
                ui.label("autofocus stopped");
            }
            AutofocusView::Failed(error) => {
                ui.colored_label(ERROR, format!("autofocus: {error}"));
            }
        }
    });
}

/// Auto, and the manual sliders: enabled in manual, once the sensor's range is known.
fn settings_rows(ui: &mut egui::Ui, snapshot: &Snapshot, settings: &mut CameraSettings) {
    ui.checkbox(&mut settings.auto_exposure, "Auto exposure");
    let Some(limits) = snapshot.camera.limits else {
        ui.weak("exposure and gain: waiting for the telescope");
        return;
    };
    ui.add_enabled_ui(!settings.auto_exposure, |ui| {
        ui.spacing_mut().slider_width = 320.0;
        // Edits only: a remembered value outside this sensor's range is clamped by the
        // telescope, not changed here by drawing it.
        let exposure = limits.exposure_min_us..=limits.exposure_max_us;
        ui.add(
            egui::Slider::new(&mut settings.exposure_us, exposure)
                .logarithmic(true)
                .clamping(egui::SliderClamping::Edits)
                .custom_formatter(|us, _| format!("{:.2} ms", us / 1000.0))
                .custom_parser(|text| {
                    let ms: f64 = text.trim().trim_end_matches("ms").trim().parse().ok()?;
                    Some(ms * 1000.0)
                })
                .text("Exposure"),
        );
        ui.add(
            egui::Slider::new(&mut settings.gain, 1.0..=limits.gain_max)
                .clamping(egui::SliderClamping::Edits)
                .custom_formatter(|gain, _| format!("×{gain:.1}"))
                .custom_parser(|text| text.trim().trim_start_matches('×').parse().ok())
                .text("Gain"),
        );
    });
}
