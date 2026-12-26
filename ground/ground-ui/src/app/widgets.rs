//! What several pages draw the same way.

use eframe::egui::{self, Color32};
use starfinder_proto::AxisState;

/// Errors and rejections.
pub(super) const ERROR: Color32 = Color32::from_rgb(255, 120, 80);

/// A button, greyed with `blocked` as its hover when that is set.
pub(super) fn button(
    ui: &mut egui::Ui,
    button: egui::Button,
    blocked: Option<&str>,
) -> egui::Response {
    let response = ui.add_enabled(blocked.is_none(), button);
    match blocked {
        Some(reason) => response.on_disabled_hover_text(reason),
        None => response,
    }
}

pub(super) fn yes_no(b: bool) -> String {
    if b { "yes" } else { "no" }.into()
}

/// Which of the axis's limit switches are pressed.
pub(super) fn limits_text(axis: &AxisState) -> String {
    match (axis.limit_low, axis.limit_high) {
        (false, false) => "clear".into(),
        (true, false) => "LOW".into(),
        (false, true) => "HIGH".into(),
        (true, true) => "LOW + HIGH".into(),
    }
}
