//! The az/el plots. x is seconds relative to the newest sample; a NaN y is a gap.

use super::theme;
use crate::controller::{AxisSeries, PlotSeries};
use eframe::egui::{self, Color32};
use egui_plot::{AxisHints, Corner, Legend, Line, Plot, PlotUi};

const PATH: Color32 = theme::BLUE;
const SETPOINT: Color32 = theme::ACCENT;
const MEASURED: Color32 = theme::TEXT;

/// Path (if `with_path`), setpoint and measured angle of one axis, and the angle now if given.
pub(super) fn axis(
    ui: &mut egui::Ui,
    id: &str,
    title: &str,
    angle: Option<egui::RichText>,
    series: &AxisSeries,
    height: f32,
    with_path: bool,
) {
    let now = |ui: &mut egui::Ui| {
        if let Some(angle) = angle {
            ui.label(angle.size(20.0));
        }
    };
    theme::card_with(ui, title, now, |ui| {
        plot(id, height).y_axis_label("°").show(ui, |plot| {
            if with_path {
                lines(plot, "path", &series.path, PATH);
            }
            lines(plot, "setpoint", &series.setpoint, SETPOINT);
            lines(plot, "measured", &series.measured, MEASURED);
        });
    });
}

/// Measured − path, az and el.
pub(super) fn error(ui: &mut egui::Ui, id: &str, series: &PlotSeries, height: f32) {
    theme::card(ui, "Error (measured − path)", |ui| {
        plot(id, height).y_axis_label("°").show(ui, |plot| {
            lines(plot, "az error", &series.az.error, PATH);
            lines(plot, "el error", &series.el.error, SETPOINT);
        });
    });
}

/// At the old end of the plot, clear of the newest samples.
fn legend() -> Legend {
    Legend::default()
        .position(Corner::LeftTop)
        .text_style(egui::TextStyle::Small)
}

fn plot(id: &str, height: f32) -> Plot<'static> {
    Plot::new(id)
        .height(height)
        .legend(legend())
        .custom_x_axes(vec![
            AxisHints::new_x().label("s").label_spacing(35.0..=60.0),
        ])
        .grid_color(theme::LINE)
        .include_x(0.0)
        .link_axis(
            egui::Id::unique(("plots-x", id.split('-').next())),
            [true, false],
        )
        .link_cursor(
            egui::Id::unique(("plots-cursor", id.split('-').next())),
            [true, false],
        )
}

/// One line per run of finite points: egui_plot does not break a line at NaN (epaint
/// refuses NaN positions), so a gap is drawn as two lines with one name.
fn lines(plot: &mut PlotUi, name: &str, points: &[[f64; 2]], color: Color32) {
    for run in points
        .split(|[x, y]| !(x.is_finite() && y.is_finite()))
        .filter(|run| !run.is_empty())
    {
        plot.line(Line::new(name, run.to_vec()).color(color).width(1.8));
    }
}
