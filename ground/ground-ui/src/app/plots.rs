//! The az/el plots. x is seconds relative to the newest sample; a NaN y is a gap.

use crate::controller::{AxisSeries, PlotSeries};
use eframe::egui::{self, Color32};
use egui_plot::{Legend, Line, Plot, PlotUi};

const PATH: Color32 = Color32::from_rgb(120, 180, 255);
const SETPOINT: Color32 = Color32::from_rgb(255, 190, 60);
const MEASURED: Color32 = Color32::from_rgb(110, 220, 110);

/// Path (if `with_path`), setpoint and measured angle of one axis.
pub(super) fn axis(
    ui: &mut egui::Ui,
    id: &str,
    title: &str,
    series: &AxisSeries,
    height: f32,
    with_path: bool,
) {
    ui.label(title);
    plot(id, height).y_axis_label("°").show(ui, |plot| {
        if with_path {
            lines(plot, "path", &series.path, PATH);
        }
        lines(plot, "setpoint", &series.setpoint, SETPOINT);
        lines(plot, "measured", &series.measured, MEASURED);
    });
}

/// Measured − path, az and el.
pub(super) fn error(ui: &mut egui::Ui, id: &str, series: &PlotSeries, height: f32) {
    ui.label("Error (measured − path)");
    plot(id, height).y_axis_label("°").show(ui, |plot| {
        lines(plot, "az error", &series.az.error, PATH);
        lines(plot, "el error", &series.el.error, SETPOINT);
    });
}

fn plot(id: &str, height: f32) -> Plot<'static> {
    Plot::new(id)
        .height(height)
        .legend(Legend::default())
        .x_axis_label("s")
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
        plot.line(Line::new(name, run.to_vec()).color(color));
    }
}
