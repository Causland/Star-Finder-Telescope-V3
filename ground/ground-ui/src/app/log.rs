//! The Log page: the app's log and the telescope's lines, newest first, filtered by kind,
//! with a Save button.

use super::{log_color, theme};
use crate::controller::{Intent, LogKind, Snapshot, TelescopeLevel};
use crate::times::time_of_day;
use eframe::egui::{self, RichText};

#[derive(Clone, Copy, Debug, Default)]
pub struct LogState {
    /// Only entries of this kind; `None` shows all.
    pub filter: Option<LogKind>,
}

/// A filter button; the Telescope one matches a line of any level.
const KINDS: [(LogKind, &str); 5] = [
    (LogKind::Info, "Info"),
    (LogKind::Command, "Command"),
    (LogKind::Rejected, "Rejected"),
    (LogKind::Warning, "Warning"),
    (
        LogKind::Telescope {
            level: TelescopeLevel::Info,
        },
        "Telescope",
    ),
];

fn matches(filter: LogKind, kind: LogKind) -> bool {
    match (filter, kind) {
        (LogKind::Telescope { .. }, LogKind::Telescope { .. }) => true,
        _ => filter == kind,
    }
}

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut LogState) -> Vec<Intent> {
    let mut intents = Vec::new();
    ui.horizontal(|ui| {
        ui.label("show");
        if ui.selectable_label(state.filter.is_none(), "All").clicked() {
            state.filter = None;
        }
        for (kind, name) in KINDS {
            let text = RichText::new(name).color(log_color(kind));
            if ui
                .selectable_label(state.filter.is_some_and(|f| matches(f, kind)), text)
                .clicked()
            {
                state.filter = Some(kind);
            }
        }
        ui.separator();
        if ui
            .button("Save")
            .on_hover_text("write the whole log to a file")
            .clicked()
        {
            intents.push(Intent::SaveLog);
        }
    });
    let dropped = snapshot
        .telemetry
        .as_ref()
        .and_then(|t| t.system.as_ref())
        .map_or(0, |s| s.log_lines_dropped);
    if dropped > 0 {
        ui.label(
            RichText::new(format!(
                "{dropped} telescope log lines dropped (its queue was full)"
            ))
            .color(log_color(LogKind::Warning)),
        );
    }
    if snapshot.log.discarded > 0 {
        ui.label(
            RichText::new(format!(
                "{} older entries discarded (the history keeps the newest {})",
                snapshot.log.discarded,
                snapshot.log.len()
            ))
            .weak(),
        );
    }
    ui.add_space(4.0);
    // Newest first. Only the rows in view are laid out: the history holds up to 10,000
    // entries and the page is redrawn at the telemetry rate. Rows are one line each, so
    // they have one height; a long line is cut and its hover shows all of it.
    let shown: Vec<usize> = (0..snapshot.log.len())
        .rev()
        .filter(|&i| {
            state
                .filter
                .is_none_or(|kind| matches(kind, snapshot.log[i].kind))
        })
        .collect();
    let row_height = row_height(ui);
    theme::frame().show(ui, |ui| {
        egui::ScrollArea::vertical().auto_shrink(false).show_rows(
            ui,
            row_height,
            shown.len(),
            |ui, rows| {
                for &i in &shown[rows] {
                    log_row(ui, &snapshot.log[i], row_height);
                }
            },
        );
    });
    intents
}

/// One row: the time of day, then the text on one line.
fn log_row(ui: &mut egui::Ui, entry: &crate::controller::LogEntry, height: f32) {
    ui.horizontal(|ui| {
        // Exactly the height `show_rows` was told, whatever the content would take.
        ui.set_height(height);
        ui.label(RichText::new(time_of_day(entry.at)).monospace().weak());
        ui.add(
            egui::Label::new(RichText::new(&entry.text).color(log_color(entry.kind))).truncate(),
        )
        .on_hover_text(&entry.text);
    });
}

/// The height of a row: the tallest of its labels and a line of the interactive size
/// (`horizontal` is never lower than that), so the rows drawn match what `show_rows` assumes.
pub(super) fn row_height(ui: &egui::Ui) -> f32 {
    ui.text_style_height(&egui::TextStyle::Monospace)
        .max(ui.text_style_height(&egui::TextStyle::Body))
        .max(ui.spacing().interact_size.y)
}
