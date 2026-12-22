//! The Log page: the app's log, newest first, filtered by kind.

use super::{log_color, log_line};
use crate::controller::{Intent, LogKind, Snapshot};
use eframe::egui::{self, RichText};

#[derive(Clone, Copy, Debug, Default)]
pub struct LogState {
    /// Only entries of this kind; `None` shows all.
    pub filter: Option<LogKind>,
}

const KINDS: [(LogKind, &str); 4] = [
    (LogKind::Info, "Info"),
    (LogKind::Command, "Command"),
    (LogKind::Rejected, "Rejected"),
    (LogKind::Warning, "Warning"),
];

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut LogState) -> Vec<Intent> {
    ui.horizontal(|ui| {
        ui.label("show");
        if ui.selectable_label(state.filter.is_none(), "All").clicked() {
            state.filter = None;
        }
        for (kind, name) in KINDS {
            let text = RichText::new(name).color(log_color(kind));
            if ui
                .selectable_label(state.filter == Some(kind), text)
                .clicked()
            {
                state.filter = Some(kind);
            }
        }
    });
    ui.separator();
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .show(ui, |ui| {
            for entry in snapshot
                .log
                .iter()
                .rev()
                .filter(|entry| state.filter.is_none_or(|kind| entry.kind == kind))
            {
                log_line(ui, entry);
            }
        });
    Vec::new()
}
