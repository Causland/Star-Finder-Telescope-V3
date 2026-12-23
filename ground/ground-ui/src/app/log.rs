//! The Log page: the app's log and the telescope's lines, newest first, filtered by kind,
//! with a Save button.

use super::{log_color, log_line};
use crate::controller::{Intent, LogKind, Snapshot, TelescopeLevel};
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
    ui.separator();
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .show(ui, |ui| {
            for entry in snapshot
                .log
                .iter()
                .rev()
                .filter(|entry| state.filter.is_none_or(|kind| matches(kind, entry.kind)))
            {
                log_line(ui, entry);
            }
        });
    intents
}
