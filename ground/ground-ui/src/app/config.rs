//! The Config page: every telescope parameter in the field table, edited as staged text,
//! then applied together. Export and Import go through files in the config folder.

use super::theme::{self, ERROR};
use crate::controller::{ConfigOp, ConfigView, ConnectionView, Intent, Snapshot};
use eframe::egui::{self, Color32, RichText};
use ground_core::config_fields::{Field, Kind, LOG_LEVELS, Value, field, fields, format, parse};
use starfinder_proto::system_state::ConfigSource;
use std::collections::BTreeMap;

#[derive(Clone, Debug, Default)]
pub struct ConfigState {
    /// What the user typed per path, while editing or while it does not parse.
    pub text: BTreeMap<&'static str, String>,
    /// Why a typed entry does not parse.
    pub errors: BTreeMap<&'static str, String>,
    /// Reset to defaults was clicked once; Confirm reset follows.
    pub confirm_reset: bool,
    pub export_open: bool,
    pub export_name: String,
    /// Export was clicked on a name that exists; the overwrite is to be confirmed.
    pub confirm_overwrite: bool,
    pub import_open: bool,
    /// The rejection whose field's groups were last opened, so each is opened only once.
    pub revealed: Option<(Option<&'static str>, String)>,
}

impl ConfigState {
    /// Forgets what was typed: after Apply, Discard, Reset, Reload or Import each row shows
    /// the staged or loaded value again.
    fn clear_entries(&mut self) {
        self.text.clear();
        self.errors.clear();
    }
}

/// Top-level group names as shown, by path segment.
const GROUPS: [(&str, &str); 8] = [
    ("az", "Az"),
    ("el", "El"),
    ("focus", "Focus"),
    ("supervisor", "Supervisor"),
    ("imu", "IMU"),
    ("network", "Network"),
    ("gps", "GPS"),
    ("log_forwarder", "Log forwarder"),
];

fn sub_group_name(segment: &str) -> &str {
    match segment {
        "feedback" => "Feedback",
        "pid" => "PID",
        "output" => "Output",
        other => other,
    }
}

const STAGED_FILL: Color32 = Color32::from_rgb(66, 48, 14);

pub fn show(ui: &mut egui::Ui, snapshot: &Snapshot, state: &mut ConfigState) -> Vec<Intent> {
    let mut intents = Vec::new();
    let view = &snapshot.config;
    let connected = matches!(snapshot.connection, ConnectionView::Connected { .. });
    if view.telescope.is_none() {
        not_loaded(ui, view, connected, &mut intents);
        return intents;
    }
    status(ui, snapshot);
    groups(ui, snapshot, state, &mut intents);
    ui.add_space(theme::GAP);
    theme::frame().show(ui, |ui| {
        ui.set_width(ui.available_width());
        let idle = connected && view.busy.is_none();
        actions(ui, view, state, idle, &mut intents);
        if state.export_open {
            export(ui, view, state, &mut intents);
        }
        if state.import_open {
            import(ui, view, state, &mut intents);
        }
    });
    // Also when the row has the mark: its group may be closed again. The message names the
    // field (`detail`).
    if let Some((_, message)) = &view.rejected {
        ui.label(RichText::new(format!("rejected: {message}")).color(ERROR));
    }
    if let Some(notice) = &view.notice {
        ui.label(notice);
    }
    intents
}

/// What stands in for the page while there is no config to show.
fn not_loaded(ui: &mut egui::Ui, view: &ConfigView, connected: bool, intents: &mut Vec<Intent>) {
    if view.busy == Some(ConfigOp::Load) {
        ui.label("loading…");
    } else if connected {
        ui.label("the config is not loaded");
        if let Some(notice) = &view.notice {
            ui.label(notice);
        }
        if ui.button("Reload").clicked() {
            intents.push(Intent::ConfigReload);
        }
    } else {
        ui.label("not connected");
    }
}

/// What the user should know about the telescope's config: unsaved, waiting for a reboot, or
/// the defaults.
fn status(ui: &mut egui::Ui, snapshot: &Snapshot) {
    let view = &snapshot.config;
    let system = snapshot.telemetry.as_ref().and_then(|t| t.system.as_ref());
    let unsaved = system.is_some_and(|s| s.config_unsaved);
    ui.horizontal_wrapped(|ui| {
        if unsaved {
            ui.label(RichText::new("unsaved").color(theme::WARN));
        }
        if view.reboot_needed {
            let text = if unsaved {
                "reboot needed — Save, then reboot"
            } else {
                "reboot needed"
            };
            ui.label(RichText::new(text).color(theme::WARN));
        }
        if system.is_some_and(|s| s.config_source() == ConfigSource::Defaults) {
            ui.label(RichText::new("running defaults: stored config invalid").color(ERROR));
        }
    });
}

/// Every field, under its group's header.
fn groups(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut ConfigState,
    intents: &mut Vec<Intent>,
) {
    let view = &snapshot.config;
    // A new rejection on a field opens the groups holding it, once, so its row shows.
    let reveal = match &view.rejected {
        Some((Some(path), _)) if state.revealed != view.rejected => field(path).map(|f| f.group),
        _ => None,
    };
    state.revealed = view.rejected.clone();
    egui::ScrollArea::vertical()
        .auto_shrink([false, true])
        .max_height((ui.available_height() - 130.0).max(150.0))
        .show(ui, |ui| {
            for (top, name) in GROUPS {
                let open = reveal.is_some_and(|g| g.split('.').next() == Some(top));
                egui::CollapsingHeader::new(name)
                    .id_salt(top)
                    .open(open.then_some(true))
                    .show(ui, |ui| {
                        group(ui, snapshot, state, top, reveal, intents);
                    });
            }
        });
}

/// The buttons that act on the whole config; those that need the telescope work while `idle`.
fn actions(
    ui: &mut egui::Ui,
    view: &ConfigView,
    state: &mut ConfigState,
    idle: bool,
    intents: &mut Vec<Intent>,
) {
    let staged = view.staged.len();
    ui.horizontal_wrapped(|ui| {
        let apply = match staged {
            0 => "Apply".to_string(),
            1 => "Apply 1 change".to_string(),
            n => format!("Apply {n} changes"),
        };
        if ui
            .add_enabled(idle && staged > 0, egui::Button::new(apply))
            .clicked()
        {
            state.clear_entries();
            intents.push(Intent::ConfigApply);
        }
        if ui
            .add_enabled(
                staged > 0 || !state.text.is_empty(),
                egui::Button::new("Discard"),
            )
            .clicked()
        {
            state.clear_entries();
            intents.push(Intent::ConfigDiscard);
        }
        if ui.add_enabled(idle, egui::Button::new("Save")).clicked() {
            intents.push(Intent::ConfigSave);
        }
        if state.confirm_reset {
            if ui
                .add_enabled(idle, egui::Button::new("Confirm reset"))
                .clicked()
            {
                state.confirm_reset = false;
                state.clear_entries();
                intents.push(Intent::ConfigReset);
            }
            if ui.button("Cancel").clicked() {
                state.confirm_reset = false;
            }
        } else if ui
            .add_enabled(idle, egui::Button::new("Reset to defaults…"))
            .clicked()
        {
            state.confirm_reset = true;
        }
        if ui.add_enabled(idle, egui::Button::new("Reload")).clicked() {
            state.clear_entries();
            intents.push(Intent::ConfigReload);
        }
        ui.separator();
        if ui.button("Export…").clicked() {
            state.export_open = !state.export_open;
            state.confirm_overwrite = false;
            if state.export_open {
                state.import_open = false;
                intents.push(Intent::ConfigListFiles);
            }
        }
        if ui.button("Import…").clicked() {
            state.import_open = !state.import_open;
            if state.import_open {
                state.export_open = false;
                intents.push(Intent::ConfigListFiles);
            }
        }
    });
}

/// The Export row: a file name, and a second click before a file is overwritten.
fn export(
    ui: &mut egui::Ui,
    view: &ConfigView,
    state: &mut ConfigState,
    intents: &mut Vec<Intent>,
) {
    ui.horizontal(|ui| {
        ui.label("file name");
        let edit = ui.add(
            egui::TextEdit::singleline(&mut state.export_name)
                .hint_text("config-YYYYMMDD-HHMMSS")
                .desired_width(200.0),
        );
        if edit.changed() {
            state.confirm_overwrite = false;
        }
        ui.label(".toml");
        let name = state.export_name.trim().to_string();
        let exists = view.files.iter().any(|f| f.name == name);
        if state.confirm_overwrite && exists {
            if ui.button(format!("Overwrite {name}.toml?")).clicked() {
                intents.push(Intent::ConfigExport {
                    name,
                    overwrite: true,
                });
                state.confirm_overwrite = false;
                state.export_open = false;
            }
        } else if ui.button("Export").clicked() {
            if exists {
                state.confirm_overwrite = true;
            } else {
                intents.push(Intent::ConfigExport {
                    name,
                    overwrite: false,
                });
                state.export_open = false;
            }
        }
    });
}

/// The Import list: a button for each exported file.
fn import(
    ui: &mut egui::Ui,
    view: &ConfigView,
    state: &mut ConfigState,
    intents: &mut Vec<Intent>,
) {
    if view.files.is_empty() {
        ui.label("no exported configs yet");
    }
    for file in &view.files {
        if ui.button(&file.name).clicked() {
            state.clear_entries();
            intents.push(Intent::ConfigImport(file.name.clone()));
            state.import_open = false;
        }
    }
}

/// The fields of one top-level group, the nested groups under their own headers.
fn group(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut ConfigState,
    top: &'static str,
    reveal: Option<&'static str>,
    intents: &mut Vec<Intent>,
) {
    let mine = || {
        fields()
            .iter()
            .filter(move |f| f.path.split('.').next() == Some(top))
    };
    for f in mine().filter(|f| f.group == top) {
        row(ui, snapshot, state, f, intents);
    }
    let mut seen: Vec<&str> = Vec::new();
    for f in mine().filter(|f| f.group != top) {
        if seen.contains(&f.group) {
            continue;
        }
        seen.push(f.group);
        let sub = f.group.rsplit('.').next().unwrap_or(f.group);
        egui::CollapsingHeader::new(sub_group_name(sub))
            .id_salt(f.group)
            .open((reveal == Some(f.group)).then_some(true))
            .show(ui, |ui| {
                for g in mine().filter(|g| g.group == f.group) {
                    row(ui, snapshot, state, g, intents);
                }
            });
    }
}

fn row(
    ui: &mut egui::Ui,
    snapshot: &Snapshot,
    state: &mut ConfigState,
    f: &'static Field,
    intents: &mut Vec<Intent>,
) {
    let view = &snapshot.config;
    let staged = view.staged.get(f.path).copied();
    let current = staged.or_else(|| view.telescope.as_ref().and_then(|c| (f.get)(c)));
    let fill = if staged.is_some() {
        STAGED_FILL
    } else {
        Color32::TRANSPARENT
    };
    egui::Frame::new().fill(fill).show(ui, |ui| {
        ui.horizontal(|ui| {
            let label = ui.label(theme::name(f.label));
            match f.kind {
                Kind::Bool => {
                    let mut on = matches!(current, Some(Value::Bool(true)));
                    if ui.checkbox(&mut on, "").labelled_by(label.id).changed() {
                        intents.push(Intent::ConfigStage {
                            path: f.path,
                            value: Value::Bool(on),
                        });
                    }
                }
                Kind::Enum(_) => {
                    let shown = current.map_or("—".into(), |v| format(v, f.kind));
                    egui::ComboBox::from_id_salt(f.path)
                        .selected_text(shown)
                        .show_ui(ui, |ui| {
                            for (name, n) in LOG_LEVELS {
                                let chosen = current == Some(Value::Enum(*n));
                                if ui.selectable_label(chosen, *name).clicked() && !chosen {
                                    intents.push(Intent::ConfigStage {
                                        path: f.path,
                                        value: Value::Enum(*n),
                                    });
                                }
                            }
                        })
                        .response
                        .labelled_by(label.id);
                }
                _ => text_editor(ui, state, f, current, label.id, intents),
            }
            if !f.unit.is_empty() {
                ui.label(RichText::new(f.unit).weak());
            }
            if f.reboot {
                ui.label(RichText::new("reboot").small().color(theme::BLUE));
            }
            if view.stale.contains(f.path) {
                ui.label(RichText::new("changed on telescope").color(theme::WARN));
            }
            if let Some((Some(path), message)) = &view.rejected
                && *path == f.path
            {
                ui.label(RichText::new(message).color(ERROR));
            }
        });
    });
}

fn text_editor(
    ui: &mut egui::Ui,
    state: &mut ConfigState,
    f: &'static Field,
    current: Option<Value>,
    label: egui::Id,
    intents: &mut Vec<Intent>,
) {
    let mut buffer = state
        .text
        .get(f.path)
        .cloned()
        .unwrap_or_else(|| current.map_or(String::new(), |v| format(v, f.kind)));
    let response = ui
        .add(egui::TextEdit::singleline(&mut buffer).desired_width(90.0))
        .labelled_by(label);
    if response.changed() {
        match parse(f, &buffer) {
            Ok(value) => {
                state.errors.remove(f.path);
                intents.push(Intent::ConfigStage {
                    path: f.path,
                    value,
                });
            }
            Err(error) => {
                state.errors.insert(f.path, error);
                intents.push(Intent::ConfigUnstage(f.path));
            }
        }
        state.text.insert(f.path, buffer);
    } else if !response.has_focus() && !state.errors.contains_key(f.path) {
        state.text.remove(f.path);
    }
    if let Some(error) = state.errors.get(f.path) {
        ui.label(RichText::new(error).color(ERROR));
    }
}
