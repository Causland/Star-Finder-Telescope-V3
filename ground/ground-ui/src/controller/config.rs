//! The telescope's config as the Config page edits it: loaded with `ConfigGet` at every
//! connect and reconnect, edits staged by path, then applied together in one `ConfigSet`,
//! saved, or reset to the defaults. One request runs at a time, in the background, and
//! reports on `config_events`, tagged with the session it was sent on.

use super::{Controller, LogKind};
use crate::times::{iso8601, stamped_name};
use ground_core::config_fields::{Kind, Value, field, partial_config};
use ground_core::config_file;
use ground_core::session::{Session, SessionError};
use starfinder_proto::{
    Config, ConfigGet, ConfigGetReply, ConfigReset, ConfigSave, ConfigSet, ConfigSetReply,
    RejectReason, request, response,
};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::time::SystemTime;

/// The config as published.
#[derive(Clone, Debug, Default)]
pub struct ConfigView {
    pub telescope: Option<Config>,
    pub staged: BTreeMap<&'static str, Value>,
    /// Staged paths whose telescope value changed under them.
    pub stale: BTreeSet<&'static str>,
    /// The field the last Apply was rejected on (when `detail` names one) and the message.
    pub rejected: Option<(Option<&'static str>, String)>,
    pub busy: Option<ConfigOp>,
    /// The telescope's last answer to an accepted Apply or Reset: a reboot-only field differs
    /// from what it booted with. Cleared when the telescope reboots and on a new session.
    pub reboot_needed: bool,
    /// The last outcome to show (e.g. "saved", "stop the axes first"), replaced by the next.
    pub notice: Option<String>,
    /// The exported configs in the config folder, newest first.
    pub files: Vec<ConfigFile>,
}

/// A `*.toml` file in the config folder.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConfigFile {
    /// The file name without `.toml`.
    pub name: String,
    pub modified: SystemTime,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigOp {
    Load,
    Apply,
    Save,
    Reset,
}

/// The outcome of a config request.
#[derive(Debug)]
pub(super) enum ConfigEvent {
    /// Boxed: a `Config` is large.
    Loaded(Result<Box<Config>, SessionError>),
    /// `sent` is the staged map the `ConfigSet` carried; `Ok` says whether a reboot is needed.
    Applied {
        sent: BTreeMap<&'static str, Value>,
        result: Result<bool, SessionError>,
    },
    Saved(Result<(), SessionError>),
    /// `Ok` says whether a reboot is needed.
    Reset(Result<bool, SessionError>),
}

/// The controller's config state.
#[derive(Default)]
pub(super) struct ConfigState {
    view: ConfigView,
    /// Tags config events; bumped at every new session, so a reply of an earlier one is
    /// dropped.
    session_id: u64,
    /// A load was wanted while a request ran: it follows that request.
    load_after: bool,
    /// An accepted Apply or Reset: the pointing limits follow the next load.
    refresh_limits: bool,
    /// The edits of the Apply in flight, until its outcome.
    applying: BTreeMap<&'static str, Value>,
}

impl ConfigState {
    pub(super) fn view(&self) -> ConfigView {
        self.view.clone()
    }
}

/// Whether `value` is of the type `kind` names.
fn of_kind(value: Value, kind: Kind) -> bool {
    matches!(
        (value, kind),
        (Value::F64(_), Kind::F64)
            | (Value::F32(_), Kind::F32)
            | (Value::U32(_), Kind::U32)
            | (Value::U64(_), Kind::U64)
            | (Value::Bool(_), Kind::Bool)
            | (Value::Enum(_), Kind::Enum(_))
    )
}

async fn load(session: Session) -> Result<Box<Config>, SessionError> {
    let response = session
        .request(request::Command::ConfigGet(ConfigGet {}))
        .await?;
    match response.result {
        Some(response::Result::ConfigGet(ConfigGetReply {
            config: Some(config),
        })) => Ok(Box::new(config)),
        _ => Err(SessionError::UnexpectedReply),
    }
}

/// The `reboot_required` of a `ConfigSetReply`, which answers both ConfigSet and ConfigReset.
async fn set_or_reset(session: Session, command: request::Command) -> Result<bool, SessionError> {
    let response = session.request(command).await?;
    match response.result {
        Some(response::Result::ConfigSet(ConfigSetReply { reboot_required })) => {
            Ok(reboot_required)
        }
        _ => Err(SessionError::UnexpectedReply),
    }
}

async fn save(session: Session) -> Result<(), SessionError> {
    let response = session
        .request(request::Command::ConfigSave(ConfigSave {}))
        .await?;
    match response.result {
        Some(response::Result::Accepted(_)) => Ok(()),
        _ => Err(SessionError::UnexpectedReply),
    }
}

impl Controller {
    /// A new session: earlier requests no longer report, and the config is loaded again.
    /// Staged edits are kept, marked stale where the new load differs.
    pub(super) fn config_new_session(&mut self) {
        let state = &mut self.telescope_config;
        state.session_id += 1;
        state.view.busy = None;
        state.load_after = false;
        state.applying.clear();
        // A fact about the boot state of the telescope just left, not of this one.
        state.view.reboot_needed = false;
        self.config_load();
    }

    /// The link is back after a drop; `rebooted` says the telescope restarted, which applies
    /// every reboot-only change.
    pub(super) fn config_reconnected(&mut self, rebooted: bool) {
        if rebooted {
            self.telescope_config.view.reboot_needed = false;
        }
        if self.telescope_config.view.busy.is_some() {
            self.telescope_config.load_after = true;
        } else {
            self.config_load();
        }
    }

    /// The session for a config request, if one may start now; says why not otherwise.
    fn config_session(&mut self, what: &str) -> Option<Session> {
        if let Some(busy) = self.telescope_config.view.busy {
            self.log(
                LogKind::Warning,
                format!("config {what}: {busy:?} still running"),
            );
            return None;
        }
        let session = self.link.session.clone();
        if session.is_none() {
            self.log(LogKind::Warning, format!("config {what}: not connected"));
        }
        session
    }

    /// Runs `request` in the background as `op`; its event comes back tagged with this
    /// session.
    fn config_spawn<F>(&mut self, op: ConfigOp, request: F)
    where
        F: Future<Output = ConfigEvent> + Send + 'static,
    {
        self.telescope_config.view.busy = Some(op);
        let id = self.telescope_config.session_id;
        let events = self.config_events.clone();
        tokio::spawn(async move {
            let _ = events.send((id, request.await));
        });
    }

    fn config_load(&mut self) {
        let Some(session) = self.link.session.clone() else {
            return;
        };
        self.config_spawn(ConfigOp::Load, async move {
            ConfigEvent::Loaded(load(session).await)
        });
    }

    pub(super) fn config_reload(&mut self) {
        if self.config_session("reload").is_some() {
            self.config_load();
        }
    }

    /// Stages `value` at `path`; a value equal to the telescope's unstages the path instead.
    /// While an Apply of the path is in flight the telescope's value is not known yet, so
    /// the edit is staged whatever it is, and the outcome settles it (`config_applied`).
    /// Ignored before the first load, and for a path or type the table does not have.
    pub(super) fn config_stage(&mut self, path: &'static str, value: Value) {
        let Some(f) = field(path).filter(|f| of_kind(value, f.kind)) else {
            self.log(
                LogKind::Warning,
                format!("config: {path} = {value:?} is not a field and value of the table"),
            );
            return;
        };
        let view = &mut self.telescope_config.view;
        let Some(telescope) = &view.telescope else {
            return;
        };
        let applying = self.telescope_config.applying.contains_key(f.path);
        if !applying && (f.get)(telescope) == Some(value) {
            view.staged.remove(f.path);
            view.stale.remove(f.path);
        } else {
            view.staged.insert(f.path, value);
        }
    }

    fn config_notice(&mut self, kind: LogKind, text: String) {
        self.log(kind, format!("config {text}"));
        self.telescope_config.view.notice = Some(text);
    }

    /// The path of `<name>.toml` in the config folder, or the notice to show instead.
    fn config_path(&self, name: &str) -> Result<PathBuf, String> {
        if name.contains(['/', '\\', ':']) || name.starts_with('.') {
            return Err("invalid file name".into());
        }
        let dir = self.config.config_dir.as_ref();
        let dir = dir.ok_or("no data directory (set XDG_DATA_HOME or HOME)")?;
        Ok(dir.join(format!("{name}.toml")))
    }

    pub(super) fn config_list_files(&mut self) {
        let mut files = Vec::new();
        if let Some(dir) = &self.config.config_dir
            && let Ok(entries) = std::fs::read_dir(dir)
        {
            for entry in entries.flatten() {
                let path = entry.path();
                let name = path.file_name().and_then(|n| n.to_str());
                let Some(name) = name.and_then(|n| n.strip_suffix(".toml")) else {
                    continue;
                };
                let modified = entry.metadata().and_then(|m| m.modified());
                if let Ok(modified) = modified {
                    files.push(ConfigFile {
                        name: name.to_string(),
                        modified,
                    });
                }
            }
        }
        files.sort_by(|a, b| {
            b.modified
                .cmp(&a.modified)
                .then_with(|| a.name.cmp(&b.name))
        });
        self.telescope_config.view.files = files;
    }

    /// Writes the telescope's config (not the staged edits) to `<name>.toml`.
    pub(super) fn config_export(&mut self, name: &str, overwrite: bool) {
        let Some(telescope) = self.telescope_config.view.telescope else {
            self.config_notice(
                LogKind::Warning,
                "export: the config is not loaded yet".into(),
            );
            return;
        };
        let now = SystemTime::now();
        let name = match name.trim() {
            "" => stamped_name("config", now),
            name => name.to_string(),
        };
        let result = self.config_path(&name).and_then(|path| {
            if path.exists() && !overwrite {
                return Err(format!("{name}.toml exists"));
            }
            let text = config_file::export(&telescope, &iso8601(now))
                .map_err(|error| error.to_string())?;
            if let Some(dir) = path.parent() {
                std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
            }
            std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
            Ok(path)
        });
        let (kind, text) = match result {
            Ok(path) => (LogKind::Info, format!("exported to {}", path.display())),
            Err(error) => (LogKind::Warning, error),
        };
        self.config_notice(kind, text);
        self.config_list_files();
    }

    /// Stages what the file changes from the telescope's config; sends nothing.
    pub(super) fn config_import(&mut self, name: &str) {
        if self.telescope_config.view.telescope.is_none() {
            self.config_notice(
                LogKind::Warning,
                "import: the config is not loaded yet".into(),
            );
            return;
        }
        let imported = self
            .config_path(name)
            .and_then(|path| {
                std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))
            })
            .and_then(|text| config_file::import(&text).map_err(|error| error.to_string()));
        let imported = match imported {
            Ok(imported) => imported,
            Err(error) => {
                self.config_notice(LogKind::Warning, format!("import: {error}"));
                return;
            }
        };
        let telescope = self.telescope_config.view.telescope;
        let mut changes = 0;
        for (path, value) in imported.values {
            let differs = telescope
                .as_ref()
                .is_none_or(|t| field(path).is_none_or(|f| (f.get)(t) != Some(value)));
            changes += usize::from(differs);
            self.config_stage(path, value);
        }
        let mut text = format!("imported {changes} changes from {name}.toml");
        if !imported.skipped.is_empty() {
            text.push_str(&format!("; skipped: {}", imported.skipped.join(", ")));
        }
        self.config_notice(LogKind::Info, text);
    }

    pub(super) fn config_unstage(&mut self, path: &'static str) {
        let view = &mut self.telescope_config.view;
        view.staged.remove(path);
        view.stale.remove(path);
    }

    pub(super) fn config_discard(&mut self) {
        let view = &mut self.telescope_config.view;
        view.staged.clear();
        view.stale.clear();
        view.rejected = None;
    }

    pub(super) fn config_apply(&mut self) {
        if self.telescope_config.view.staged.is_empty() {
            self.log(LogKind::Info, "config apply: nothing staged");
            return;
        }
        let Some(session) = self.config_session("apply") else {
            return;
        };
        let sent = self.telescope_config.view.staged.clone();
        self.telescope_config.applying = sent.clone();
        let command = request::Command::ConfigSet(ConfigSet {
            config: Some(partial_config(&sent)),
        });
        self.config_spawn(ConfigOp::Apply, async move {
            let result = set_or_reset(session, command).await;
            ConfigEvent::Applied { sent, result }
        });
    }

    pub(super) fn config_save(&mut self) {
        if let Some(session) = self.config_session("save") {
            self.config_spawn(ConfigOp::Save, async move {
                ConfigEvent::Saved(save(session).await)
            });
        }
    }

    pub(super) fn config_reset(&mut self) {
        if let Some(session) = self.config_session("reset") {
            let command = request::Command::ConfigReset(ConfigReset {});
            self.config_spawn(ConfigOp::Reset, async move {
                ConfigEvent::Reset(set_or_reset(session, command).await)
            });
        }
    }

    pub(super) fn config_event(&mut self, id: u64, event: ConfigEvent) {
        if id != self.telescope_config.session_id {
            return;
        }
        self.telescope_config.view.busy = None;
        let load = match event {
            ConfigEvent::Loaded(result) => {
                self.config_loaded(result);
                false
            }
            ConfigEvent::Applied { sent, result } => self.config_applied(sent, result),
            ConfigEvent::Saved(result) => {
                self.config_saved(result);
                false
            }
            ConfigEvent::Reset(result) => self.config_was_reset(result),
        };
        if load || std::mem::take(&mut self.telescope_config.load_after) {
            self.config_load();
        }
    }

    fn config_loaded(&mut self, result: Result<Box<Config>, SessionError>) {
        let config = match result {
            Ok(config) => *config,
            Err(error) => {
                self.config_failed("loading the config", &error);
                return;
            }
        };
        let state = &mut self.telescope_config;
        let view = &mut state.view;
        // A staged value the telescope now has is no change (e.g. an Apply committed although
        // its reply was lost to a drop). A path of the Apply in flight keeps its edit: the
        // outcome settles it (`config_applied`).
        let applying = &state.applying;
        let now_equal: Vec<_> = view
            .staged
            .iter()
            .filter(|&(path, value)| {
                let f = field(path).expect("staged paths are fields");
                !applying.contains_key(path) && (f.get)(&config) == Some(*value)
            })
            .map(|(path, _)| *path)
            .collect();
        for path in now_equal {
            view.staged.remove(path);
            view.stale.remove(path);
        }
        if let Some(before) = &view.telescope {
            for path in view.staged.keys() {
                let f = field(path).expect("staged paths are fields");
                if (f.get)(before) != (f.get)(&config) {
                    view.stale.insert(path);
                }
            }
        }
        if std::mem::take(&mut self.telescope_config.refresh_limits) {
            self.pointing_refresh_limits(&config);
        }
        self.telescope_config.view.telescope = Some(config);
        self.log(LogKind::Info, "config loaded");
    }

    /// Returns whether to load the config again.
    fn config_applied(
        &mut self,
        sent: BTreeMap<&'static str, Value>,
        result: Result<bool, SessionError>,
    ) -> bool {
        self.telescope_config.applying.clear();
        if result.is_err() {
            // Not applied (as far as this app can tell): an edit of a sent path typed back
            // to the telescope's value while in flight is no change.
            let view = &mut self.telescope_config.view;
            if let Some(telescope) = &view.telescope {
                for path in sent.keys() {
                    let f = field(path).expect("sent paths are fields");
                    if view.staged.get(path).copied() == (f.get)(telescope) {
                        view.staged.remove(path);
                        view.stale.remove(path);
                    }
                }
            }
        }
        match result {
            Ok(reboot_required) => {
                let view = &mut self.telescope_config.view;
                for (path, value) in &sent {
                    if view.staged.get(path) == Some(value) {
                        view.staged.remove(path);
                        view.stale.remove(path);
                    }
                }
                // The baseline the reload is compared with is the telescope's config as this
                // change left it: an edit made since is not stale for this change.
                if let Some(telescope) = &mut view.telescope {
                    for (path, value) in &sent {
                        (field(path).expect("sent paths are fields").set)(telescope, *value);
                    }
                }
                view.rejected = None;
                view.reboot_needed = reboot_required;
                let changes = sent.len();
                let s = if changes == 1 { "" } else { "s" };
                let text = if reboot_required {
                    format!("applied {changes} change{s}; reboot the telescope to use them all")
                } else {
                    format!("applied {changes} change{s}")
                };
                view.notice = Some(text.clone());
                self.log(LogKind::Info, format!("config {text}"));
                self.telescope_config.refresh_limits = true;
                true
            }
            Err(SessionError::Rejected { reason, detail }) => {
                let text = format!("{reason:?}: {detail}");
                self.log(LogKind::Rejected, format!("config apply rejected: {text}"));
                let view = &mut self.telescope_config.view;
                view.rejected = Some((field(&detail).map(|f| f.path), text));
                view.notice = None;
                false
            }
            Err(error) => {
                self.config_failed("config apply", &error);
                false
            }
        }
    }

    fn config_saved(&mut self, result: Result<(), SessionError>) {
        let notice = match result {
            Ok(()) => {
                self.log(LogKind::Info, "config saved");
                "saved".to_string()
            }
            Err(SessionError::Rejected { reason, detail }) => {
                let notice = match reason {
                    RejectReason::AxesMoving => "stop the axes first".to_string(),
                    RejectReason::SaveFailed => format!("save failed: {detail}"),
                    reason => format!("save rejected: {reason:?}: {detail}"),
                };
                self.log(
                    LogKind::Rejected,
                    format!("config save rejected: {reason:?} {detail}"),
                );
                notice
            }
            Err(error) => {
                self.config_failed("config save", &error);
                return;
            }
        };
        self.telescope_config.view.notice = Some(notice);
    }

    /// Returns whether to load the config again.
    fn config_was_reset(&mut self, result: Result<bool, SessionError>) -> bool {
        match result {
            Ok(reboot_required) => {
                // Staged edits were relative to the values just replaced.
                self.config_discard();
                let view = &mut self.telescope_config.view;
                view.reboot_needed = reboot_required;
                view.notice = Some("reset to defaults".into());
                self.log(LogKind::Info, "config reset to defaults");
                self.telescope_config.refresh_limits = true;
                true
            }
            Err(SessionError::Rejected { reason, detail }) => {
                let text = format!("reset rejected: {reason:?}: {detail}");
                self.log(LogKind::Rejected, format!("config {text}"));
                self.telescope_config.view.notice = Some(text);
                false
            }
            Err(error) => {
                self.config_failed("config reset", &error);
                false
            }
        }
    }

    /// A request that failed other than by a rejection: staged edits stay, nothing is retried.
    fn config_failed(&mut self, what: &str, error: &SessionError) {
        let text = format!("{what} failed: {error}");
        self.log(LogKind::Warning, text.clone());
        self.telescope_config.view.notice = Some(text);
    }
}
