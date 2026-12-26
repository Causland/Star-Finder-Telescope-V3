//! The log history: the app's own entries and the telescope's lines, the Log page's view of
//! them, and saving them to a file.

use super::{Arrived, Controller, LogEntry, LogKind};
use crate::times::{iso8601, stamped_name};
use ground_core::session::ReceivedLogLine;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::ffi::OsString;
use std::ops::Deref;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::SystemTime;

/// The level of a telescope log line, from the ESP-IDF prefix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelescopeLevel {
    Error,
    Warn,
    Info,
    Debug,
    Verbose,
}

impl TelescopeLevel {
    /// The letter the telescope's logger writes.
    pub fn letter(self) -> char {
        match self {
            TelescopeLevel::Error => 'E',
            TelescopeLevel::Warn => 'W',
            TelescopeLevel::Info => 'I',
            TelescopeLevel::Debug => 'D',
            TelescopeLevel::Verbose => 'V',
        }
    }

    /// The level of a line that starts `E (`, `W (`, ...; `Info` for any other.
    fn of_line(text: &str) -> TelescopeLevel {
        let mut chars = text.chars();
        let level = match chars.next() {
            Some('E') => TelescopeLevel::Error,
            Some('W') => TelescopeLevel::Warn,
            Some('D') => TelescopeLevel::Debug,
            Some('V') => TelescopeLevel::Verbose,
            _ => return TelescopeLevel::Info,
        };
        if chars.as_str().starts_with(" (") {
            level
        } else {
            TelescopeLevel::Info
        }
    }
}

impl LogEntry {
    /// A telescope line, stamped with when the laptop received it. A line the telescope cut
    /// ends with `…`.
    pub fn telescope(line: &ReceivedLogLine) -> LogEntry {
        let mut text = line.text.clone();
        if line.truncated {
            text.push('…');
        }
        let level = if line.text.len() >= 3 && line.text.is_char_boundary(3) {
            TelescopeLevel::of_line(&line.text)
        } else {
            TelescopeLevel::Info
        };
        LogEntry {
            at: line.received,
            kind: LogKind::Telescope { level },
            text,
        }
    }
}

/// The history the Log page shows, shared with the controller's snapshots: it is cloned
/// only when the history changed.
#[derive(Clone, Debug, Default)]
pub struct LogView {
    /// Oldest first.
    pub entries: Arc<[LogEntry]>,
    /// Entries dropped from the front for lack of space, since the app started.
    pub discarded: u64,
}

impl Deref for LogView {
    type Target = [LogEntry];

    fn deref(&self) -> &[LogEntry] {
        &self.entries
    }
}

impl From<Vec<LogEntry>> for LogView {
    fn from(entries: Vec<LogEntry>) -> Self {
        LogView {
            entries: entries.into(),
            discarded: 0,
        }
    }
}

/// The log entries kept, up to a number of them.
pub(super) struct LogHistory {
    /// Oldest first.
    entries: VecDeque<LogEntry>,
    capacity: usize,
    /// Entries dropped from the front for lack of space.
    discarded: u64,
    /// `entries` as the snapshots share them; `None` once they changed.
    shared: RefCell<Option<Arc<[LogEntry]>>>,
}

impl LogHistory {
    /// Keeps `capacity` entries, and at least one.
    pub fn new(capacity: usize) -> Self {
        LogHistory {
            entries: VecDeque::new(),
            capacity: capacity.max(1),
            discarded: 0,
            shared: RefCell::default(),
        }
    }

    pub fn push(&mut self, entry: LogEntry) {
        while self.entries.len() >= self.capacity {
            self.entries.pop_front();
            self.discarded += 1;
        }
        self.entries.push_back(entry);
        *self.shared.get_mut() = None;
    }

    /// The history as the snapshot shows it; rebuilt only after it changed.
    pub fn view(&self) -> LogView {
        let mut shared = self.shared.borrow_mut();
        let entries = shared
            .get_or_insert_with(|| self.entries.iter().cloned().collect())
            .clone();
        LogView {
            entries,
            discarded: self.discarded,
        }
    }
}

/// One line of a saved log: `{ISO 8601 UTC, ms} {app|telescope} {kind or level} {text}`.
pub fn log_file_line(entry: &LogEntry) -> String {
    let (source, kind) = match entry.kind {
        LogKind::Info => ("app", "info".to_string()),
        LogKind::Command => ("app", "command".to_string()),
        LogKind::Rejected => ("app", "rejected".to_string()),
        LogKind::Warning => ("app", "warning".to_string()),
        LogKind::Telescope { level } => ("telescope", level.letter().to_string()),
    };
    format!("{} {source} {kind} {}", iso8601(entry.at), entry.text)
}

/// `log-YYYYMMDD-HHMMSS.txt`
fn file_name(at: SystemTime) -> String {
    format!("{}.txt", stamped_name("log", at))
}

/// The app's data directory: `starfinder` under the user's data directory
/// (`$XDG_DATA_HOME`, else `~/.local/share`; `~/Library/Application Support` on macOS,
/// `%APPDATA%` on Windows). `None` when the environment names none.
pub fn data_dir() -> Option<PathBuf> {
    #[cfg(windows)]
    {
        std::env::var_os("APPDATA").map(|dir| PathBuf::from(dir).join("starfinder"))
    }
    #[cfg(target_os = "macos")]
    {
        std::env::var_os("HOME").map(|home| {
            PathBuf::from(home)
                .join("Library/Application Support")
                .join("starfinder")
        })
    }
    #[cfg(not(any(windows, target_os = "macos")))]
    {
        unix_data_dir(std::env::var_os("XDG_DATA_HOME"), std::env::var_os("HOME"))
    }
}

/// Where saved logs go: `logs` in the data directory.
pub fn log_dir() -> Option<PathBuf> {
    data_dir().map(|dir| dir.join("logs"))
}

/// Where exported configs go: `config` in the data directory.
pub fn config_dir() -> Option<PathBuf> {
    data_dir().map(|dir| dir.join("config"))
}

#[cfg(not(any(windows, target_os = "macos")))]
pub(super) fn unix_data_dir(xdg: Option<OsString>, home: Option<OsString>) -> Option<PathBuf> {
    let data = match xdg.filter(|dir| !dir.is_empty()) {
        Some(dir) => PathBuf::from(dir),
        None => PathBuf::from(home.filter(|dir| !dir.is_empty())?).join(".local/share"),
    };
    Some(data.join("starfinder"))
}

impl Controller {
    pub(super) fn logs_arrived(&mut self, arrived: Arrived<ReceivedLogLine>) {
        if arrived.closed {
            self.link.logs = None;
        }
        if arrived.lagged > 0 {
            self.log(
                super::LogKind::Warning,
                format!("log history missed {} telescope lines", arrived.lagged),
            );
        }
        for line in arrived.items {
            self.history.push(LogEntry::telescope(&line));
        }
    }

    /// Writes the whole history to a new file in the log directory, and logs the path or
    /// the error.
    pub(super) fn save_log(&mut self) {
        let result = match self.config.log_dir.clone() {
            Some(dir) => self.write_log(&dir),
            None => Err("no data directory (set XDG_DATA_HOME or HOME)".to_string()),
        };
        match result {
            Ok(path) => self.log(LogKind::Info, format!("log saved to {}", path.display())),
            Err(error) => self.log(LogKind::Warning, format!("cannot save the log: {error}")),
        }
    }

    fn write_log(&self, dir: &std::path::Path) -> Result<PathBuf, String> {
        let path = dir.join(file_name(SystemTime::now()));
        let mut text = String::new();
        for entry in &self.history.entries {
            text.push_str(&log_file_line(entry));
            text.push('\n');
        }
        std::fs::create_dir_all(dir)
            .and_then(|()| std::fs::write(&path, text))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(path)
    }
}
