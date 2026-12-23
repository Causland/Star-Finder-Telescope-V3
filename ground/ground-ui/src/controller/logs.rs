//! The log history: the app's own entries and the telescope's lines, the Log page's view of
//! them, and saving them to a file.

use super::{Controller, LogEntry, LogKind};
use ground_core::session::ReceivedLogLine;
use std::ffi::OsString;
use std::ops::Deref;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};
use tokio::sync::broadcast;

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

/// `(year, month, day, hour, minute, second, millisecond)` in UTC.
pub(super) fn utc(at: SystemTime) -> (i64, u32, u32, u32, u32, u32, u32) {
    let since = at.duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = since.as_secs() as i64;
    let days = secs.div_euclid(86_400);
    let rest = secs.rem_euclid(86_400) as u32;
    // Days to a civil date (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let day_of_era = z.rem_euclid(146_097);
    let year_of_era =
        (day_of_era - day_of_era / 1_460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
    let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
    let mp = (5 * day_of_year + 2) / 153;
    let day = (day_of_year - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = year_of_era + era * 400 + i64::from(month <= 2);
    (
        year,
        month,
        day,
        rest / 3600,
        rest / 60 % 60,
        rest % 60,
        since.subsec_millis(),
    )
}

pub(super) fn iso8601(at: SystemTime) -> String {
    let (y, mo, d, h, mi, s, ms) = utc(at);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ms:03}Z")
}

/// `{prefix}-YYYYMMDD-HHMMSS`
pub(super) fn stamped_name(prefix: &str, at: SystemTime) -> String {
    let (y, mo, d, h, mi, s, _) = utc(at);
    format!("{prefix}-{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}")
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

/// Telescope lines taken off the broadcast in one go.
pub(super) struct ArrivedLogs {
    pub lines: Vec<ReceivedLogLine>,
    /// Lines missed because the controller fell behind.
    pub lagged: u64,
    /// The broadcast has ended with the session.
    pub closed: bool,
}

/// Waits for a telescope line, then takes all that are there. Only polled while there is a
/// session.
pub(super) async fn next_logs(
    logs: &mut Option<broadcast::Receiver<ReceivedLogLine>>,
) -> ArrivedLogs {
    use broadcast::error::{RecvError, TryRecvError};
    let mut arrived = ArrivedLogs {
        lines: Vec::new(),
        lagged: 0,
        closed: false,
    };
    let Some(receiver) = logs else {
        return std::future::pending().await;
    };
    loop {
        match receiver.recv().await {
            Ok(line) => {
                arrived.lines.push(line);
                break;
            }
            Err(RecvError::Lagged(missed)) => arrived.lagged += missed,
            Err(RecvError::Closed) => {
                arrived.closed = true;
                return arrived;
            }
        }
    }
    loop {
        match receiver.try_recv() {
            Ok(line) => arrived.lines.push(line),
            Err(TryRecvError::Lagged(missed)) => arrived.lagged += missed,
            Err(TryRecvError::Empty) => break,
            Err(TryRecvError::Closed) => {
                arrived.closed = true;
                break;
            }
        }
    }
    arrived
}

impl Controller {
    pub(super) fn logs_arrived(&mut self, arrived: ArrivedLogs) {
        if arrived.closed {
            self.logs = None;
        }
        if arrived.lagged > 0 {
            self.log(
                super::LogKind::Warning,
                format!("log history missed {} telescope lines", arrived.lagged),
            );
        }
        for line in arrived.lines {
            self.push_telescope(line);
        }
    }

    pub(super) fn push_telescope(&mut self, line: ReceivedLogLine) {
        self.push_entry(LogEntry::telescope(&line));
    }

    /// The history as the snapshot shows it; rebuilt only after it changed.
    pub(super) fn log_view(&self) -> LogView {
        let mut shared = self.log_shared.borrow_mut();
        let entries = shared
            .get_or_insert_with(|| self.log.iter().cloned().collect())
            .clone();
        LogView {
            entries,
            discarded: self.log_discarded,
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
        for entry in &self.log {
            text.push_str(&log_file_line(entry));
            text.push('\n');
        }
        std::fs::create_dir_all(dir)
            .and_then(|()| std::fs::write(&path, text))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(path)
    }
}
