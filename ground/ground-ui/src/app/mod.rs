//! The window: a header on every page, a tab bar, and the pages. The pages only render a
//! snapshot and return the intents the user asked for; `GroundApp` sends them, all from
//! the egui thread.

pub mod camera;
pub mod config;
pub mod firmware;
pub mod header;
pub mod log;
pub mod motion;
pub mod overview;
mod plots;
pub mod pointing;
pub mod telemetry;
#[cfg(test)]
mod tests;
mod theme;
mod widgets;

pub use self::camera::CameraPage;
pub use self::config::ConfigState;
pub use self::firmware::FirmwareState;
pub use self::header::HeaderState;
pub use self::log::LogState;
pub use self::motion::MotionState;
use crate::controller::{
    ConnectionView, ControllerHandle, Intent, LogEntry, LogKind, Snapshot, TelescopeLevel,
};
use crate::times::time_of_day;
use eframe::egui::{self, Color32, RichText};
use ground_core::tracker::{TrackEnd, TrackPhase, TrackerStatus};
use starfinder_proto::{Mode, Telemetry, fault_reason};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::{oneshot, watch};

const TELESCOPE_KEY: &str = "telescope_addr";
const TELEMETRY_KEY: &str = "telemetry_addr";
const FIRMWARE_KEY: &str = "firmware_image";
const CAMERA_DIR_KEY: &str = "camera_dir";
const CAMERA_SETTINGS_KEY: &str = "camera_settings";
const GEAR_PLAY_KEY: &str = "gear_play";

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Page {
    #[default]
    Overview,
    Pointing,
    Motion,
    Camera,
    Telemetry,
    Config,
    Firmware,
    Log,
}

impl Page {
    /// The pages in the tab bar.
    const TABS: [Page; 8] = [
        Page::Overview,
        Page::Pointing,
        Page::Motion,
        Page::Camera,
        Page::Telemetry,
        Page::Config,
        Page::Firmware,
        Page::Log,
    ];

    fn title(self) -> &'static str {
        match self {
            Page::Overview => "Overview",
            Page::Pointing => "Pointing",
            Page::Motion => "Motion",
            Page::Camera => "Camera",
            Page::Telemetry => "Telemetry",
            Page::Config => "Config",
            Page::Firmware => "Firmware",
            Page::Log => "Log",
        }
    }
}

/// How much longer than the controller's `exit_stop_wait` the window waits on `Exit`: the
/// controller gives up on the stop first and closes the session, then the window closes.
const EXIT_MARGIN: Duration = Duration::from_millis(250);

/// The window was asked to close: the controller is stopping the telescope.
struct Exiting {
    done: oneshot::Receiver<()>,
    deadline: Instant,
}

pub struct GroundApp {
    handle: ControllerHandle,
    snapshot: watch::Receiver<Arc<Snapshot>>,
    page: Page,
    header: HeaderState,
    motion: MotionState,
    log: LogState,
    config: ConfigState,
    firmware: FirmwareState,
    camera: CameraPage,
    /// The Targets panel's star name filter.
    star_filter: String,
    focused: bool,
    /// The controller's `exit_stop_wait`, as passed to `ControllerHandle::spawn`.
    exit_stop_wait: Duration,
    exiting: Option<Exiting>,
    /// The stop on exit is done (or timed out): let the window close.
    may_close: bool,
}

impl GroundApp {
    /// `exit_stop_wait` is the one in the config `handle` was spawned with.
    pub fn new(
        cc: &eframe::CreationContext,
        handle: ControllerHandle,
        exit_stop_wait: Duration,
    ) -> Self {
        theme::install(&cc.egui_ctx);
        let ctx = cc.egui_ctx.clone();
        handle.set_repaint(Arc::new(move || ctx.request_repaint()));
        let mut header = HeaderState::default();
        if let Some(storage) = cc.storage {
            if let Some(telescope) = storage.get_string(TELESCOPE_KEY) {
                header.telescope = telescope;
            }
            if let Some(telemetry) = storage.get_string(TELEMETRY_KEY) {
                header.telemetry = telemetry;
            }
        }
        let mut firmware = FirmwareState::default();
        if let Some(path) = cc.storage.and_then(|s| s.get_string(FIRMWARE_KEY))
            && !path.trim().is_empty()
        {
            handle.send(Intent::FirmwareLoad(path.trim().into()));
            firmware.path = path;
        }
        let stored = |key| cc.storage.and_then(|s| s.get_string(key));
        let camera = CameraPage::restore(stored(CAMERA_DIR_KEY), stored(CAMERA_SETTINGS_KEY));
        handle.send(Intent::CameraSettings(camera.settings));
        handle.send(Intent::CameraDir(camera.dir.trim().into()));
        let gear_play = pointing::parse_gear_play(&stored(GEAR_PLAY_KEY).unwrap_or_default());
        handle.send(Intent::SetGearPlay(gear_play));
        GroundApp {
            snapshot: handle.snapshot(),
            handle,
            page: Page::default(),
            header,
            motion: MotionState::default(),
            log: LogState::default(),
            config: ConfigState::default(),
            firmware,
            camera,
            star_filter: String::new(),
            focused: true,
            exit_stop_wait,
            exiting: None,
            may_close: false,
        }
    }

    /// Holds the window open until the controller has stopped the telescope and closed the
    /// session, or `exit_stop_wait` and a margin have passed.
    fn handle_close(&mut self, ctx: &egui::Context) {
        if self.may_close {
            return;
        }
        if ctx.input(|i| i.viewport().close_requested()) && self.exiting.is_none() {
            let (tx, rx) = oneshot::channel();
            self.handle.send(Intent::Exit(tx));
            self.exiting = Some(Exiting {
                done: rx,
                deadline: Instant::now() + self.exit_stop_wait + EXIT_MARGIN,
            });
        }
        let Some(exiting) = &mut self.exiting else {
            return;
        };
        // A dropped sender (the controller is gone) counts as done.
        let done = !matches!(
            exiting.done.try_recv(),
            Err(oneshot::error::TryRecvError::Empty)
        );
        if done || Instant::now() >= exiting.deadline {
            self.may_close = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else {
            if ctx.input(|i| i.viewport().close_requested()) {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            }
            ctx.request_repaint_after(Duration::from_millis(20));
        }
    }
}

impl eframe::App for GroundApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let snapshot = self.snapshot.borrow_and_update().clone();
        let mut intents = Vec::new();

        let focused = ctx.input(|i| i.viewport().focused).unwrap_or(true);
        if self.focused && !focused {
            intents.push(Intent::FocusLost);
            self.motion.forget_held();
        }
        self.focused = focused;

        let bar = egui::Frame::new()
            .fill(theme::PANEL)
            .inner_margin(egui::Margin {
                left: 12,
                right: 12,
                top: 8,
                bottom: 1,
            });
        egui::Panel::top("header").frame(bar).show(ui, |ui| {
            theme::stars(ui.painter(), ui.max_rect().expand(12.0));
            intents.extend(header::show(ui, &snapshot, &mut self.header));
            ui.separator();
            ui.horizontal(|ui| {
                for page in Page::TABS {
                    if theme::tab(ui, self.page == page, page.title()).clicked()
                        && self.page != page
                    {
                        self.page = page;
                        intents.push(Intent::PageChanged);
                        self.motion.forget_held();
                    }
                }
            });
        });
        egui::CentralPanel::default().show(ui, |ui| match self.page {
            Page::Overview => intents.extend(overview::show(ui, &snapshot)),
            Page::Pointing => intents.extend(pointing::show(ui, &snapshot, &mut self.star_filter)),
            Page::Motion => intents.extend(motion::show(ui, &snapshot, &mut self.motion)),
            Page::Camera => intents.extend(camera::show(ui, &snapshot, &mut self.camera)),
            Page::Telemetry => telemetry::show(ui, &snapshot),
            Page::Config => intents.extend(config::show(ui, &snapshot, &mut self.config)),
            Page::Firmware => intents.extend(firmware::show(ui, &snapshot, &mut self.firmware)),
            Page::Log => intents.extend(log::show(ui, &snapshot, &mut self.log)),
        });

        let mut intents = stop_wins(intents);

        // The controller's jog watchdog stops a rate jog when no intent arrives for a
        // while: keep drawing, and saying so, while one is held.
        if !snapshot.jog.held.is_empty() || self.motion.holding() {
            intents.push(Intent::Heartbeat);
            ctx.request_repaint();
        }
        if self.exiting.is_none() {
            for intent in intents {
                self.handle.send(intent);
            }
        }
        self.handle_close(&ctx);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        storage.set_string(TELESCOPE_KEY, self.header.telescope.clone());
        storage.set_string(TELEMETRY_KEY, self.header.telemetry.clone());
        storage.set_string(FIRMWARE_KEY, self.firmware.path.clone());
        storage.set_string(CAMERA_DIR_KEY, self.camera.dir.clone());
        storage.set_string(CAMERA_SETTINGS_KEY, self.camera.settings_text());
        let gear_play = self.snapshot.borrow().pointing.gear_play;
        storage.set_string(GEAR_PLAY_KEY, pointing::gear_play_text(gear_play));
    }
}

/// Telemetry values are live only while connected; the snapshot keeps the last ones after.
fn live(snapshot: &Snapshot) -> bool {
    matches!(snapshot.connection, ConnectionView::Connected { .. }) && snapshot.telemetry.is_some()
}

/// A value, dimmed when it is not live.
fn value(text: impl Into<String>, live: bool) -> RichText {
    let text = RichText::new(text).monospace();
    if live { text } else { text.weak() }
}

/// Calm while holding, amber while moving, red in a fault.
fn mode_color(mode: Mode) -> Color32 {
    match mode {
        Mode::Unspecified => theme::MUTED,
        Mode::Hold => theme::GOOD,
        Mode::Manual | Mode::Trajectory => theme::ACCENT,
        Mode::Updating => theme::BLUE,
        Mode::Fault => theme::ERROR,
    }
}

fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Unspecified => "—",
        Mode::Hold => "HOLD",
        Mode::Manual => "MANUAL",
        Mode::Trajectory => "TRAJECTORY",
        Mode::Fault => "FAULT",
        Mode::Updating => "UPDATING",
    }
}

fn fault_text(telemetry: &Telemetry) -> String {
    let Some(fault) = telemetry.fault else {
        return "—".into();
    };
    let kind = match fault.kind() {
        fault_reason::Kind::Unspecified => "unspecified",
        fault_reason::Kind::FeedbackLost => "feedback lost",
        fault_reason::Kind::ImuImplausible => "IMU implausible",
        fault_reason::Kind::LimitSwitchStuck => "limit switch stuck",
    };
    match fault.axis() {
        starfinder_proto::Axis::Unspecified => kind.into(),
        axis => format!("{kind} ({})", axis_name(axis)),
    }
}

fn axis_name(axis: starfinder_proto::Axis) -> &'static str {
    match axis {
        starfinder_proto::Axis::Unspecified => "—",
        starfinder_proto::Axis::Az => "az",
        starfinder_proto::Axis::El => "el",
        starfinder_proto::Axis::Focus => "focus",
    }
}

fn phase_text(phase: &TrackPhase) -> String {
    match phase {
        TrackPhase::Starting => "starting".into(),
        TrackPhase::Tracking => "tracking".into(),
        TrackPhase::Finishing => "finishing".into(),
        TrackPhase::Waiting => "waiting for the link".into(),
        TrackPhase::Ended(end) => format!("ended: {}", end_text(end)),
    }
}

fn end_text(end: &TrackEnd) -> String {
    match end {
        TrackEnd::Completed => "completed".into(),
        TrackEnd::Stopped => "stopped".into(),
        TrackEnd::TelescopeEnded { mode } => format!("telescope left for {}", mode_name(*mode)),
        TrackEnd::LinkClosed { reason } => format!("link closed: {reason}"),
        TrackEnd::TelescopeRebooted => "telescope rebooted".into(),
        TrackEnd::Failed(error) => format!("failed: {error}"),
    }
}

/// Whether a track of this app is running (not ended).
fn track_running(snapshot: &Snapshot) -> bool {
    snapshot
        .track
        .as_ref()
        .is_some_and(|track| !matches!(track.phase, TrackPhase::Ended(_)))
}

/// The track's status as a grid.
fn track_grid(ui: &mut egui::Ui, id: &str, snapshot: &Snapshot) {
    egui::Grid::new(id).num_columns(2).show(ui, |ui| {
        let track: Option<&TrackerStatus> = snapshot.track.as_ref();
        let row = |ui: &mut egui::Ui, name: &str, text: String| {
            ui.label(theme::name(name));
            ui.label(RichText::new(text).monospace());
            ui.end_row();
        };
        row(
            ui,
            "phase",
            track.map_or("no track".into(), |t| phase_text(&t.phase)),
        );
        if let Some(track) = track {
            row(ui, "trajectory id", track.trajectory_id.to_string());
            row(
                ui,
                "uploads",
                format!("{} ({} points)", track.uploads, track.points_uploaded),
            );
            row(
                ui,
                "buffered horizon",
                track
                    .buffered_horizon
                    .map_or("—".into(), |h| format!("{:.2} s", h.as_secs_f64())),
            );
            row(ui, "retries", track.retries.to_string());
            if let Some(error) = &track.last_error {
                row(ui, "last error", error.clone());
            }
        }
        row(
            ui,
            "last end",
            snapshot
                .last_track_end
                .as_ref()
                .map_or("—".into(), end_text),
        );
    });
}

fn log_color(kind: LogKind) -> Color32 {
    match kind {
        LogKind::Info => theme::MUTED,
        LogKind::Command => theme::BLUE,
        LogKind::Rejected => theme::ERROR,
        // The telescope's errors and warnings read like the app's warnings.
        LogKind::Warning
        | LogKind::Telescope {
            level: TelescopeLevel::Error | TelescopeLevel::Warn,
        } => theme::WARN,
        LogKind::Telescope {
            level: TelescopeLevel::Info,
        } => theme::GOOD,
        LogKind::Telescope {
            level: TelescopeLevel::Debug | TelescopeLevel::Verbose,
        } => theme::MUTED,
    }
}

/// One log line: the wall-clock time of day in UTC, then the text.
fn log_line(ui: &mut egui::Ui, entry: &LogEntry) {
    let time = time_of_day(entry.at);
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(time).monospace().weak());
        ui.label(RichText::new(&entry.text).color(log_color(entry.kind)));
    });
}

/// In a frame with a Stop, nothing that starts motion goes out: a move from the same frame
/// (a focused button pressed by the Stop key, say) must not follow the stop. Everything
/// else (releases, rate, step size, mode) still goes, so the controller keeps what the UI
/// shows.
fn stop_wins(intents: Vec<Intent>) -> Vec<Intent> {
    if !intents.iter().any(|intent| matches!(intent, Intent::Stop)) {
        return intents;
    }
    intents
        .into_iter()
        .filter(|intent| {
            !matches!(
                intent,
                Intent::JogPressed(_)
                    | Intent::Step(_)
                    | Intent::GoTo { .. }
                    | Intent::TrackSweep { .. }
                    | Intent::Nudge { .. }
                    | Intent::Orient
                    | Intent::GoToTarget(_)
                    | Intent::Sync
                    | Intent::Centre
                    | Intent::FocusNudge { .. }
                    | Intent::Autofocus
            )
        })
        .collect()
}
