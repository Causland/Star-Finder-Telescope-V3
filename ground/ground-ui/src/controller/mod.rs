//! The headless controller: one tokio task that owns the session with the telescope, takes
//! `Intent`s from the UI and publishes an `Arc<Snapshot>` after every change. The UI only
//! renders snapshots and sends intents.

mod camera;
mod config;
mod connection;
mod firmware;
mod focus;
mod interlock;
mod jog;
mod logs;
mod motion;
mod pointing;
mod series;
#[cfg(test)]
mod tests;
mod track;

use self::camera::{CameraEvent, CameraState, next_frame};
pub use self::camera::{CameraLimits, CameraView, DecodedImage, PhotoStatus};
use self::config::{ConfigEvent, ConfigState};
pub use self::config::{ConfigFile, ConfigOp, ConfigView};
use self::connection::StopEvent;
use self::firmware::{FirmwareState, next_progress};
pub use self::firmware::{FirmwareView, ImageSummary};
pub use self::focus::{FocusDir, FocusView, StepSize};
use self::focus::{FocusEvent, FocusState};
pub use self::interlock::{Interlocks, Motion, Refusal};
use self::jog::Jog;
pub use self::jog::JogView;
#[cfg(all(test, not(any(windows, target_os = "macos"))))]
use self::logs::unix_data_dir;
pub use self::logs::{LogView, TelescopeLevel, config_dir, data_dir, log_dir, log_file_line};
use self::motion::{MotionTask, MoveEvent};
pub use self::pointing::{OrientationView, PointingView, TargetRow};
use self::pointing::{Pointing, PointingEvent};
pub use self::series::{AxisSeries, PlotSeries};
use self::track::{Track, TrackEvent, TrackerSlot};
use crate::sim::SimProcess;
use ephemeris::Target;
use ground_core::camera::CameraSettings;
use ground_core::config_fields::Value;
use ground_core::pointing::OrientConfig;
#[cfg(test)]
use ground_core::pointing::{AxisOffset, Oriented, PointingLimits};
use ground_core::session::{
    ReceivedLogLine, ReceivedTelemetry, Session, SessionError, SessionState,
};
use ground_core::telemetry_store::TelemetryStore;
use ground_core::time_sync::TimeSyncEstimate;
use ground_core::tracker::{TrackEnd, TrackerStatus};
use starfinder_proto::Telemetry;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::sync::{broadcast, mpsc, oneshot, watch};
use tokio::task::JoinHandle;
use tokio::time::Instant;

#[derive(Clone, Debug)]
pub struct ControllerConfig {
    /// A held jog stops when the UI has not sent `Heartbeat` for this long.
    pub heartbeat_timeout: Duration,
    /// How long to wait before sending a stop again after it failed.
    pub stop_retry_backoff: Duration,
    /// How long `Exit` (and closing a session) waits for a stop to be accepted.
    pub exit_stop_wait: Duration,
    /// How much telemetry history to keep.
    pub history_window: Duration,
    /// How many log entries to keep.
    pub log_capacity: usize,
    /// Where Save writes the log; `None` when the platform names no data directory.
    pub log_dir: Option<std::path::PathBuf>,
    /// Where config export and import read and write; `None` when the platform names no
    /// data directory.
    pub config_dir: Option<std::path::PathBuf>,
    /// Where the session receives the telescope's log lines.
    pub telescope_log_addr: SocketAddr,
    /// Where the session receives live view.
    pub live_view_addr: SocketAddr,
    /// The simulator `StartSim` runs; `None` looks for it (`sim::find_binary`).
    pub sim_binary: Option<std::path::PathBuf>,
    /// How Orient runs.
    pub orient: OrientConfig,
    /// Sync needs every measured axis angle over its window within the axes' hold band
    /// (`hold_band_deg` from the `ConfigGet` at Orient, the larger of az and el) plus this
    /// of its setpoint, in degrees: the overshoot of a catch-up burst. The geared simulator
    /// scenario's 0.4° band gives 0.6°.
    pub sync_overshoot_deg: f64,
}

impl Default for ControllerConfig {
    fn default() -> Self {
        ControllerConfig {
            heartbeat_timeout: Duration::from_millis(250),
            stop_retry_backoff: Duration::from_millis(100),
            exit_stop_wait: Duration::from_secs(1),
            history_window: Duration::from_secs(120),
            log_capacity: 10_000,
            log_dir: log_dir(),
            config_dir: config_dir(),
            telescope_log_addr: SocketAddr::from(([0, 0, 0, 0], 8002)),
            live_view_addr: SocketAddr::from(([0, 0, 0, 0], 8005)),
            sim_binary: None,
            orient: OrientConfig::default(),
            sync_overshoot_deg: 0.2,
        }
    }
}

/// What the UI asks the controller to do.
#[derive(Debug)]
pub enum Intent {
    /// The UI is alive; sent every frame.
    Heartbeat,
    Connect {
        telescope: SocketAddr,
        telemetry: SocketAddr,
    },
    StartSim,
    Disconnect,
    Stop,
    /// Stop, close the session and end the controller; `()` is sent once done.
    Exit(oneshot::Sender<()>),
    JogMode(JogMode),
    SetRate(f64),
    SetStep(f64),
    JogPressed(Dir),
    JogReleased(Dir),
    Step(Dir),
    GoTo {
        az_deg: f64,
        el_deg: f64,
    },
    TrackSweep {
        az_rate_dps: f64,
        el_rate_dps: f64,
        duration: Option<Duration>,
    },
    Nudge {
        daz_deg: f64,
        del_deg: f64,
    },
    FocusLost,
    PageChanged,
    /// Run the Orient procedure (spin, quiet reading); Stop cancels it.
    Orient,
    /// Go to the target and follow it until it sets or Stop.
    GoToTarget(Target),
    /// Sync on the target followed.
    Sync,
    ClearSync,
    /// Write the whole log to a file.
    SaveLog,
    /// Stage a config edit; a value equal to the telescope's unstages the path.
    ConfigStage {
        path: &'static str,
        value: Value,
    },
    ConfigUnstage(&'static str),
    /// Send every staged edit in one `ConfigSet`.
    ConfigApply,
    /// Drop every staged edit.
    ConfigDiscard,
    /// Store the running config on the telescope.
    ConfigSave,
    /// Put the telescope back on its defaults; the UI confirms before sending this.
    ConfigReset,
    /// Load the config from the telescope again.
    ConfigReload,
    /// Write the telescope's config to `<name>.toml` in the config folder; an empty `name`
    /// takes `config-YYYYMMDD-HHMMSS`.
    ConfigExport {
        name: String,
        overwrite: bool,
    },
    /// Stage what the file (a name from `ConfigView::files`, without `.toml`) changes.
    ConfigImport(String),
    /// Read the config folder again into `ConfigView::files`.
    ConfigListFiles,
    /// Nudge focus one `step` towards `dir`.
    FocusNudge {
        dir: FocusDir,
        step: StepSize,
    },
    /// Pick the step the focus keys and buttons use.
    FocusStep(StepSize),
    /// Read and check the firmware image at this path (again, after a rebuild).
    FirmwareLoad(std::path::PathBuf),
    /// Send the loaded image to the telescope.
    FirmwareUpdate,
    /// Turn live view on or off.
    CameraLiveView(bool),
    /// Use this exposure and gain, now and on every later connect.
    CameraSettings(CameraSettings),
    /// Save photos in this folder; an empty path means none.
    CameraDir(std::path::PathBuf),
    /// Take a photo and save it.
    CameraTakePhoto,
    /// For tests: take this orientation, limits and sync as if Orient had run.
    #[cfg(test)]
    TestPointing {
        oriented: Box<Oriented>,
        limits: PointingLimits,
        sync: Option<AxisOffset>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    AzPlus,
    AzMinus,
    ElPlus,
    ElMinus,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JogMode {
    #[default]
    Rate,
    Step,
}

/// Everything the UI shows, published after every change.
#[derive(Clone, Debug, Default)]
pub struct Snapshot {
    pub connection: ConnectionView,
    pub sim_running: bool,
    pub telemetry: Option<Telemetry>,
    pub time_sync: Option<TimeSyncEstimate>,
    pub counters: Counters,
    pub jog: JogView,
    /// The last error of a stop that is still being retried.
    pub stop_unconfirmed: Option<String>,
    pub track: Option<TrackerStatus>,
    pub last_track_end: Option<TrackEnd>,
    /// Shared with the controller: rebuilt only after telemetry or the path changed.
    pub series: Arc<PlotSeries>,
    pub pointing: PointingView,
    /// Oldest first.
    pub log: LogView,
    pub config: ConfigView,
    pub focus: FocusView,
    pub firmware: FirmwareView,
    pub camera: CameraView,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum ConnectionView {
    #[default]
    Disconnected,
    Connecting,
    Connected {
        telescope: SocketAddr,
    },
    /// The link dropped; the session redials by itself.
    Reconnecting {
        /// When the link was lost.
        since: SystemTime,
        /// Dials made so far.
        attempts: u32,
    },
    Closed {
        reason: String,
    },
    Failed {
        error: String,
    },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    pub telemetry_count: u64,
    pub decode_errors: u64,
    pub receive_errors: u64,
    pub out_of_order: u64,
    pub clock_resets: u32,
    /// Samples the controller missed because it fell behind the session's broadcast.
    pub telemetry_lagged: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LogEntry {
    pub at: SystemTime,
    pub kind: LogKind,
    pub text: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogKind {
    Info,
    Command,
    Rejected,
    Warning,
    /// A line the telescope sent.
    Telescope {
        level: TelescopeLevel,
    },
}

impl LogKind {
    /// For a command that failed: whether the telescope refused it.
    fn failure(rejected: bool) -> LogKind {
        if rejected {
            LogKind::Rejected
        } else {
            LogKind::Warning
        }
    }
}

type Repaint = Arc<dyn Fn() + Send + Sync>;

/// How often the target table is refreshed (and emptied without a session or a fix).
const TARGETS_PERIOD: Duration = Duration::from_secs(1);

/// The UI's side of the controller.
pub struct ControllerHandle {
    intents: mpsc::UnboundedSender<Intent>,
    snapshot: watch::Receiver<Arc<Snapshot>>,
    repaint: Arc<Mutex<Option<Repaint>>>,
}

impl ControllerHandle {
    pub fn spawn(runtime: &tokio::runtime::Handle, config: ControllerConfig) -> ControllerHandle {
        let (intents, intents_rx) = mpsc::unbounded_channel();
        let (snapshot_tx, snapshot) = watch::channel(Arc::default());
        let repaint = Arc::new(Mutex::new(None));
        let controller = Controller::new(config, snapshot_tx, repaint.clone());
        runtime.spawn(controller.run(intents_rx));
        ControllerHandle {
            intents,
            snapshot,
            repaint,
        }
    }

    /// Never blocks; after the controller has ended (`Exit`) the intent is dropped.
    pub fn send(&self, intent: Intent) {
        let _ = self.intents.send(intent);
    }

    pub fn snapshot(&self) -> watch::Receiver<Arc<Snapshot>> {
        self.snapshot.clone()
    }

    /// Called after each snapshot is published.
    pub fn set_repaint(&self, f: Arc<dyn Fn() + Send + Sync>) {
        *self.repaint.lock().unwrap() = Some(f);
    }
}

#[cfg(test)]
impl ControllerHandle {
    /// A handle with no controller behind it, for testing the window: the intents it is
    /// sent, and the sender of the snapshots it shows.
    pub(crate) fn detached() -> (
        ControllerHandle,
        mpsc::UnboundedReceiver<Intent>,
        watch::Sender<Arc<Snapshot>>,
    ) {
        let (intents, intents_rx) = mpsc::unbounded_channel();
        let (snapshot_tx, snapshot) = watch::channel(Arc::default());
        let handle = ControllerHandle {
            intents,
            snapshot,
            repaint: Arc::default(),
        };
        (handle, intents_rx, snapshot_tx)
    }
}

type ConnectResult = (SocketAddr, Result<Session, SessionError>);

/// The controller task's state.
struct Controller {
    config: ControllerConfig,
    snapshot: watch::Sender<Arc<Snapshot>>,
    repaint: Arc<Mutex<Option<Repaint>>>,

    connection: ConnectionView,
    /// The telescope address of the session, for `ConnectionView::Connected`.
    telescope: Option<SocketAddr>,
    /// The session's reconnects reported in the log so far.
    reconnects_seen: u32,
    /// When the session was last seen back after a drop.
    reconnected_at: Option<SystemTime>,
    session: Option<Session>,
    session_state: Option<watch::Receiver<SessionState>>,
    /// Every telemetry sample of the session, in order.
    samples: Option<broadcast::Receiver<ReceivedTelemetry>>,
    /// The telescope's log lines of the session.
    logs: Option<broadcast::Receiver<ReceivedLogLine>>,
    connecting: Option<JoinHandle<ConnectResult>>,
    /// The simulator this app started; killed when dropped.
    sim: Option<SimProcess>,

    /// The running track's tracker, for the motion tasks to take.
    tracker: TrackerSlot,
    /// This app's track, from the request to start it until it ended.
    track: Option<Track>,
    /// Numbers track starts.
    track_ids: u64,
    last_track_end: Option<TrackEnd>,

    /// The latest motion command (move or stop) running in the background.
    motion: Option<MotionTask>,
    /// Tags motion events; bumped by every new motion task, so an event of an earlier one
    /// is told apart.
    motion_generation: u64,
    events: MotionEvents,
    events_rx: mpsc::UnboundedReceiver<(u64, MotionEvent)>,
    stop_unconfirmed: Option<String>,
    /// A manual move of this app may be in effect: set when one is sent, cleared when a
    /// stop is accepted. Picks `ManualMove` stop while telemetry lags behind the move.
    manual_moved: bool,
    /// The last stop could not be sent now and waits for the link: it stays unconfirmed until
    /// telemetry from after the reconnect shows the telescope stopped.
    stop_queued: bool,
    /// The session's reconnects when that stop was asked for.
    stop_reconnects: u32,

    jog: Jog,
    /// When the UI last sent an intent; any intent shows that it is alive.
    last_heartbeat: Instant,

    store: TelemetryStore,
    telemetry: Option<Telemetry>,
    time_sync: Option<TimeSyncEstimate>,
    counters: Counters,
    log: VecDeque<LogEntry>,
    /// Entries dropped from the front of `log` for lack of space.
    log_discarded: u64,
    /// `log` as the snapshot shares it; `None` once it changed.
    log_shared: RefCell<Option<Arc<[LogEntry]>>>,
    series: Arc<PlotSeries>,
    /// The paths followed over the telemetry history, oldest first; kept after a track
    /// ends until they leave the window.
    segments: Vec<series::PathSegment>,
    /// `segments` evaluated at the telemetry history's samples.
    path_values: series::PathValues,
    /// Telemetry or the path changed since the series were built.
    series_dirty: bool,

    pointing: Pointing,

    /// The telescope's config and the edits staged on it.
    telescope_config: ConfigState,
    config_events: mpsc::UnboundedSender<(u64, ConfigEvent)>,
    config_events_rx: mpsc::UnboundedReceiver<(u64, ConfigEvent)>,

    /// The session's focuser, the step choice and the focus request in flight.
    focus: FocusState,
    focus_events: mpsc::UnboundedSender<(u64, FocusEvent)>,
    focus_events_rx: mpsc::UnboundedReceiver<(u64, FocusEvent)>,

    /// The firmware image and the update in progress.
    firmware: FirmwareState,

    /// Live view, exposure and gain, and the photo in progress.
    camera: CameraState,
    camera_events: mpsc::UnboundedSender<CameraEvent>,
    camera_events_rx: mpsc::UnboundedReceiver<CameraEvent>,
}

impl Controller {
    fn new(
        config: ControllerConfig,
        snapshot: watch::Sender<Arc<Snapshot>>,
        repaint: Arc<Mutex<Option<Repaint>>>,
    ) -> Controller {
        let (events, events_rx) = mpsc::unbounded_channel();
        let (config_events, config_events_rx) = mpsc::unbounded_channel();
        let (focus_events, focus_events_rx) = mpsc::unbounded_channel();
        let (camera_events, camera_events_rx) = mpsc::unbounded_channel();
        Controller {
            store: TelemetryStore::new(config.history_window),
            config,
            snapshot,
            repaint,
            connection: ConnectionView::Disconnected,
            session: None,
            session_state: None,
            samples: None,
            logs: None,
            connecting: None,
            sim: None,
            tracker: TrackerSlot::default(),
            track: None,
            track_ids: 0,
            last_track_end: None,
            motion: None,
            motion_generation: 0,
            events,
            events_rx,
            stop_unconfirmed: None,
            manual_moved: false,
            stop_queued: false,
            stop_reconnects: 0,
            telescope: None,
            reconnects_seen: 0,
            reconnected_at: None,
            jog: Jog::default(),
            last_heartbeat: Instant::now(),
            telemetry: None,
            time_sync: None,
            counters: Counters::default(),
            log: VecDeque::new(),
            log_discarded: 0,
            log_shared: RefCell::default(),
            series: Arc::default(),
            segments: Vec::new(),
            path_values: series::PathValues::default(),
            series_dirty: false,
            pointing: Pointing::default(),
            telescope_config: ConfigState::default(),
            config_events,
            config_events_rx,
            focus: FocusState::default(),
            focus_events,
            focus_events_rx,
            firmware: FirmwareState::default(),
            camera: CameraState::default(),
            camera_events,
            camera_events_rx,
        }
    }

    async fn run(mut self, mut intents: mpsc::UnboundedReceiver<Intent>) {
        let mut targets = tokio::time::interval(TARGETS_PERIOD);
        targets.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            // The jog watchdog: armed while a jog is held, it fires once the UI has sent no
            // intent for `heartbeat_timeout`.
            let watchdog = tokio::time::sleep_until(self.watchdog_deadline());
            let jogging = !self.jog.view.held.is_empty();
            tokio::select! {
                intent = intents.recv() => match intent {
                    Some(Intent::Heartbeat) => {
                        // Nothing to show: publishing would only make the UI draw again.
                        self.last_heartbeat = Instant::now();
                        continue;
                    }
                    Some(Intent::Exit(done)) => {
                        self.exit().await;
                        let _ = done.send(());
                        return;
                    }
                    Some(intent) => {
                        self.last_heartbeat = Instant::now();
                        self.handle(intent).await;
                    }
                    // Every handle is gone: dropping the session closes it.
                    None => return,
                },
                result = join(&mut self.connecting), if self.connecting.is_some() => {
                    self.connecting = None;
                    self.connect_finished(result);
                }
                changed = changed(&mut self.session_state), if self.session_state.is_some() => {
                    self.session_changed(changed);
                }
                arrived = next_items(&mut self.samples), if self.samples.is_some() => {
                    self.samples_arrived(arrived);
                }
                arrived = next_items(&mut self.logs), if self.logs.is_some() => {
                    self.logs_arrived(arrived);
                }
                Some((generation, event)) = self.events_rx.recv() => match event {
                    MotionEvent::Stop(event) => self.stop_event(generation, event),
                    MotionEvent::Move(event) => self.move_event(generation, event),
                    MotionEvent::Track(event) => self.track_event(generation, event),
                    MotionEvent::Pointing(event) => self.pointing_event(event),
                },
                Some((session_id, event)) = self.config_events_rx.recv() => {
                    self.config_event(session_id, event);
                }
                Some((session_id, event)) = self.focus_events_rx.recv() => {
                    self.focus_event(session_id, event);
                }
                progress = next_progress(&mut self.firmware.updates), if self.firmware.updates.is_some() => {
                    self.firmware_progress(progress);
                }
                Some(event) = self.camera_events_rx.recv() => self.camera_event(event),
                frame = next_frame(&mut self.camera.frames), if self.camera.wants_frame() => {
                    self.camera_frame(frame);
                }
                _ = targets.tick() => self.refresh_targets(),
                alive = track::status_changed(&mut self.track), if self.track_started() => {
                    self.track_status_changed(alive);
                }
                () = watchdog, if jogging => self.watchdog_fired(),
            }
            self.refresh_series();
            self.publish();
        }
    }

    fn track_started(&self) -> bool {
        self.track.as_ref().is_some_and(Track::started)
    }

    async fn handle(&mut self, intent: Intent) {
        match intent {
            Intent::Connect {
                telescope,
                telemetry,
            } => self.connect(telescope, telemetry).await,
            Intent::Disconnect => self.disconnect().await,
            Intent::Stop => self.stop(),
            Intent::StartSim => self.start_sim().await,
            Intent::Exit(_) => unreachable!("handled by run"),
            Intent::Heartbeat => {}
            Intent::JogMode(mode) => self.jog_mode(mode),
            Intent::SetRate(rate_dps) => self.set_rate(rate_dps),
            Intent::SetStep(step_deg) => self.set_step(step_deg),
            Intent::JogPressed(dir) => self.jog_pressed(dir),
            Intent::JogReleased(dir) => self.jog_released(dir),
            Intent::Step(dir) => self.step(dir),
            Intent::GoTo { az_deg, el_deg } => self.go_to(az_deg, el_deg),
            Intent::FocusLost => self.release_jog("window lost focus"),
            Intent::PageChanged => self.release_jog("page changed"),
            Intent::TrackSweep {
                az_rate_dps,
                el_rate_dps,
                duration,
            } => self.track_sweep(az_rate_dps, el_rate_dps, duration),
            Intent::Nudge { daz_deg, del_deg } => self.nudge(daz_deg, del_deg),
            Intent::Orient => self.orient(),
            Intent::GoToTarget(target) => self.go_to_target(target),
            Intent::Sync => self.sync(),
            Intent::ClearSync => self.clear_sync(),
            Intent::SaveLog => self.save_log(),
            Intent::ConfigStage { path, value } => self.config_stage(path, value),
            Intent::ConfigUnstage(path) => self.config_unstage(path),
            Intent::ConfigApply => self.config_apply(),
            Intent::ConfigDiscard => self.config_discard(),
            Intent::ConfigSave => self.config_save(),
            Intent::ConfigReset => self.config_reset(),
            Intent::ConfigReload => self.config_reload(),
            Intent::ConfigExport { name, overwrite } => self.config_export(&name, overwrite),
            Intent::ConfigImport(name) => self.config_import(&name),
            Intent::ConfigListFiles => self.config_list_files(),
            Intent::FocusNudge { dir, step } => self.focus_nudge(dir, step),
            Intent::FocusStep(step) => self.focus_step(step),
            Intent::FirmwareLoad(path) => self.firmware_load(&path),
            Intent::FirmwareUpdate => self.firmware_update(),
            Intent::CameraLiveView(on) => self.camera_live_view(on),
            Intent::CameraSettings(settings) => self.camera_settings(settings),
            Intent::CameraDir(dir) => self.camera_dir(dir),
            Intent::CameraTakePhoto => self.camera_take_photo(),
            #[cfg(test)]
            Intent::TestPointing {
                oriented,
                limits,
                sync,
            } => self.test_pointing(*oriented, limits, sync),
        }
    }

    fn publish(&self) {
        let snapshot = Snapshot {
            connection: self.connection.clone(),
            sim_running: self.sim.is_some(),
            telemetry: self.telemetry.clone(),
            time_sync: self.time_sync,
            counters: self.counters,
            jog: self.jog.view.clone(),
            stop_unconfirmed: self.stop_unconfirmed.clone(),
            track: self.track.as_ref().map(Track::status),
            last_track_end: self.last_track_end.clone(),
            series: self.series.clone(),
            pointing: self.pointing.view(self.tracking_target()),
            log: self.log_view(),
            config: self.telescope_config.view(),
            focus: self.focus_view(),
            firmware: self.firmware_view(),
            camera: self.camera_view(),
        };
        self.snapshot.send_replace(Arc::new(snapshot));
        let repaint = self.repaint.lock().unwrap().clone();
        if let Some(repaint) = repaint {
            repaint();
        }
    }

    fn log(&mut self, kind: LogKind, text: impl Into<String>) {
        self.push_entry(LogEntry {
            at: SystemTime::now(),
            kind,
            text: text.into(),
        });
    }

    fn push_entry(&mut self, entry: LogEntry) {
        while self.log.len() >= self.config.log_capacity.max(1) {
            self.log.pop_front();
            self.log_discarded += 1;
        }
        self.log.push_back(entry);
        *self.log_shared.get_mut() = None;
    }
}

impl Drop for Controller {
    /// However the controller ends, no stop keeps retrying (and holding the session) after.
    fn drop(&mut self) {
        self.cancel_motion();
        // Dropping the tracker would leave the track running, and the session open with
        // it: stop it in the background.
        if let Some(tracker) = track::take(&self.tracker)
            && let Ok(runtime) = tokio::runtime::Handle::try_current()
        {
            runtime.spawn(async move {
                let _ = tracker.stop().await;
            });
        }
    }
}

/// Where motion tasks report, each event tagged with the task's generation.
type MotionEvents = mpsc::UnboundedSender<(u64, MotionEvent)>;

/// Reports how a motion task finished; sends `cancelled` instead when dropped before that,
/// also if the task was never polled.
struct FinishGuard {
    generation: u64,
    events: MotionEvents,
    cancelled: Option<MotionEvent>,
}

impl FinishGuard {
    fn new(generation: u64, events: MotionEvents, cancelled: impl Into<MotionEvent>) -> Self {
        FinishGuard {
            generation,
            events,
            cancelled: Some(cancelled.into()),
        }
    }

    fn finish(mut self, event: impl Into<MotionEvent>) {
        self.cancelled = None;
        let _ = self.events.send((self.generation, event.into()));
    }
}

impl Drop for FinishGuard {
    fn drop(&mut self) {
        if let Some(cancelled) = self.cancelled.take() {
            let _ = self.events.send((self.generation, cancelled));
        }
    }
}

/// Progress of a motion task.
#[derive(Debug)]
enum MotionEvent {
    Stop(StopEvent),
    Move(MoveEvent),
    Track(TrackEvent),
    Pointing(PointingEvent),
}

impl From<StopEvent> for MotionEvent {
    fn from(event: StopEvent) -> Self {
        MotionEvent::Stop(event)
    }
}

impl From<TrackEvent> for MotionEvent {
    fn from(event: TrackEvent) -> Self {
        MotionEvent::Track(event)
    }
}

impl From<MoveEvent> for MotionEvent {
    fn from(event: MoveEvent) -> Self {
        MotionEvent::Move(event)
    }
}

/// Waits for a pending connect; only polled while there is one.
async fn join(connecting: &mut Option<JoinHandle<ConnectResult>>) -> Option<ConnectResult> {
    connecting.as_mut()?.await.ok()
}

/// Waits for the session state to change; `false` once its sender is gone. Only polled
/// while there is a session.
async fn changed(state: &mut Option<watch::Receiver<SessionState>>) -> bool {
    match state {
        Some(state) => state.changed().await.is_ok(),
        None => false,
    }
}

/// What was taken off a broadcast of the session in one go.
struct Arrived<T> {
    items: Vec<T>,
    /// Items missed because the controller fell behind.
    lagged: u64,
    /// The broadcast has ended with the session.
    closed: bool,
}

/// Waits for an item, then takes all that are there. Only polled while there is a session.
async fn next_items<T: Clone>(receiver: &mut Option<broadcast::Receiver<T>>) -> Arrived<T> {
    use broadcast::error::{RecvError, TryRecvError};
    let mut arrived = Arrived {
        items: Vec::new(),
        lagged: 0,
        closed: false,
    };
    let Some(receiver) = receiver else {
        return std::future::pending().await;
    };
    while arrived.items.is_empty() {
        match receiver.recv().await {
            Ok(item) => arrived.items.push(item),
            Err(RecvError::Lagged(missed)) => arrived.lagged += missed,
            Err(RecvError::Closed) => {
                arrived.closed = true;
                return arrived;
            }
        }
    }
    loop {
        match receiver.try_recv() {
            Ok(item) => arrived.items.push(item),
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
