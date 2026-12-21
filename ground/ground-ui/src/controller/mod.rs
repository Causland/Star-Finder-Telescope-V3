//! The headless controller: one tokio task that owns the session with the telescope, takes
//! `Intent`s from the UI and publishes an `Arc<Snapshot>` after every change. The UI only
//! renders snapshots and sends intents.

mod connection;
#[cfg(test)]
mod tests;

use self::connection::StopEvent;
use ground_core::session::{Session, SessionError, SessionState};
use ground_core::telemetry_store::TelemetryStore;
use ground_core::time_sync::TimeSyncEstimate;
use ground_core::tracker::{TrackEnd, Tracker, TrackerStatus};
use starfinder_proto::Telemetry;
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::sync::{mpsc, oneshot, watch};
use tokio::task::JoinHandle;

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
}

impl Default for ControllerConfig {
    fn default() -> Self {
        ControllerConfig {
            heartbeat_timeout: Duration::from_millis(250),
            stop_retry_backoff: Duration::from_millis(100),
            exit_stop_wait: Duration::from_secs(1),
            history_window: Duration::from_secs(120),
            log_capacity: 500,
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
    pub series: PlotSeries,
    /// Newest last.
    pub log: Vec<LogEntry>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum ConnectionView {
    #[default]
    Disconnected,
    Connecting,
    Connected {
        telescope: SocketAddr,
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
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct JogView {}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlotSeries {}

type Repaint = Arc<dyn Fn() + Send + Sync>;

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

type ConnectResult = (SocketAddr, Result<Session, SessionError>);

/// The controller task's state.
struct Controller {
    config: ControllerConfig,
    snapshot: watch::Sender<Arc<Snapshot>>,
    repaint: Arc<Mutex<Option<Repaint>>>,

    connection: ConnectionView,
    session: Option<Session>,
    session_state: Option<watch::Receiver<SessionState>>,
    connecting: Option<JoinHandle<ConnectResult>>,
    tracker: Option<Tracker>,

    /// A stop being retried in the background.
    stop_task: Option<JoinHandle<()>>,
    /// Tags stop events; events of an earlier stop are ignored.
    stop_generation: u64,
    stop_events: mpsc::UnboundedSender<(u64, StopEvent)>,
    stop_events_rx: mpsc::UnboundedReceiver<(u64, StopEvent)>,
    stop_unconfirmed: Option<String>,

    store: TelemetryStore,
    telemetry: Option<Telemetry>,
    time_sync: Option<TimeSyncEstimate>,
    counters: Counters,
    log: VecDeque<LogEntry>,
}

impl Controller {
    fn new(
        config: ControllerConfig,
        snapshot: watch::Sender<Arc<Snapshot>>,
        repaint: Arc<Mutex<Option<Repaint>>>,
    ) -> Controller {
        let (stop_events, stop_events_rx) = mpsc::unbounded_channel();
        Controller {
            store: TelemetryStore::new(config.history_window),
            config,
            snapshot,
            repaint,
            connection: ConnectionView::Disconnected,
            session: None,
            session_state: None,
            connecting: None,
            tracker: None,
            stop_task: None,
            stop_generation: 0,
            stop_events,
            stop_events_rx,
            stop_unconfirmed: None,
            telemetry: None,
            time_sync: None,
            counters: Counters::default(),
            log: VecDeque::new(),
        }
    }

    async fn run(mut self, mut intents: mpsc::UnboundedReceiver<Intent>) {
        loop {
            tokio::select! {
                intent = intents.recv() => match intent {
                    Some(Intent::Exit(done)) => {
                        self.exit().await;
                        let _ = done.send(());
                        return;
                    }
                    Some(intent) => self.handle(intent).await,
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
                Some((generation, event)) = self.stop_events_rx.recv() => {
                    self.stop_event(generation, event);
                }
            }
            self.publish();
        }
    }

    async fn handle(&mut self, intent: Intent) {
        match intent {
            Intent::Connect {
                telescope,
                telemetry,
            } => self.connect(telescope, telemetry).await,
            Intent::Disconnect => self.disconnect().await,
            Intent::Stop => self.stop(),
            Intent::StartSim => self.log(LogKind::Info, "the simulator is not available"),
            Intent::Exit(_) => unreachable!("handled by run"),
            Intent::Heartbeat
            | Intent::JogMode(_)
            | Intent::SetRate(_)
            | Intent::SetStep(_)
            | Intent::JogPressed(_)
            | Intent::JogReleased(_)
            | Intent::Step(_)
            | Intent::GoTo { .. }
            | Intent::TrackSweep { .. }
            | Intent::Nudge { .. }
            | Intent::FocusLost
            | Intent::PageChanged => {}
        }
    }

    fn publish(&self) {
        let snapshot = Snapshot {
            connection: self.connection.clone(),
            sim_running: false,
            telemetry: self.telemetry.clone(),
            time_sync: self.time_sync,
            counters: self.counters,
            jog: JogView::default(),
            stop_unconfirmed: self.stop_unconfirmed.clone(),
            track: None,
            last_track_end: None,
            series: PlotSeries::default(),
            log: self.log.iter().cloned().collect(),
        };
        self.snapshot.send_replace(Arc::new(snapshot));
        let repaint = self.repaint.lock().unwrap().clone();
        if let Some(repaint) = repaint {
            repaint();
        }
    }

    fn log(&mut self, kind: LogKind, text: impl Into<String>) {
        if self.log.len() >= self.config.log_capacity {
            self.log.pop_front();
        }
        self.log.push_back(LogEntry {
            at: SystemTime::now(),
            kind,
            text: text.into(),
        });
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
