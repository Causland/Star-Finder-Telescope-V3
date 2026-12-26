//! The session with the telescope: one command link over TCP, idle pings, time sync and
//! telemetry and log lines, published as `SessionState` on a `watch` channel.

use crate::camera::live_view::{self, LiveViewFrame, LiveViewStats};
use crate::command_task::{CommandTask, Envelope};
use crate::datagrams::Datagrams;
use crate::framing::FrameError;
use crate::time_sync::TimeSyncEstimate;
use crate::{log_task, telemetry_task};
use starfinder_proto::{
    AzElAngle, AzElRate, Focus, ManualMove, ProtocolVersion, RejectReason, Response, Telemetry,
    focus, manual_move, request, response,
};
use std::net::SocketAddr;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, SystemTime};
use tokio::net::{TcpStream, UdpSocket};
use tokio::sync::{Notify, broadcast, mpsc, oneshot, watch};

/// Where a UDP stream of the telescope is received.
#[derive(Debug)]
pub enum UdpBind {
    /// Bind a new socket here (the port the telescope sends to).
    Addr(SocketAddr),
    /// Use a socket that is already bound (tests pass its port to the simulator).
    Socket(std::net::UdpSocket),
}

impl UdpBind {
    /// The bound socket; `what` names it in the error.
    async fn open(self, what: &str) -> std::io::Result<UdpSocket> {
        match self {
            UdpBind::Addr(addr) => UdpSocket::bind(addr).await.map_err(|error| {
                std::io::Error::new(
                    error.kind(),
                    format!("cannot bind the {what} socket {addr}: {error}"),
                )
            }),
            UdpBind::Socket(socket) => {
                socket.set_nonblocking(true)?;
                UdpSocket::from_std(socket)
            }
        }
    }

    /// The bound socket, for a stream the session can run without: a failure to bind `Addr` is
    /// explained, not an error. A socket the caller passed in stays strict.
    async fn open_optional(self, what: &str) -> std::io::Result<OptionalSocket> {
        let wanted = match &self {
            UdpBind::Addr(addr) => Some(*addr),
            UdpBind::Socket(_) => None,
        };
        match (self.open(what).await, wanted) {
            (Ok(socket), _) => {
                let addr = socket.local_addr()?;
                Ok(OptionalSocket {
                    socket: Some(socket),
                    addr,
                    error: None,
                })
            }
            (Err(error), Some(addr)) => Ok(OptionalSocket {
                socket: None,
                addr,
                error: Some(error.to_string()),
            }),
            (Err(error), None) => Err(error),
        }
    }
}

/// A UDP socket the session can run without.
struct OptionalSocket {
    socket: Option<UdpSocket>,
    /// Where it is, or was to be, bound.
    addr: SocketAddr,
    /// Why it is missing.
    error: Option<String>,
}

#[derive(Debug)]
pub struct SessionConfig {
    pub telescope: SocketAddr,
    pub telemetry: UdpBind,
    pub logs: UdpBind,
    pub live_view: UdpBind,
    /// Ping after this long without an exchange; well under the telescope's 3 s timeout.
    pub idle_ping: Duration,
    /// A response not arriving within this counts as a lost link: the request fails and
    /// the link is redialled. Also the connect timeout of every dial.
    pub request_timeout: Duration,
    /// A lost link is redialled this often, until it is back or the session is closed.
    pub reconnect_period: Duration,
}

impl Default for SessionConfig {
    fn default() -> Self {
        SessionConfig {
            telescope: SocketAddr::from(([192, 168, 4, 1], 8000)),
            telemetry: UdpBind::Addr(SocketAddr::from(([0, 0, 0, 0], 8001))),
            logs: UdpBind::Addr(SocketAddr::from(([0, 0, 0, 0], 8002))),
            live_view: UdpBind::Addr(SocketAddr::from(([0, 0, 0, 0], 8005))),
            idle_ping: Duration::from_secs(1),
            request_timeout: Duration::from_secs(2),
            reconnect_period: Duration::from_secs(1),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkState {
    Connected,
    /// The link dropped; the session redials every `reconnect_period`.
    Reconnecting {
        /// When the link was lost.
        since: SystemTime,
        /// Dials made so far, the one in progress included.
        attempts: u32,
        /// Why the link was lost.
        reason: String,
    },
    /// Closed for good: `close()`, every clone dropped, or a protocol mismatch.
    Closed {
        reason: String,
    },
}

/// The last time the link was lost and recovered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reconnect {
    /// How long the link was down.
    pub down_for: Duration,
    /// Whether the telescope rebooted meanwhile.
    pub rebooted: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct HelloInfo {
    pub protocol_version: u32,
    pub firmware_version: String,
}

/// A telemetry message and the laptop time it arrived.
#[derive(Clone, Debug, PartialEq)]
pub struct ReceivedTelemetry {
    pub message: Telemetry,
    pub received: SystemTime,
}

/// One log line from the telescope and the laptop time it arrived.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReceivedLogLine {
    pub text: String,
    /// The telescope cut the line to fit its limit.
    pub truncated: bool,
    pub received: SystemTime,
}

#[derive(Clone, Debug)]
pub struct SessionState {
    pub link: LinkState,
    pub hello: HelloInfo,
    pub time_sync: Option<TimeSyncEstimate>,
    pub clock_resets: u32,
    pub telemetry: Option<ReceivedTelemetry>,
    /// Set after a telescope reboot until the first datagram of the new boot arrives: only
    /// telemetry stamped at or before this clock estimate (plus a second) is taken, so a
    /// datagram from before the drop, still in flight, does not pass for current.
    pub(crate) telemetry_after_reboot: Option<TimeSyncEstimate>,
    pub telemetry_count: u64,
    pub telemetry_decode_errors: u64,
    /// Failed receives on the telemetry socket; telemetry goes stale while they last.
    pub telemetry_receive_errors: u64,
    /// Datagrams dropped for being older than the telemetry already held (reordered).
    pub telemetry_out_of_order: u64,
    /// Log datagrams that did not decode.
    pub log_decode_errors: u64,
    /// Why the log socket could not be bound: the session runs without log lines.
    pub log_bind_error: Option<String>,
    /// Live-view frames completed and lost.
    pub live_view: LiveViewStats,
    /// Live-view datagrams that did not decode.
    pub live_view_decode_errors: u64,
    /// Why the live-view socket could not be bound: the session runs without live view.
    pub live_view_bind_error: Option<String>,
    /// Times the link was lost and recovered.
    pub reconnects: u32,
    pub last_reconnect: Option<Reconnect>,
}

impl SessionState {
    pub(crate) fn new() -> Self {
        SessionState {
            link: LinkState::Connected,
            hello: HelloInfo::default(),
            time_sync: None,
            clock_resets: 0,
            telemetry: None,
            telemetry_after_reboot: None,
            telemetry_count: 0,
            telemetry_decode_errors: 0,
            telemetry_receive_errors: 0,
            telemetry_out_of_order: 0,
            log_decode_errors: 0,
            log_bind_error: None,
            live_view: LiveViewStats::default(),
            live_view_decode_errors: 0,
            live_view_bind_error: None,
            reconnects: 0,
            last_reconnect: None,
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum SessionError {
    #[error("i/o error: {0}")]
    Io(#[from] std::io::Error),
    #[error("{0}")]
    Frame(#[from] FrameError),
    #[error("telescope speaks protocol version {telescope}, expected {}", ProtocolVersion::Current as u32)]
    ProtocolMismatch { telescope: u32 },
    #[error("unexpected reply from the telescope")]
    UnexpectedReply,
    #[error("Hello is sent by the session itself, on every connect and redial")]
    HelloNotAllowed,
    #[error("rejected: {}", refusal_text(*reason, detail))]
    Rejected {
        reason: RejectReason,
        detail: String,
    },
    #[error("the telescope did not answer in time")]
    Timeout,
    #[error("reconnecting to the telescope")]
    Reconnecting,
    #[error("session closed: {reason}")]
    Closed { reason: String },
}

/// Why the telescope refused a request, as shown: the reason, then its detail if it gave one.
pub(crate) fn refusal_text(reason: RejectReason, detail: &str) -> String {
    if detail.is_empty() {
        format!("{reason:?}")
    } else {
        format!("{reason:?}: {detail}")
    }
}

/// Shared by every clone; dropping the last clone stops the session. A running track
/// holds a clone until it ends.
struct Shared {
    state: watch::Receiver<SessionState>,
    samples: broadcast::Sender<ReceivedTelemetry>,
    logs: broadcast::Sender<ReceivedLogLine>,
    live_view: watch::Receiver<Option<LiveViewFrame>>,
    telemetry_addr: SocketAddr,
    log_addr: SocketAddr,
    live_view_addr: SocketAddr,
    shutdown: Arc<Notify>,
    /// Its sender lives as long as the command task: closed means fully stopped.
    finished: watch::Receiver<()>,
    /// Set while a tracker runs on this session: one at a time.
    tracking: Arc<AtomicBool>,
    /// A stop asked for while reconnecting; see `Session::stop_when_reconnected`.
    pending_stop: PendingStop,
}

/// Whether a stop is waiting for the next reconnect. The lock makes "the link is down, so
/// record it" and "the link is back, so take it" one step each: a stop is never recorded
/// just after the reconnect looked, and so lost.
#[derive(Clone, Default)]
pub(crate) struct PendingStop(Arc<Mutex<bool>>);

impl PendingStop {
    /// Holds the lock; the guard's value is whether a stop is pending.
    pub(crate) fn lock(&self) -> std::sync::MutexGuard<'_, bool> {
        self.0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

/// A connected telescope. Cheap to clone; every clone sends through the same link,
/// one request at a time.
#[derive(Clone)]
pub struct Session {
    commands: mpsc::Sender<Envelope>,
    shared: Arc<Shared>,
}

/// A `Session` that does not keep it open; `upgrade` gives the session while some
/// clone still holds it.
#[derive(Clone)]
pub(crate) struct WeakSession {
    commands: mpsc::WeakSender<Envelope>,
    shared: Weak<Shared>,
}

impl WeakSession {
    pub(crate) fn upgrade(&self) -> Option<Session> {
        Some(Session {
            commands: self.commands.upgrade()?,
            shared: self.shared.upgrade()?,
        })
    }
}

const COMMAND_QUEUE: usize = 32;

/// How often a stop asked for while the link is down is offered to the session again.
pub(crate) const STOP_RETRY: Duration = Duration::from_millis(50);

/// Samples a telemetry subscriber may fall behind by before it loses the oldest.
pub const TELEMETRY_SAMPLES_CAPACITY: usize = 1024;

/// Log lines a subscriber may fall behind by before it loses the oldest.
pub const LOG_LINES_CAPACITY: usize = 1024;

impl Session {
    /// Binds telemetry and logs, connects, and exchanges Hello. A telemetry bind failure
    /// makes no TCP connection. A log bind failure on `UdpBind::Addr` does not: the session
    /// runs without log lines and `SessionState::log_bind_error` says why. The live-view
    /// socket is treated the same (`SessionState::live_view_bind_error`).
    pub async fn connect(config: SessionConfig) -> Result<Session, SessionError> {
        let telemetry_socket = config.telemetry.open("telemetry").await?;
        // A busy log port must not make the telescope uncommandable: the session runs
        // without log lines and says why.
        let logs_at = config.logs.open_optional("log").await?;
        let live_view_at = config.live_view.open_optional("live-view").await?;
        let stream =
            tokio::time::timeout(config.request_timeout, TcpStream::connect(config.telescope))
                .await
                .map_err(|_| SessionError::Timeout)??;
        stream.set_nodelay(true)?;

        let (state_tx, state_rx) = watch::channel(SessionState::new());
        let pending_stop = PendingStop::default();
        let mut task = CommandTask::new(
            stream,
            config.telescope,
            config.idle_ping,
            config.request_timeout,
            config.reconnect_period,
            state_tx,
            pending_stop.clone(),
        );
        let hello = task.hello().await?;
        task.state().send_modify(|state| {
            state.hello = HelloInfo {
                protocol_version: hello.protocol_version,
                firmware_version: hello.firmware_version,
            }
        });

        // Datagrams that arrived since the bind wait in the socket's buffer.
        let telescope_ip = config.telescope.ip();
        let telemetry_addr = telemetry_socket.local_addr()?;
        let (samples, _) = broadcast::channel(TELEMETRY_SAMPLES_CAPACITY);
        let telemetry = telemetry_task::spawn(
            Datagrams::new(telemetry_socket, telescope_ip),
            task.state().clone(),
            samples.clone(),
        );
        task.stop_on_close(telemetry);

        // Like telemetry, one log task for the session's life: a redial changes nothing.
        // Without a socket there is no task; the channel stays valid and never sends.
        let (logs, _) = broadcast::channel(LOG_LINES_CAPACITY);
        if let Some(socket) = logs_at.socket {
            let datagrams = Datagrams::new(socket, telescope_ip);
            let log = log_task::spawn(datagrams, task.state().clone(), logs.clone());
            task.stop_on_close(log);
        }
        let (frames, live_view) = watch::channel(None);
        if let Some(socket) = live_view_at.socket {
            let datagrams = Datagrams::new(socket, telescope_ip);
            let receiver = live_view::spawn(datagrams, task.state().clone(), frames);
            task.stop_on_close(receiver);
        }
        task.state().send_modify(|state| {
            state.log_bind_error = logs_at.error;
            state.live_view_bind_error = live_view_at.error;
        });

        let (commands, receiver) = mpsc::channel(COMMAND_QUEUE);
        let shutdown = Arc::new(Notify::new());
        let (finished_tx, finished) = watch::channel(());
        tokio::spawn(task.run(receiver, shutdown.clone(), finished_tx));
        Ok(Session {
            commands,
            shared: Arc::new(Shared {
                state: state_rx,
                samples,
                logs,
                live_view,
                telemetry_addr,
                log_addr: logs_at.addr,
                live_view_addr: live_view_at.addr,
                shutdown,
                finished,
                tracking: Arc::new(AtomicBool::new(false)),
                pending_stop,
            }),
        })
    }

    /// Sends one request and waits for its response. A `Rejected` result becomes
    /// `SessionError::Rejected`.
    ///
    /// Requests from all clones are queued and sent one at a time. `request_timeout`
    /// counts from when this request goes on the wire, not from this call: time waiting
    /// behind other requests is extra (at worst the queue length times the timeout).
    /// Once queued, a request is not cancelled by dropping this future: it is still sent,
    /// and the telescope still acts on it (a `ManualMove` still moves the mount).
    pub async fn request(&self, command: request::Command) -> Result<Response, SessionError> {
        if matches!(command, request::Command::Hello(_)) {
            return Err(SessionError::HelloNotAllowed);
        }
        if let Some(error) = self.link_error() {
            return Err(error);
        }
        let (reply, response) = oneshot::channel();
        self.commands
            .send((command, reply))
            .await
            .map_err(|_| self.closed_error_or_unknown())?;
        let response = response
            .await
            .map_err(|_| self.closed_error_or_unknown())??;
        check_rejected(response)
    }

    pub async fn manual_rate(&self, az_deg_s: f32, el_deg_s: f32) -> Result<(), SessionError> {
        self.manual(manual_move::Move::Rate(AzElRate { az_deg_s, el_deg_s }))
            .await
    }

    pub async fn manual_go_to(&self, az_deg: f32, el_deg: f32) -> Result<(), SessionError> {
        self.manual(manual_move::Move::GoTo(AzElAngle { az_deg, el_deg }))
            .await
    }

    pub async fn manual_stop(&self) -> Result<(), SessionError> {
        self.manual(manual_move::Move::Stop(manual_move::Stop {}))
            .await
    }

    /// Sends one `Focus` command (a go-to or a jog of the focus axis). Returns the reply's
    /// `telescope_time_us`: the control tick that took the command, so telemetry stamped
    /// earlier does not show its effect yet.
    pub async fn focus(&self, move_: focus::Move) -> Result<u64, SessionError> {
        let response = self
            .request(request::Command::Focus(Focus {
                r#move: Some(move_),
            }))
            .await?;
        let accepted_at_us = response.telescope_time_us;
        expect_accepted(response)?;
        Ok(accepted_at_us)
    }

    async fn manual(&self, r#move: manual_move::Move) -> Result<(), SessionError> {
        let response = self
            .request(request::Command::ManualMove(ManualMove {
                r#move: Some(r#move),
            }))
            .await?;
        expect_accepted(response)
    }

    /// The latest state; `changed()` / `wait_for()` follow updates.
    pub fn state(&self) -> watch::Receiver<SessionState> {
        self.shared.state.clone()
    }

    /// Every telemetry sample accepted from now on, in the order accepted. A receiver that
    /// falls more than `TELEMETRY_SAMPLES_CAPACITY` behind gets `RecvError::Lagged(n)`
    /// with the count it missed, then carries on.
    pub fn telemetry_samples(&self) -> broadcast::Receiver<ReceivedTelemetry> {
        self.shared.samples.subscribe()
    }

    /// Every log line received from now on, in the order received; kept across reconnects.
    /// A receiver that falls more than `LOG_LINES_CAPACITY` behind gets
    /// `RecvError::Lagged(n)` with the count it missed, then carries on.
    pub fn log_lines(&self) -> broadcast::Receiver<ReceivedLogLine> {
        self.shared.logs.subscribe()
    }

    /// While the link is being redialled, records that a stop is wanted and returns `true`:
    /// after the next `Hello` the session sends `TrajectoryAbort`, a manual stop, then a
    /// focus stop (`Focus` with a zero jog) before any other command. A rejected focus
    /// stop (such as `WRONG_MODE`) does not fail the queued stop; a link error does, and
    /// the whole stop is queued again for the next redial. Otherwise does nothing and returns `false`.
    ///
    /// On `false` the stop is not queued, and the caller must still get it sent: send it
    /// directly (`TrajectoryAbort`, then a manual stop; a focus stop only when focus may
    /// be moving). If that fails with
    /// `Reconnecting`, or the link is not `Connected` (the drop is not yet published),
    /// call this again about every 50 ms until it returns `true` or a direct stop
    /// succeeds. A `Closed` link needs nothing: the telescope runs out its buffer and
    /// holds.
    pub fn stop_when_reconnected(&self) -> bool {
        let mut pending = self.shared.pending_stop.lock();
        let reconnecting = matches!(
            self.shared.state.borrow().link,
            LinkState::Reconnecting { .. }
        );
        if reconnecting {
            *pending = true;
        }
        reconnecting
    }

    /// Gets a stop out by the rule of `stop_when_reconnected`: sends it with `send` while the
    /// link is not being redialled, and has the session send it after the next `Hello`
    /// while it is; a send that fails as `is_reconnecting` says, or a link not yet shown
    /// down, is offered to the session again every `STOP_RETRY` until it takes it or a
    /// send gets through. Any other outcome of `send` is returned as is.
    pub(crate) async fn stop_or_queue<E, F>(
        &self,
        mut send: impl FnMut() -> F,
        is_reconnecting: impl Fn(&E) -> bool,
    ) -> Result<(), E>
    where
        F: std::future::Future<Output = Result<(), E>>,
    {
        loop {
            let reconnecting = matches!(
                self.shared.state.borrow().link,
                LinkState::Reconnecting { .. }
            );
            if !reconnecting {
                match send().await {
                    Err(error) if is_reconnecting(&error) => {}
                    result => return result,
                }
            }
            if self.stop_when_reconnected() {
                return Ok(());
            }
            tokio::time::sleep(STOP_RETRY).await;
        }
    }

    /// Where telemetry is received.
    pub fn telemetry_addr(&self) -> SocketAddr {
        self.shared.telemetry_addr
    }

    /// Where log lines are received.
    pub fn log_addr(&self) -> SocketAddr {
        self.shared.log_addr
    }

    /// The latest complete live-view frame, none before the first; kept across reconnects.
    pub fn live_view_frames(&self) -> watch::Receiver<Option<LiveViewFrame>> {
        self.shared.live_view.clone()
    }

    /// Where live-view frames are received.
    pub fn live_view_addr(&self) -> SocketAddr {
        self.shared.live_view_addr
    }

    /// Closes the link for every clone and waits for the command task to finish; the
    /// telemetry, log and live-view sockets are free when this returns. Dropping the last clone also
    /// closes the session, but without waiting: to reconnect on the same telemetry or log
    /// port, `close()` first. A running track holds a clone (see `Session::track`), so dropping every
    /// other handle does not close the session while it runs; `close()` does, at once,
    /// and the track ends as `LinkClosed`.
    pub async fn close(self) {
        self.shared.shutdown.notify_one();
        let mut finished = self.shared.finished.clone();
        // No value is ever sent: this returns once the command task drops the sender.
        while finished.changed().await.is_ok() {}
    }

    pub(crate) fn downgrade(&self) -> WeakSession {
        WeakSession {
            commands: self.commands.downgrade(),
            shared: Arc::downgrade(&self.shared),
        }
    }

    /// Set while a tracker runs on this session.
    pub(crate) fn tracking(&self) -> &Arc<AtomicBool> {
        &self.shared.tracking
    }

    /// Why requests fail now, if they do.
    fn link_error(&self) -> Option<SessionError> {
        match &self.shared.state.borrow().link {
            LinkState::Closed { reason } => Some(SessionError::Closed {
                reason: reason.clone(),
            }),
            LinkState::Reconnecting { .. } => Some(SessionError::Reconnecting),
            LinkState::Connected => None,
        }
    }

    fn closed_error_or_unknown(&self) -> SessionError {
        self.link_error().unwrap_or_else(|| SessionError::Closed {
            reason: "command task ended".into(),
        })
    }
}

pub(crate) fn check_rejected(response: Response) -> Result<Response, SessionError> {
    match response.result {
        Some(response::Result::Rejected(rejected)) => Err(SessionError::Rejected {
            reason: rejected.reason(),
            detail: rejected.detail,
        }),
        _ => Ok(response),
    }
}

pub(crate) fn expect_accepted(response: Response) -> Result<(), SessionError> {
    match response.result {
        Some(response::Result::Accepted(_)) => Ok(()),
        _ => Err(SessionError::UnexpectedReply),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{
        FIRMWARE, connect_fake, connected, send_log_to, send_telemetry, test_config, wait_state,
    };
    use starfinder_proto::{
        AzElRate, ClearFault, Hello, LogLine, ManualMove, Message, Mode, RejectReason, Rejected,
        Telemetry, manual_move, request, response,
    };
    use std::net::SocketAddr;
    use std::time::{Duration, SystemTime};
    use tokio::net::TcpListener;
    use tokio::time::{Instant, timeout};

    async fn wait_reconnecting(session: &Session, within: Duration) -> SessionState {
        wait_state(session, within, |s| {
            matches!(s.link, LinkState::Reconnecting { .. })
        })
        .await
    }

    async fn wait_closed(session: &Session, within: Duration) {
        let mut state = session.state();
        timeout(
            within,
            state.wait_for(|s| matches!(s.link, LinkState::Closed { .. })),
        )
        .await
        .expect("session did not close in time")
        .unwrap();
    }

    fn line(text: &str, truncated: bool) -> LogLine {
        LogLine {
            text: text.to_string(),
            truncated,
        }
    }

    #[tokio::test]
    async fn log_lines_reach_the_subscriber() {
        let (session, _fake) = connected().await;
        let mut lines = session.log_lines();
        let port = session.log_addr().port();
        send_log_to(port, "127.0.0.1", line("I (10) event: mode hold", false)).await;
        send_log_to(port, "127.0.0.1", line("W (20) event: limit hit", false)).await;
        send_log_to(port, "127.0.0.1", line("cut off", true)).await;
        let mut received = Vec::new();
        for _ in 0..3 {
            received.push(
                timeout(Duration::from_secs(2), lines.recv())
                    .await
                    .expect("log line did not arrive")
                    .unwrap(),
            );
        }
        let texts: Vec<_> = received.iter().map(|l| l.text.as_str()).collect();
        assert_eq!(
            texts,
            [
                "I (10) event: mode hold",
                "W (20) event: limit hit",
                "cut off"
            ]
        );
        let truncated: Vec<_> = received.iter().map(|l| l.truncated).collect();
        assert_eq!(truncated, [false, false, true]);
    }

    #[tokio::test]
    async fn undecodable_log_datagram_is_counted() {
        let (session, _fake) = connected().await;
        let to = SocketAddr::from(([127, 0, 0, 1], session.log_addr().port()));
        let socket = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        // A truncated length-delimited field cannot decode as a `LogLine`.
        socket.send_to(&[0x0a, 0x7f, b'x'], to).await.unwrap();
        let state = wait_state(&session, Duration::from_secs(2), |s| {
            s.log_decode_errors == 1
        })
        .await;
        assert_eq!(state.log_decode_errors, 1);
    }

    #[tokio::test]
    async fn log_from_another_ip_is_ignored() {
        let (session, _fake) = connected().await;
        let mut lines = session.log_lines();
        let port = session.log_addr().port();
        send_log_to(port, "127.0.0.2", line("from a stranger", false)).await;
        send_log_to(port, "127.0.0.1", line("from the telescope", false)).await;
        let first = timeout(Duration::from_secs(2), lines.recv())
            .await
            .expect("log line did not arrive")
            .unwrap();
        assert_eq!(first.text, "from the telescope");
        assert_eq!(session.state().borrow().log_decode_errors, 0);
    }

    #[tokio::test]
    async fn log_channel_survives_a_reconnect_and_frees_its_port_on_close() {
        let (session, fake) = connected().await;
        let mut lines = session.log_lines();
        let port = session.log_addr().port();
        drop(fake);
        wait_reconnecting(&session, Duration::from_secs(2)).await;
        send_log_to(port, "127.0.0.1", line("while down", false)).await;
        let received = timeout(Duration::from_secs(2), lines.recv())
            .await
            .expect("log line did not arrive while reconnecting")
            .unwrap();
        assert_eq!(received.text, "while down");
        session.close().await;
        std::net::UdpSocket::bind(("127.0.0.1", port)).expect("log port freed by close");
    }

    #[tokio::test]
    async fn a_busy_log_port_does_not_stop_the_session() {
        let held = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let busy = held.local_addr().unwrap();
        let (session, mut fake, _) = connect_fake(
            |telescope| SessionConfig {
                logs: UdpBind::Addr(busy),
                ..test_config(telescope)
            },
            1,
        )
        .await;
        let session = session.expect("connects without the log port");
        let reason = session.state().borrow().log_bind_error.clone();
        let reason = reason.expect("the reason is recorded");
        assert!(reason.contains(&busy.to_string()), "{reason}");
        // Lines never come, but the subscription is valid and commands work.
        let _lines = session.log_lines();
        let stop = tokio::spawn({
            let session = session.clone();
            async move { session.manual_stop().await }
        });
        assert!(fake.read_request().await.is_some());
        fake.accept().await;
        stop.await.unwrap().unwrap();
        // A bound log port records no error.
        let (healthy, _fake) = connected().await;
        assert_eq!(healthy.state().borrow().log_bind_error, None);
    }

    #[tokio::test]
    async fn connect_sends_hello_first_and_records_versions() {
        let (session, _fake, hello) = connect_fake(test_config, 1).await;
        let session = session.unwrap();
        assert_eq!(
            hello.command,
            Some(request::Command::Hello(Hello {
                protocol_version: 1
            }))
        );
        let state = session.state().borrow().clone();
        assert_eq!(
            state.hello,
            HelloInfo {
                protocol_version: 1,
                firmware_version: FIRMWARE.into()
            }
        );
        assert_eq!(state.link, LinkState::Connected);
        assert!(state.time_sync.is_some());
    }

    #[tokio::test]
    async fn protocol_mismatch_fails_connect() {
        let (session, _fake, _) = connect_fake(test_config, 2).await;
        assert!(matches!(
            session,
            Err(SessionError::ProtocolMismatch { telescope: 2 })
        ));
    }

    #[tokio::test]
    async fn manual_rate_sends_rate_and_accepts() {
        let (session, mut fake) = connected().await;
        let telescope = async {
            let command = fake.next_command().await;
            fake.accept().await;
            command
        };
        let (result, command) = tokio::join!(session.manual_rate(10.0, 0.0), telescope);
        result.unwrap();
        assert_eq!(
            command,
            request::Command::ManualMove(ManualMove {
                r#move: Some(manual_move::Move::Rate(AzElRate {
                    az_deg_s: 10.0,
                    el_deg_s: 0.0
                }))
            })
        );
    }

    #[tokio::test]
    async fn rejection_surfaces_reason_and_detail() {
        let (session, mut fake) = connected().await;
        let telescope = async {
            fake.next_command().await;
            fake.reply(response::Result::Rejected(Rejected {
                reason: RejectReason::NotInFault as i32,
                detail: "x".into(),
            }))
            .await;
        };
        let (result, ()) = tokio::join!(
            session.request(request::Command::ClearFault(ClearFault {})),
            telescope
        );
        match result {
            Err(SessionError::Rejected { reason, detail }) => {
                assert_eq!(reason, RejectReason::NotInFault);
                assert_eq!(detail, "x");
            }
            other => panic!("expected Rejected, got {other:?}"),
        }
    }

    #[test]
    fn every_error_says_why_the_telescope_refused() {
        let rejected = |detail: &str| SessionError::Rejected {
            reason: RejectReason::CameraBusy,
            detail: detail.into(),
        };
        let texts = |detail| {
            [
                rejected(detail).to_string(),
                crate::camera::CameraError::from(rejected(detail)).to_string(),
                crate::ota::OtaError::from(rejected(detail)).to_string(),
                crate::focus::FocusError::from(rejected(detail)).to_string(),
            ]
        };
        assert_eq!(
            texts("a photo is being taken"),
            [
                "rejected: CameraBusy: a photo is being taken",
                "the telescope refused: CameraBusy: a photo is being taken",
                "the telescope refused the update: CameraBusy: a photo is being taken",
                "the telescope refused the focus move: CameraBusy: a photo is being taken",
            ]
        );
        assert_eq!(texts("")[0], "rejected: CameraBusy");
    }

    #[tokio::test]
    async fn hello_through_request_is_refused_locally() {
        let (session, mut fake) = connected().await;
        let result = session
            .request(request::Command::Hello(Hello {
                protocol_version: 1,
            }))
            .await;
        assert!(matches!(result, Err(SessionError::HelloNotAllowed)));
        assert!(
            timeout(Duration::from_millis(250), fake.next_command())
                .await
                .is_err(),
            "the fake telescope received a request"
        );
    }

    #[tokio::test]
    async fn idle_link_sends_pings() {
        let (_session, mut fake) = connected().await;
        let deadline = Instant::now() + Duration::from_millis(350);
        let mut pings = 0;
        while let Ok(Some(request)) = tokio::time::timeout_at(deadline, fake.read_request()).await {
            assert!(matches!(request.command, Some(request::Command::Ping(_))));
            pings += 1;
            fake.accept().await;
        }
        assert!(pings >= 2, "only {pings} pings in 350 ms");
    }

    #[tokio::test]
    async fn request_times_out_and_reconnects() {
        let (session, _fake) = connected().await;
        let start = Instant::now();
        let result = session
            .request(request::Command::ClearFault(ClearFault {}))
            .await;
        let elapsed = start.elapsed();
        assert!(
            matches!(result, Err(SessionError::Reconnecting)),
            "{result:?}"
        );
        assert!(
            elapsed >= Duration::from_millis(300) && elapsed < Duration::from_millis(600),
            "timed out after {elapsed:?}"
        );
        assert!(matches!(
            session.state().borrow().link,
            LinkState::Reconnecting { .. }
        ));
        assert!(matches!(
            session.manual_stop().await,
            Err(SessionError::Reconnecting)
        ));
    }

    #[tokio::test]
    async fn peer_close_while_idle_is_noticed() {
        let (session, fake) = connected().await;
        drop(fake);
        wait_reconnecting(&session, Duration::from_millis(50)).await;
    }

    #[tokio::test]
    async fn unsolicited_bytes_close_the_session() {
        let (session, mut fake) = connected().await;
        fake.accept().await;
        wait_reconnecting(&session, Duration::from_millis(50)).await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn every_close_waits_for_the_session_to_end() {
        let (session, _fake) = connected().await;
        let addr = session.telemetry_addr();
        // A request the fake never answers keeps the command task busy for request_timeout.
        let pending = {
            let session = session.clone();
            tokio::spawn(async move {
                session
                    .request(request::Command::ClearFault(ClearFault {}))
                    .await
            })
        };
        tokio::time::sleep(Duration::from_millis(20)).await;
        let first = tokio::spawn(session.clone().close());
        tokio::time::sleep(Duration::from_millis(20)).await;
        session.close().await;
        tokio::net::UdpSocket::bind(addr)
            .await
            .expect("a second close() returned while the session was still running");
        first.await.unwrap();
        let _ = pending.await.unwrap();
    }

    #[tokio::test]
    async fn close_marks_the_session_closed() {
        let (session, _fake) = connected().await;
        let state = session.state();
        session.clone().close().await;
        assert!(matches!(state.borrow().link, LinkState::Closed { .. }));
        assert!(matches!(
            session.manual_stop().await,
            Err(SessionError::Closed { .. })
        ));
    }

    fn telemetry(time_us: u64) -> Vec<u8> {
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            ..Default::default()
        }
        .encode_to_vec()
    }

    async fn send_datagram(to: SocketAddr, bytes: &[u8]) {
        let socket = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        socket.send_to(bytes, to).await.unwrap();
    }

    #[tokio::test]
    async fn telemetry_updates_state() {
        let (session, _fake) = connected().await;
        let port = session.telemetry_addr().port();
        let to = SocketAddr::from(([127, 0, 0, 1], port));
        for n in 1..=3 {
            send_datagram(to, &telemetry(n)).await;
        }
        let state = wait_state(&session, Duration::from_secs(1), |s| s.telemetry_count == 3).await;
        let latest = state.telemetry.unwrap();
        assert_eq!(latest.message.telescope_time_us, 3);
        assert_eq!(latest.message.mode(), Mode::Hold);
        let age = SystemTime::now().duration_since(latest.received).unwrap();
        assert!(age < Duration::from_secs(1), "received {age:?} ago");
    }

    fn sample(time_us: u64) -> Telemetry {
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            ..Default::default()
        }
    }

    #[tokio::test]
    async fn telemetry_samples_delivers_every_sample_in_order() {
        let (session, _fake) = connected().await;
        let mut samples = session.telemetry_samples();
        for n in 1..=200 {
            send_telemetry(&session, sample(n)).await;
        }
        for n in 1..=200 {
            let received = timeout(Duration::from_secs(1), samples.recv())
                .await
                .expect("sample missing")
                .unwrap();
            assert_eq!(received.message.telescope_time_us, n);
        }
    }

    #[tokio::test]
    async fn telemetry_samples_reports_lag() {
        let (session, _fake) = connected().await;
        let mut samples = session.telemetry_samples();
        for n in 1..=1100 {
            send_telemetry(&session, sample(n)).await;
        }
        wait_state(&session, Duration::from_secs(2), |s| {
            s.telemetry_count == 1100
        })
        .await;
        assert_eq!(
            samples.recv().await,
            Err(tokio::sync::broadcast::error::RecvError::Lagged(76))
        );
        assert_eq!(samples.recv().await.unwrap().message.telescope_time_us, 77);
    }

    #[tokio::test]
    async fn undecodable_telemetry_is_counted() {
        let (session, _fake) = connected().await;
        let to = SocketAddr::from(([127, 0, 0, 1], session.telemetry_addr().port()));
        send_datagram(to, &[0xff, 0xff, 0xff]).await;
        let state = wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry_decode_errors == 1
        })
        .await;
        assert_eq!(state.telemetry_count, 0);
        assert_eq!(state.link, LinkState::Connected);
    }

    #[tokio::test]
    async fn telemetry_bind_in_use_fails_connect() {
        let taken = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let mut config = test_config(listener.local_addr().unwrap());
        config.telemetry = UdpBind::Addr(taken.local_addr().unwrap());
        let result = Session::connect(config).await;
        let port = taken.local_addr().unwrap().port().to_string();
        match result {
            Err(error @ SessionError::Io(_)) => {
                let message = error.to_string();
                assert!(
                    message.contains("telemetry") && message.contains(&port),
                    "bind error does not name the telemetry bind: {message}"
                );
            }
            other => panic!("expected Io, got {:?}", other.err()),
        }
        assert!(
            timeout(Duration::from_millis(100), listener.accept())
                .await
                .is_err(),
            "connect made a TCP connection despite the bind failure"
        );
    }

    #[tokio::test]
    async fn prebound_socket_is_used() {
        let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let to = socket.local_addr().unwrap();
        let (session, _fake, _) = connect_fake(
            move |telescope| SessionConfig {
                telemetry: UdpBind::Socket(socket),
                ..test_config(telescope)
            },
            1,
        )
        .await;
        let session = session.unwrap();
        assert_eq!(session.telemetry_addr(), to);
        send_datagram(to, &telemetry(7)).await;
        wait_state(&session, Duration::from_secs(1), |s| s.telemetry_count == 1).await;
    }

    #[tokio::test]
    async fn telemetry_stops_when_the_session_closes() {
        let (session, _fake) = connected().await;
        let to = SocketAddr::from(([127, 0, 0, 1], session.telemetry_addr().port()));
        let state = session.state();
        session.close().await;
        // The socket is released once the telemetry task is stopped.
        tokio::net::UdpSocket::bind(to)
            .await
            .expect("telemetry socket still bound after close");
        assert_eq!(state.borrow().telemetry_count, 0);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn telemetry_socket_is_free_once_closed_is_published() {
        for attempt in 0..20 {
            let (session, fake) = connected().await;
            let addr = session.telemetry_addr();
            drop(fake);
            wait_reconnecting(&session, Duration::from_secs(1)).await;
            session.close().await;
            if let Err(error) = tokio::net::UdpSocket::bind(addr).await {
                panic!("attempt {attempt}: telemetry socket still bound after Closed: {error}");
            }
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn telemetry_socket_is_free_when_a_request_fails() {
        for attempt in 0..5 {
            let (session, _fake) = connected().await;
            let addr = session.telemetry_addr();
            let result = session
                .request(request::Command::ClearFault(ClearFault {}))
                .await;
            assert!(
                matches!(result, Err(SessionError::Reconnecting)),
                "{result:?}"
            );
            session.close().await;
            if let Err(error) = tokio::net::UdpSocket::bind(addr).await {
                panic!("attempt {attempt}: telemetry socket still bound after the error: {error}");
            }
        }
    }

    /// A session connected to a fake telescope whose listener stays open for redials.
    async fn connected_with_listener() -> (Session, crate::test_support::Fake, TcpListener) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let config = test_config(listener.local_addr().unwrap());
        let (session, (fake, _)) = tokio::join!(
            Session::connect(config),
            crate::test_support::accept_fake(&listener, 1)
        );
        (session.unwrap(), fake, listener)
    }

    #[tokio::test]
    async fn drop_enters_reconnecting_then_reconnects() {
        let (session, fake, listener) = connected_with_listener().await;
        // The new boot's clock must not read lower than the old one's last stamp.
        let clock_us = fake.clock_us + 100_000;
        drop(fake);
        let state = wait_reconnecting(&session, Duration::from_secs(1)).await;
        assert!(
            matches!(state.link, LinkState::Reconnecting { attempts, .. } if attempts >= 1),
            "{:?}",
            state.link
        );
        let (_fake, hello) = timeout(
            Duration::from_secs(1),
            crate::test_support::accept_fake_at(&listener, 1, clock_us),
        )
        .await
        .expect("no redial");
        assert!(matches!(hello.command, Some(request::Command::Hello(_))));
        let state = wait_state(&session, Duration::from_secs(1), |s| {
            s.link == LinkState::Connected
        })
        .await;
        assert_eq!(state.reconnects, 1);
        let reconnect = state.last_reconnect.unwrap();
        assert!(reconnect.down_for > Duration::ZERO);
        assert!(!reconnect.rebooted);
    }

    #[tokio::test]
    async fn request_while_reconnecting_fails_with_reconnecting() {
        let (session, fake, _listener) = connected_with_listener().await;
        drop(fake);
        wait_reconnecting(&session, Duration::from_secs(1)).await;
        let error = session
            .request(request::Command::ClearFault(ClearFault {}))
            .await
            .unwrap_err();
        assert!(matches!(error, SessionError::Reconnecting), "{error:?}");
        assert_eq!(error.to_string(), "reconnecting to the telescope");
    }

    #[tokio::test]
    async fn queued_and_in_flight_requests_fail_with_reconnecting() {
        let (session, mut fake, _listener) = connected_with_listener().await;
        let ask = |session: Session| {
            tokio::spawn(async move {
                session
                    .request(request::Command::ClearFault(ClearFault {}))
                    .await
            })
        };
        let in_flight = ask(session.clone());
        // The first request is on the wire and never answered.
        fake.next_command().await;
        let queued = ask(session.clone());
        tokio::time::sleep(Duration::from_millis(20)).await;
        drop(fake);
        for result in [in_flight.await.unwrap(), queued.await.unwrap()] {
            assert!(
                matches!(result, Err(SessionError::Reconnecting)),
                "{result:?}"
            );
        }
    }

    /// A caller that looks at the link after its request failed with `Reconnecting` sees the
    /// drop: it is published before the failure is sent. The request is polled in a busy
    /// loop on its own thread, so the failure is seen the moment it is sent.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn reconnecting_is_published_before_the_in_flight_request_fails() {
        let (session, mut fake, _listener) = connected_with_listener().await;
        let mut seen = session.state();
        seen.borrow_and_update();
        let in_flight = {
            let session = session.clone();
            std::thread::spawn(move || {
                let request = session.request(request::Command::ClearFault(ClearFault {}));
                let mut request = std::pin::pin!(request);
                let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                let give_up = std::time::Instant::now() + Duration::from_secs(5);
                while std::time::Instant::now() < give_up {
                    if let std::task::Poll::Ready(result) = request.as_mut().poll(&mut cx) {
                        // Whether anything was published before the failure.
                        return Some((result, seen.has_changed().unwrap()));
                    }
                }
                None
            })
        };
        fake.next_command().await;
        drop(fake);
        let (result, published) = tokio::task::spawn_blocking(move || in_flight.join())
            .await
            .unwrap()
            .unwrap()
            .expect("the request never failed");
        assert!(
            matches!(result, Err(SessionError::Reconnecting)),
            "{result:?}"
        );
        assert!(published, "failed before the drop was published");
        assert!(matches!(
            session.state().borrow().link,
            LinkState::Reconnecting { .. }
        ));
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn close_while_reconnecting_stops_retrying() {
        let (session, fake, listener) = connected_with_listener().await;
        let addr = session.telemetry_addr();
        drop(fake);
        drop(listener);
        wait_reconnecting(&session, Duration::from_secs(1)).await;
        let state = session.state();
        timeout(Duration::from_secs(1), session.close())
            .await
            .expect("close() did not return");
        assert!(matches!(state.borrow().link, LinkState::Closed { .. }));
        tokio::net::UdpSocket::bind(addr)
            .await
            .expect("telemetry port still bound");
    }

    #[tokio::test]
    async fn reconnect_with_other_protocol_closes_for_good() {
        let (session, fake, listener) = connected_with_listener().await;
        drop(fake);
        let (_fake, _) = crate::test_support::accept_fake(&listener, 2).await;
        wait_closed(&session, Duration::from_secs(1)).await;
        let LinkState::Closed { reason } = session.state().borrow().link.clone() else {
            unreachable!()
        };
        assert!(reason.contains("protocol version 2"), "{reason}");
        assert!(
            timeout(Duration::from_secs(3), listener.accept())
                .await
                .is_err(),
            "the session dialled again after a protocol mismatch"
        );
    }

    async fn jump_clock(session: &Session, fake: &mut crate::test_support::Fake, to_us: u64) {
        fake.clock_us = to_us - 1;
        let telescope = async {
            fake.next_command().await;
            fake.accept().await;
        };
        let (result, ()) = tokio::join!(
            session.request(request::Command::ClearFault(ClearFault {})),
            telescope
        );
        result.unwrap();
    }

    fn telemetry_at(time_us: u64) -> Telemetry {
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            ..Default::default()
        }
    }

    /// Runs a drop with the fake's clock at 100 s and a redial answered with a clock of
    /// `redial_us`; waits for `Connected` again.
    async fn drop_and_redial(redial_us: u64) -> (Session, crate::test_support::Fake, SessionState) {
        let (session, mut fake, listener) = connected_with_listener().await;
        jump_clock(&session, &mut fake, 100_000_000).await;
        send_telemetry(&session, telemetry_at(100_000_000)).await;
        wait_state(&session, Duration::from_secs(1), |s| s.telemetry_count == 1).await;
        drop(fake);
        wait_reconnecting(&session, Duration::from_secs(1)).await;
        let (fake, _) = timeout(
            Duration::from_secs(1),
            crate::test_support::accept_fake_at(&listener, 1, redial_us),
        )
        .await
        .expect("no redial");
        let state = wait_state(&session, Duration::from_secs(1), |s| {
            s.link == LinkState::Connected
        })
        .await;
        assert_eq!(state.reconnects, 1);
        (session, fake, state)
    }

    #[tokio::test]
    async fn reconnect_after_reboot_counts_a_clock_reset() {
        let (_session, _fake, state) = drop_and_redial(1_000_000).await;
        assert!(state.last_reconnect.unwrap().rebooted);
        assert_eq!(state.clock_resets, 1);
        assert!(state.telemetry.is_none());
    }

    #[tokio::test]
    async fn reconnect_without_reboot_keeps_clock_resets() {
        let (_session, _fake, state) = drop_and_redial(100_300_000).await;
        assert!(!state.last_reconnect.unwrap().rebooted);
        assert_eq!(state.clock_resets, 0);
        assert!(state.telemetry.is_some());
    }

    /// The fake's next command; a test fails instead of hanging when none comes.
    async fn next_within(fake: &mut crate::test_support::Fake) -> request::Command {
        timeout(Duration::from_secs(2), fake.next_command())
            .await
            .expect("the fake telescope received no command")
    }

    fn focus_stop() -> request::Command {
        crate::test_support::queued_stop_commands().pop().unwrap()
    }

    /// Drops the link, queues a stop, and lets the session redial; returns the fake on the
    /// new connection, already past `Hello`.
    async fn queue_stop_and_redial() -> (Session, crate::test_support::Fake) {
        let (session, fake, listener) = connected_with_listener().await;
        drop(fake);
        wait_reconnecting(&session, Duration::from_secs(1)).await;
        assert!(session.stop_when_reconnected());
        let (fake, _) = timeout(
            Duration::from_secs(1),
            crate::test_support::accept_fake(&listener, 1),
        )
        .await
        .expect("no redial");
        wait_state(&session, Duration::from_secs(1), |s| {
            s.link == LinkState::Connected
        })
        .await;
        (session, fake)
    }

    #[tokio::test]
    async fn pending_stop_is_sent_first_even_without_telemetry() {
        let (session, mut fake) = queue_stop_and_redial().await;
        let other = {
            let session = session.clone();
            tokio::spawn(async move {
                session
                    .request(request::Command::ClearFault(ClearFault {}))
                    .await
            })
        };
        let mut seen = Vec::new();
        for _ in 0..4 {
            seen.push(next_within(&mut fake).await);
            fake.accept().await;
        }
        other.await.unwrap().unwrap();
        assert_eq!(
            seen,
            [
                crate::test_support::queued_stop_commands(),
                vec![request::Command::ClearFault(ClearFault {})]
            ]
            .concat()
        );
        // The pending stop is spent: a connected session records none.
        assert!(!session.stop_when_reconnected());
    }

    #[tokio::test]
    async fn queued_stop_after_reconnect_also_stops_focus() {
        let (_session, mut fake) = queue_stop_and_redial().await;
        let mut seen = Vec::new();
        for _ in 0..3 {
            seen.push(next_within(&mut fake).await);
            fake.accept().await;
        }
        assert_eq!(seen[2], focus_stop());
    }

    #[tokio::test]
    async fn a_refused_focus_stop_does_not_fail_the_queued_stop() {
        let (session, mut fake) = queue_stop_and_redial().await;
        for _ in 0..2 {
            next_within(&mut fake).await;
            fake.accept().await;
        }
        assert_eq!(next_within(&mut fake).await, focus_stop());
        fake.reject(starfinder_proto::RejectReason::WrongMode).await;
        // Still connected, nothing re-queued, and no second attempt at the stop.
        fake.expect_no_command(Duration::from_millis(300)).await;
        assert_eq!(session.state().borrow().link, LinkState::Connected);
        assert!(!session.stop_when_reconnected());
    }

    #[tokio::test]
    async fn a_link_error_on_the_focus_stop_requeues_the_stop() {
        let (session, mut fake) = queue_stop_and_redial().await;
        for _ in 0..2 {
            next_within(&mut fake).await;
            fake.accept().await;
        }
        assert_eq!(next_within(&mut fake).await, focus_stop());
        drop(fake);
        wait_reconnecting(&session, Duration::from_secs(1)).await;
        // The stop is queued again for the next redial: nothing to do for the caller.
        assert!(session.stop_when_reconnected());
    }

    #[tokio::test]
    async fn late_pre_drop_telemetry_is_not_current_after_reboot() {
        let (session, _fake, _) = drop_and_redial(1_000_000).await;
        send_telemetry(&session, telemetry_at(100_000_000)).await;
        let state = wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry_out_of_order == 1
        })
        .await;
        assert!(state.telemetry.is_none());
        send_telemetry(&session, telemetry_at(1_500_000)).await;
        let state = wait_state(&session, Duration::from_secs(1), |s| s.telemetry.is_some()).await;
        assert_eq!(
            state.telemetry.unwrap().message.telescope_time_us,
            1_500_000
        );
    }

    #[tokio::test]
    async fn concurrent_requests_each_get_their_response() {
        const CALLERS: u32 = 5;
        // Each caller asks for its own rate; the fake answers with a time derived from the
        // rate it received, so a response delivered to the wrong caller is caught.
        // The times are 1000 s past the fake's boot clock, so its real-time stamps never
        // pass them, however slow the run.
        let time_for = |az_deg_s: f32| 1_001_000_000 + u64::from(az_deg_s as u32) * 1_000;
        let (session, mut fake) = connected().await;
        let telescope = tokio::spawn(async move {
            let mut answered = 0;
            while answered < CALLERS {
                let request::Command::ManualMove(ManualMove {
                    r#move: Some(manual_move::Move::Rate(rate)),
                }) = fake.next_command().await
                else {
                    panic!("expected a manual rate");
                };
                let mut peek = [0u8; 1];
                assert!(
                    timeout(Duration::from_millis(20), fake.stream.peek(&mut peek))
                        .await
                        .is_err(),
                    "a second request arrived before the first was answered"
                );
                fake.clock_us = time_for(rate.az_deg_s) - 1;
                fake.accept().await;
                answered += 1;
            }
            fake
        });
        let callers: Vec<_> = (1..=CALLERS)
            .map(|n| {
                let session = session.clone();
                tokio::spawn(async move {
                    let rate = manual_move::Move::Rate(AzElRate {
                        az_deg_s: n as f32,
                        el_deg_s: 0.0,
                    });
                    let response = session
                        .request(request::Command::ManualMove(ManualMove {
                            r#move: Some(rate),
                        }))
                        .await;
                    (n, response)
                })
            })
            .collect();
        for caller in callers {
            let (n, response) = caller.await.unwrap();
            assert_eq!(
                response.unwrap().telescope_time_us,
                time_for(n as f32),
                "caller {n} got another caller's response"
            );
        }
        let _fake = telescope.await.unwrap();
    }
}
