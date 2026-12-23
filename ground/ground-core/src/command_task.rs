//! The task that owns the TCP command connection: one exchange at a time, idle pings,
//! a time sync sample from every response, and a watch on the socket while idle. When the
//! link drops it redials, keeping the session, its time sync and its telemetry task.

use crate::framing::{encode_request, read_response};
use crate::session::{
    HelloInfo, LinkState, PendingStop, Reconnect, SessionError, SessionState, check_rejected,
};
use crate::time_sync::{DEFAULT_WINDOW, Sample, TimeSync, rebooted_across};
use starfinder_proto::{
    Focus, Hello, HelloReply, ManualMove, Ping, ProtocolVersion, Request, Response,
    TrajectoryAbort, focus, manual_move, request, response,
};
use std::future::Future;
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};
use tokio::io::AsyncWriteExt;
use tokio::net::TcpStream;
use tokio::sync::{Notify, mpsc, oneshot, watch};
use tokio::task::JoinHandle;

/// Where a request's outcome goes.
type Reply = oneshot::Sender<Result<Response, SessionError>>;

/// A command and where to send its outcome.
pub(crate) type Envelope = (request::Command, Reply);

/// Why a redial attempt failed.
enum DialError {
    /// Try again after the reconnect period.
    Retry,
    /// The telescope cannot be used (protocol mismatch): close for good.
    Fatal(SessionError),
}

/// How `serve` ended.
enum Ended {
    /// The session is over, for this reason.
    Closed(String),
    /// The link dropped, for this reason; redial. `failed` is the request that was in
    /// flight: it fails with `Reconnecting` once that is published.
    Lost {
        reason: String,
        failed: Option<Reply>,
    },
}

impl Ended {
    fn lost(reason: String) -> Self {
        Ended::Lost {
            reason,
            failed: None,
        }
    }
}

pub(crate) struct CommandTask {
    /// `None` while reconnecting.
    stream: Option<TcpStream>,
    telescope: SocketAddr,
    idle_ping: Duration,
    request_timeout: Duration,
    reconnect_period: Duration,
    state: watch::Sender<SessionState>,
    time_sync: TimeSync,
    /// The latest time sync sample: the last before a drop when a reconnect begins.
    last_sample: Option<Sample>,
    pending_stop: PendingStop,
    /// A stop was pending when the link came back: sent before anything else.
    stop_first: bool,
    last_exchange: Instant,
    stop_on_close: Vec<JoinHandle<()>>,
}

impl CommandTask {
    pub(crate) fn new(
        stream: TcpStream,
        telescope: SocketAddr,
        idle_ping: Duration,
        request_timeout: Duration,
        reconnect_period: Duration,
        state: watch::Sender<SessionState>,
        pending_stop: PendingStop,
    ) -> Self {
        CommandTask {
            stream: Some(stream),
            telescope,
            idle_ping,
            request_timeout,
            reconnect_period,
            state,
            time_sync: TimeSync::new(DEFAULT_WINDOW),
            last_sample: None,
            pending_stop,
            stop_first: false,
            last_exchange: Instant::now(),
            stop_on_close: Vec::new(),
        }
    }

    /// A task (telemetry, logs) to stop when this one ends, however it ends.
    pub(crate) fn stop_on_close(&mut self, task: JoinHandle<()>) {
        self.stop_on_close.push(task);
    }

    pub(crate) fn state(&self) -> &watch::Sender<SessionState> {
        &self.state
    }

    /// Writes one request and reads its response within `request_timeout`, recording a
    /// time sync sample.
    pub(crate) async fn exchange(
        &mut self,
        command: request::Command,
    ) -> Result<Response, SessionError> {
        let bytes = encode_request(&Request {
            command: Some(command),
        });
        let sent = Instant::now();
        let Some(stream) = self.stream.as_mut() else {
            return Err(SessionError::Reconnecting);
        };
        let response = tokio::time::timeout(self.request_timeout, async {
            stream.write_all(&bytes).await?;
            Ok::<_, SessionError>(read_response(stream).await?)
        })
        .await
        .map_err(|_| SessionError::Timeout)??;
        let received = Instant::now();
        let sample = Sample {
            sent,
            received,
            utc_mid: SystemTime::now() - received.duration_since(sent) / 2,
            telescope_us: response.telescope_time_us,
        };
        self.time_sync.record(sample);
        self.last_sample = Some(sample);
        let (estimate, resets) = (self.time_sync.estimate(), self.time_sync.resets());
        self.state.send_modify(|state| {
            state.time_sync = estimate;
            state.clock_resets = resets;
        });
        self.last_exchange = received;
        Ok(response)
    }

    /// Exchanges `Hello` and checks the protocol version.
    pub(crate) async fn hello(&mut self) -> Result<HelloReply, SessionError> {
        let reply = self
            .exchange(request::Command::Hello(Hello {
                protocol_version: ProtocolVersion::Current as u32,
            }))
            .await?;
        let hello = match check_rejected(reply)?.result {
            Some(response::Result::Hello(hello)) => hello,
            _ => return Err(SessionError::UnexpectedReply),
        };
        if hello.protocol_version != ProtocolVersion::Current as u32 {
            return Err(SessionError::ProtocolMismatch {
                telescope: hello.protocol_version,
            });
        }
        Ok(hello)
    }

    /// Serves commands, redialling a lost link every `reconnect_period`, until `shutdown`
    /// is notified, every `Session` is dropped, or a redial finds a protocol mismatch.
    /// Then publishes `Closed` and fails whatever is still queued.
    pub(crate) async fn run(
        mut self,
        mut commands: mpsc::Receiver<Envelope>,
        shutdown: Arc<Notify>,
        // Dropped when this returns, after all cleanup: `close()` waits for that.
        _finished: watch::Sender<()>,
    ) {
        let reason = loop {
            match self.serve(&mut commands, &shutdown).await {
                Ended::Closed(reason) => break reason,
                Ended::Lost { reason, failed } => {
                    if let Some(reason) = self
                        .reconnect(&mut commands, &shutdown, reason, failed)
                        .await
                    {
                        break reason;
                    }
                }
            }
        };
        self.stop_receivers().await;
        self.publish_closed(&reason);
        commands.close();
        while let Some((_, reply)) = commands.recv().await {
            let _ = reply.send(Err(SessionError::Closed {
                reason: reason.clone(),
            }));
        }
    }

    /// The connected phase: serves commands and idle pings until the link drops or the
    /// session ends.
    async fn serve(&mut self, commands: &mut mpsc::Receiver<Envelope>, shutdown: &Notify) -> Ended {
        if self.stop_first {
            self.stop_first = false;
            if let Err(error) = self.send_stop().await {
                // Still wanted: the next reconnect sends it.
                *self.pending_stop.lock() = true;
                return Ended::lost(format!("stop after reconnecting failed: {error}"));
            }
        }
        loop {
            let idle_deadline = tokio::time::Instant::from_std(self.last_exchange + self.idle_ping);
            tokio::select! {
                biased;
                () = shutdown.notified() => {
                    return Ended::Closed("closed by the ground station".to_string());
                }
                envelope = commands.recv() => {
                    let Some((command, reply)) = envelope else {
                        return Ended::Closed("session dropped".to_string());
                    };
                    match self.exchange(command).await {
                        Ok(response) => {
                            let _ = reply.send(Ok(response));
                        }
                        Err(error) => {
                            return Ended::Lost {
                                reason: error.to_string(),
                                failed: Some(reply),
                            };
                        }
                    }
                }
                () = tokio::time::sleep_until(idle_deadline) => {
                    if let Err(error) = self.exchange(request::Command::Ping(Ping {})).await {
                        return Ended::lost(format!("idle ping failed: {error}"));
                    }
                }
                readable = self.readable() => {
                    if let Some(reason) = self.check_idle_socket(readable) {
                        return Ended::lost(reason);
                    }
                }
            }
        }
    }

    /// `TrajectoryAbort`, a manual stop, then a zero focus jog: the abort is accepted in
    /// every mode, the stop ends a manual move, and the jog ends a focus move (harmless
    /// with focus idle). The focus stop comes last, after the az/el stop. A rejection
    /// (such as `WRONG_MODE` in Fault) is no failure; only the link can fail.
    async fn send_stop(&mut self) -> Result<(), SessionError> {
        self.exchange(request::Command::TrajectoryAbort(TrajectoryAbort {}))
            .await?;
        self.exchange(request::Command::ManualMove(ManualMove {
            r#move: Some(manual_move::Move::Stop(manual_move::Stop {})),
        }))
        .await?;
        self.exchange(request::Command::Focus(Focus {
            r#move: Some(focus::Move::JogDeg(0.0)),
        }))
        .await?;
        Ok(())
    }

    /// Redials until connected. Returns `None` once connected again, or the reason the
    /// session must close (shutdown, every `Session` dropped, or a protocol mismatch).
    /// `failed`, the request in flight when the link dropped, and requests that arrive
    /// meanwhile fail with `Reconnecting`, always after it is published: a caller that
    /// looks at the link on that failure sees the drop.
    async fn reconnect(
        &mut self,
        commands: &mut mpsc::Receiver<Envelope>,
        shutdown: &Notify,
        reason: String,
        mut failed: Option<Reply>,
    ) -> Option<String> {
        // Closing the socket lets the telescope see the link is gone.
        self.stream = None;
        let since = SystemTime::now();
        let down = Instant::now();
        let mut attempts = 0u32;
        let before = self.last_sample;
        let resets_before = self.time_sync.resets();
        loop {
            attempts += 1;
            self.state.send_modify(|state| {
                state.link = LinkState::Reconnecting {
                    since,
                    attempts,
                    reason: reason.clone(),
                };
            });
            if let Some(reply) = failed.take() {
                let _ = reply.send(Err(SessionError::Reconnecting));
            }
            let attempt_started = tokio::time::Instant::now();
            let outcome = match interruptible(commands, shutdown, self.dial()).await {
                Ok(outcome) => outcome,
                Err(stop) => return Some(stop),
            };
            match outcome {
                Ok(hello) => {
                    let down_for = down.elapsed();
                    // The `Hello` exchange recorded a sample. The clock going backwards
                    // already cleared the window; a clock that is higher than before but
                    // short of the laptop's advance is cleared here.
                    let after = self.last_sample;
                    let mut rebooted = self.time_sync.resets() != resets_before;
                    if let (Some(before), Some(after)) = (&before, after)
                        && !rebooted
                        && rebooted_across(before, &after)
                    {
                        self.time_sync.restart(after);
                        rebooted = true;
                    }
                    let (estimate, resets) = (self.time_sync.estimate(), self.time_sync.resets());
                    // Taken and published as one step under the lock.
                    let mut pending = self.pending_stop.lock();
                    self.stop_first = std::mem::take(&mut *pending);
                    self.state.send_modify(|state| {
                        state.link = LinkState::Connected;
                        state.hello = HelloInfo {
                            protocol_version: hello.protocol_version,
                            firmware_version: hello.firmware_version,
                        };
                        state.reconnects += 1;
                        state.last_reconnect = Some(Reconnect { down_for, rebooted });
                        if rebooted {
                            state.time_sync = estimate;
                            state.clock_resets = resets;
                            state.telemetry = None;
                            state.telemetry_after_reboot = estimate;
                        }
                    });
                    drop(pending);
                    return None;
                }
                Err(DialError::Fatal(error)) => return Some(error.to_string()),
                Err(DialError::Retry) => {}
            }
            let next = tokio::time::sleep_until(attempt_started + self.reconnect_period);
            if let Err(stop) = interruptible(commands, shutdown, next).await {
                return Some(stop);
            }
        }
    }

    /// One redial: connect within `request_timeout`, then `Hello` and the protocol check.
    async fn dial(&mut self) -> Result<HelloReply, DialError> {
        let connect = TcpStream::connect(self.telescope);
        let Ok(Ok(stream)) = tokio::time::timeout(self.request_timeout, connect).await else {
            return Err(DialError::Retry);
        };
        if stream.set_nodelay(true).is_err() {
            return Err(DialError::Retry);
        }
        self.stream = Some(stream);
        match self.hello().await {
            Ok(hello) => Ok(hello),
            Err(error @ SessionError::ProtocolMismatch { .. }) => Err(DialError::Fatal(error)),
            Err(_) => {
                self.stream = None;
                Err(DialError::Retry)
            }
        }
    }

    /// Resolves when the socket is readable; never while there is no socket.
    async fn readable(&self) -> std::io::Result<()> {
        match &self.stream {
            Some(stream) => stream.readable().await,
            None => std::future::pending().await,
        }
    }

    /// The socket became readable with no request outstanding: the peer closed it, or
    /// sent something unasked (a protocol error). Returns why the link is lost.
    fn check_idle_socket(&self, readable: std::io::Result<()>) -> Option<String> {
        if let Err(error) = readable {
            return Some(format!("i/o error: {error}"));
        }
        let Some(stream) = &self.stream else {
            return Some("no connection".into());
        };
        let mut byte = [0u8; 1];
        match stream.try_read(&mut byte) {
            Ok(0) => Some("the telescope closed the connection".into()),
            Ok(_) => Some("the telescope sent data with no request outstanding".into()),
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => None,
            Err(error) => Some(format!("i/o error: {error}")),
        }
    }

    /// Stops the telemetry and log tasks and waits until they are gone, so their sockets
    /// are free before anyone learns the session closed (a caller may reconnect at once).
    async fn stop_receivers(&mut self) {
        for task in std::mem::take(&mut self.stop_on_close) {
            task.abort();
            let _ = task.await;
        }
    }

    /// Publishes `Closed` once; the first reason wins.
    fn publish_closed(&self, reason: &str) {
        self.state.send_if_modified(|state| {
            if !matches!(state.link, LinkState::Closed { .. }) {
                state.link = LinkState::Closed {
                    reason: reason.to_string(),
                };
                true
            } else {
                false
            }
        });
    }
}

/// Awaits `work` while failing every request that arrives with `Reconnecting`. `Err` is
/// the reason the session must close instead: shutdown, or every `Session` dropped.
async fn interruptible<T>(
    commands: &mut mpsc::Receiver<Envelope>,
    shutdown: &Notify,
    work: impl Future<Output = T>,
) -> Result<T, String> {
    tokio::pin!(work);
    loop {
        tokio::select! {
            biased;
            () = shutdown.notified() => return Err("closed by the ground station".to_string()),
            envelope = commands.recv() => match envelope {
                Some((_, reply)) => {
                    let _ = reply.send(Err(SessionError::Reconnecting));
                }
                None => return Err("session dropped".to_string()),
            },
            output = &mut work => return Ok(output),
        }
    }
}
