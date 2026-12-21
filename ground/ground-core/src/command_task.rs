//! The task that owns the TCP command connection: one exchange at a time, idle pings,
//! a time sync sample from every response, and a watch on the socket while idle.

use crate::framing::{encode_request, read_response};
use crate::session::{LinkState, SessionError, SessionState};
use crate::time_sync::{DEFAULT_WINDOW, Sample, TimeSync};
use starfinder_proto::{Ping, Request, Response, request};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};
use tokio::io::AsyncWriteExt;
use tokio::net::TcpStream;
use tokio::sync::{Notify, mpsc, oneshot, watch};
use tokio::task::JoinHandle;

/// A command and where to send its outcome.
pub(crate) type Envelope = (
    request::Command,
    oneshot::Sender<Result<Response, SessionError>>,
);

pub(crate) struct CommandTask {
    stream: TcpStream,
    idle_ping: Duration,
    request_timeout: Duration,
    state: watch::Sender<SessionState>,
    time_sync: TimeSync,
    last_exchange: Instant,
    stop_on_close: Option<JoinHandle<()>>,
}

impl CommandTask {
    pub(crate) fn new(
        stream: TcpStream,
        idle_ping: Duration,
        request_timeout: Duration,
        state: watch::Sender<SessionState>,
    ) -> Self {
        CommandTask {
            stream,
            idle_ping,
            request_timeout,
            state,
            time_sync: TimeSync::new(DEFAULT_WINDOW),
            last_exchange: Instant::now(),
            stop_on_close: None,
        }
    }

    /// A task (telemetry) to stop when this one ends, however it ends.
    pub(crate) fn stop_on_close(&mut self, task: JoinHandle<()>) {
        self.stop_on_close = Some(task);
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
        let stream = &mut self.stream;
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
        let (estimate, resets) = (self.time_sync.estimate(), self.time_sync.resets());
        self.state.send_modify(|state| {
            state.time_sync = estimate;
            state.clock_resets = resets;
        });
        self.last_exchange = received;
        Ok(response)
    }

    /// Serves commands until the link fails, `shutdown` is notified, or every `Session`
    /// is dropped. Then publishes `Closed` and fails whatever is still queued.
    pub(crate) async fn run(
        mut self,
        mut commands: mpsc::Receiver<Envelope>,
        shutdown: Arc<Notify>,
        // Dropped when this returns, after all cleanup: `close()` waits for that.
        _finished: watch::Sender<()>,
    ) {
        let reason = loop {
            let idle_deadline = tokio::time::Instant::from_std(self.last_exchange + self.idle_ping);
            tokio::select! {
                biased;
                () = shutdown.notified() => break "closed by the ground station".to_string(),
                envelope = commands.recv() => {
                    let Some((command, reply)) = envelope else {
                        break "session dropped".to_string();
                    };
                    match self.exchange(command).await {
                        Ok(response) => {
                            let _ = reply.send(Ok(response));
                        }
                        Err(error) => {
                            let reason = error.to_string();
                            self.stop_telemetry().await;
                            self.publish_closed(&reason);
                            let _ = reply.send(Err(error));
                            break reason;
                        }
                    }
                }
                () = tokio::time::sleep_until(idle_deadline) => {
                    if let Err(error) = self.exchange(request::Command::Ping(Ping {})).await {
                        break format!("idle ping failed: {error}");
                    }
                }
                readable = self.stream.readable() => {
                    if let Some(reason) = self.check_idle_socket(readable) {
                        break reason;
                    }
                }
            }
        };
        self.stop_telemetry().await;
        self.publish_closed(&reason);
        commands.close();
        while let Some((_, reply)) = commands.recv().await {
            let _ = reply.send(Err(SessionError::Closed {
                reason: reason.clone(),
            }));
        }
    }

    /// The socket became readable with no request outstanding: the peer closed it, or
    /// sent something unasked (a protocol error). Returns why the session must close.
    fn check_idle_socket(&self, readable: std::io::Result<()>) -> Option<String> {
        if let Err(error) = readable {
            return Some(format!("i/o error: {error}"));
        }
        let mut byte = [0u8; 1];
        match self.stream.try_read(&mut byte) {
            Ok(0) => Some("the telescope closed the connection".into()),
            Ok(_) => Some("the telescope sent data with no request outstanding".into()),
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => None,
            Err(error) => Some(format!("i/o error: {error}")),
        }
    }

    /// Stops the telemetry task and waits until it is gone, so its socket is free before
    /// anyone learns the session closed (a caller may reconnect at once).
    async fn stop_telemetry(&mut self) {
        if let Some(task) = self.stop_on_close.take() {
            task.abort();
            let _ = task.await;
        }
    }

    /// Publishes `Closed` once; the first reason wins.
    fn publish_closed(&self, reason: &str) {
        self.state.send_if_modified(|state| {
            if state.link == LinkState::Connected {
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
