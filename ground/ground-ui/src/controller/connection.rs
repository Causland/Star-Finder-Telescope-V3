//! Connecting, disconnecting, following the session state, and stopping the telescope.

use super::{ConnectResult, ConnectionView, Controller, Counters, LogKind};
use ground_core::session::{LinkState, Session, SessionConfig, SessionError, TelemetryBind};
use ground_core::tracker::{TrackError, Tracker};
use starfinder_proto::{Mode, TrajectoryAbort, request, response};
use std::net::SocketAddr;
use std::time::Duration;
use tokio::time::timeout;

/// Progress of `send_stop_until_accepted`.
#[derive(Debug)]
pub(super) enum StopEvent {
    /// A stop is being sent; repeated only when the kind of stop changes.
    Sending(&'static str),
    /// The last attempt failed; another follows after the backoff.
    Failed {
        error: String,
        rejected: bool,
    },
    Accepted,
}

/// Sends a stop until the telescope accepts it, retrying every `backoff` on any error but
/// a closed link. The first attempt stops `tracker` if there is one; every other attempt
/// picks by the latest telemetry: `ManualMove` stop in Manual mode, else `TrajectoryAbort`.
/// Returns `Err` only when the link has closed.
pub(super) async fn send_stop_until_accepted(
    session: &Session,
    mut tracker: Option<Tracker>,
    backoff: Duration,
    mut report: impl FnMut(StopEvent),
) -> Result<(), SessionError> {
    let mut last_kind = None;
    loop {
        let (kind, result) = match tracker.take() {
            Some(tracker) => ("track stop", stop_tracker(tracker).await),
            None if in_manual(session) => ("manual stop", session.manual_stop().await),
            None => ("trajectory abort", trajectory_abort(session).await),
        };
        if last_kind != Some(kind) {
            report(StopEvent::Sending(kind));
            last_kind = Some(kind);
        }
        match result {
            Ok(()) => {
                report(StopEvent::Accepted);
                return Ok(());
            }
            Err(error @ SessionError::Closed { .. }) => return Err(error),
            Err(error) => report(StopEvent::Failed {
                rejected: matches!(error, SessionError::Rejected { .. }),
                error: error.to_string(),
            }),
        }
        tokio::time::sleep(backoff).await;
    }
}

fn in_manual(session: &Session) -> bool {
    let state = session.state();
    let state = state.borrow();
    state
        .telemetry
        .as_ref()
        .is_some_and(|telemetry| telemetry.message.mode() == Mode::Manual)
}

async fn trajectory_abort(session: &Session) -> Result<(), SessionError> {
    let response = session
        .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
        .await?;
    match response.result {
        Some(response::Result::Accepted(_)) => Ok(()),
        _ => Err(SessionError::UnexpectedReply),
    }
}

/// A tracker error other than a session error counts as a failed stop, to be retried
/// with `TrajectoryAbort`.
async fn stop_tracker(tracker: Tracker) -> Result<(), SessionError> {
    match tracker.stop().await {
        Ok(()) => Ok(()),
        Err(TrackError::Session(error)) => Err(error),
        Err(error) => Err(SessionError::Io(std::io::Error::other(error.to_string()))),
    }
}

impl Controller {
    /// Closes any session first (stop, then close), then connects in the background.
    pub(super) async fn connect(&mut self, telescope: SocketAddr, telemetry: SocketAddr) {
        self.close_session().await;
        self.connection = ConnectionView::Connecting;
        self.log(LogKind::Info, format!("connecting to {telescope}"));
        let config = SessionConfig {
            telescope,
            telemetry: TelemetryBind::Addr(telemetry),
            ..SessionConfig::default()
        };
        self.connecting = Some(tokio::spawn(async move {
            (telescope, Session::connect(config).await)
        }));
    }

    pub(super) fn connect_finished(&mut self, result: Option<ConnectResult>) {
        match result {
            Some((telescope, Ok(session))) => {
                let firmware = session.state().borrow().hello.firmware_version.clone();
                self.log(
                    LogKind::Info,
                    format!("connected to {telescope}, firmware {firmware}"),
                );
                self.connection = ConnectionView::Connected { telescope };
                self.store.clear();
                self.telemetry = None;
                self.counters = Counters::default();
                self.session_state = Some(session.state());
                self.session = Some(session);
                self.session_changed(true);
            }
            Some((telescope, Err(error))) => {
                self.log(
                    LogKind::Warning,
                    format!("connecting to {telescope} failed: {error}"),
                );
                self.connection = ConnectionView::Failed {
                    error: error.to_string(),
                };
            }
            None => {
                let error = "the connect task stopped".to_string();
                self.log(LogKind::Warning, error.clone());
                self.connection = ConnectionView::Failed { error };
            }
        }
    }

    pub(super) async fn disconnect(&mut self) {
        if self.session.is_none() && self.connecting.is_none() {
            return;
        }
        self.close_session().await;
        self.connection = ConnectionView::Disconnected;
        self.log(LogKind::Info, "disconnected");
    }

    /// Takes in the latest session state; `alive` is false once the session is gone.
    pub(super) fn session_changed(&mut self, alive: bool) {
        let Some(receiver) = self.session_state.as_mut() else {
            return;
        };
        let state = receiver.borrow_and_update().clone();
        if let Some(received) = &state.telemetry
            && state.telemetry_count != self.counters.telemetry_count
        {
            self.store.push(received.message.clone());
            self.telemetry = Some(received.message.clone());
        }
        self.time_sync = state.time_sync;
        self.counters = Counters {
            telemetry_count: state.telemetry_count,
            decode_errors: state.telemetry_decode_errors,
            receive_errors: state.telemetry_receive_errors,
            out_of_order: state.telemetry_out_of_order,
            clock_resets: state.clock_resets,
        };
        let reason = match state.link {
            LinkState::Closed { reason } => reason,
            LinkState::Connected if alive => return,
            LinkState::Connected => "the session ended".to_string(),
        };
        self.log(LogKind::Warning, format!("link closed: {reason}"));
        self.connection = ConnectionView::Closed { reason };
        self.cancel_stop();
        self.session_state = None;
        self.session = None;
        self.tracker = None;
    }

    pub(super) fn stop(&mut self) {
        let Some(session) = self.session.clone() else {
            self.log(LogKind::Warning, "stop: not connected");
            return;
        };
        // A new stop replaces one still being retried.
        self.cancel_stop();
        let generation = self.stop_generation;
        let events = self.stop_events.clone();
        let tracker = self.tracker.take();
        let backoff = self.config.stop_retry_backoff;
        self.stop_task = Some(tokio::spawn(async move {
            // A closed link shows in the session state.
            let _ = send_stop_until_accepted(&session, tracker, backoff, |event| {
                let _ = events.send((generation, event));
            })
            .await;
        }));
    }

    pub(super) fn stop_event(&mut self, generation: u64, event: StopEvent) {
        if generation != self.stop_generation {
            return;
        }
        match event {
            StopEvent::Sending(kind) => self.log(LogKind::Command, format!("stop: {kind}")),
            StopEvent::Failed { error, rejected } => {
                if self.stop_unconfirmed.as_ref() != Some(&error) {
                    let kind = if rejected {
                        LogKind::Rejected
                    } else {
                        LogKind::Warning
                    };
                    self.log(kind, format!("stop not confirmed, retrying: {error}"));
                    self.stop_unconfirmed = Some(error);
                }
            }
            StopEvent::Accepted => {
                if self.stop_unconfirmed.take().is_some() {
                    self.log(LogKind::Info, "stop accepted");
                }
                self.stop_task = None;
            }
        }
    }

    /// Abandons any stop being retried and clears its flag.
    fn cancel_stop(&mut self) {
        if let Some(task) = self.stop_task.take() {
            task.abort();
        }
        self.stop_generation += 1;
        self.stop_unconfirmed = None;
    }

    /// Stops the telescope, waiting up to `exit_stop_wait` for the stop to be accepted, then
    /// closes the session. Abandons a pending connect.
    pub(super) async fn close_session(&mut self) {
        if let Some(connecting) = self.connecting.take() {
            connecting.abort();
        }
        self.cancel_stop();
        self.session_state = None;
        let tracker = self.tracker.take();
        let Some(session) = self.session.take() else {
            return;
        };
        let generation = self.stop_generation;
        let backoff = self.config.stop_retry_backoff;
        let stopped = timeout(
            self.config.exit_stop_wait,
            send_stop_until_accepted(&session, tracker, backoff, |event| {
                self.stop_event(generation, event);
                self.publish();
            }),
        )
        .await;
        if stopped.is_err() {
            self.log(
                LogKind::Warning,
                "closing the link without a confirmed stop",
            );
        }
        self.stop_unconfirmed = None;
        session.close().await;
    }

    /// Stops and closes the session within `exit_stop_wait`.
    pub(super) async fn exit(&mut self) {
        let wait = self.config.exit_stop_wait;
        if timeout(wait, self.close_session()).await.is_err() {
            self.log(LogKind::Warning, "exit: the session did not close in time");
        }
    }
}
