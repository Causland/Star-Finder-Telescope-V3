//! Connecting, disconnecting, following the session state, and stopping the telescope.

use super::track::{rejected, take};
use super::{ConnectResult, ConnectionView, Controller, Counters, LogKind};
use crate::sim::{SimProcess, find_binary};
use ground_core::session::{LinkState, Session, SessionConfig, SessionError, TelemetryBind};
use ground_core::tracker::{TrackError, Tracker};
use starfinder_proto::{Mode, RejectReason, TrajectoryAbort, request, response};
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

/// The stop to send when there is no tracker to stop. Once the telescope has rejected a
/// `ManualMove` stop as not allowed in its mode (`manual_refused`), it is not in Manual, so
/// `TrajectoryAbort` follows: accepted in every mode, it confirms the stop even when
/// telemetry is stale. Otherwise Manual telemetry picks `ManualMove` stop, and so does
/// `manual` (this app has sent a manual move), as telemetry may lag behind the move: on the
/// first attempt always, later unless telemetry shows a trajectory. Otherwise
/// `TrajectoryAbort`.
pub(super) fn manual_stop_wanted(
    mode: Option<Mode>,
    manual: bool,
    first: bool,
    manual_refused: bool,
) -> bool {
    !manual_refused
        && (mode == Some(Mode::Manual) || (manual && (first || mode != Some(Mode::Trajectory))))
}

/// The telescope refuses the request in its current mode.
fn wrong_mode(error: &TrackError) -> bool {
    matches!(
        error,
        TrackError::Session(SessionError::Rejected {
            reason: RejectReason::WrongMode,
            ..
        })
    )
}

/// Sends a stop until the telescope accepts it, retrying every `backoff` on any error but
/// a closed link. The first attempt stops `tracker` if there is one; otherwise each attempt
/// picks by `manual_stop_wanted` with the latest telemetry. A failed track stop is retried
/// as a `TrajectoryAbort`; its error is reported as the tracker gave it. Returns `Err`
/// only when the link has closed.
pub(super) async fn send_stop_until_accepted(
    session: &Session,
    mut tracker: Option<Tracker>,
    manual: bool,
    backoff: Duration,
    mut report: impl FnMut(StopEvent),
) -> Result<(), SessionError> {
    let mut last_kind = None;
    let mut first = true;
    let mut manual_refused = false;
    loop {
        let manual_stop = manual_stop_wanted(mode(session), manual, first, manual_refused);
        first = false;
        let (kind, result) = match tracker.take() {
            Some(tracker) => ("track stop", tracker.stop().await),
            None if manual_stop => ("manual stop", session.manual_stop().await.map_err(into)),
            None => (
                "trajectory abort",
                trajectory_abort(session).await.map_err(into),
            ),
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
            Err(TrackError::Session(error @ SessionError::Closed { .. })) => return Err(error),
            Err(error) => {
                manual_refused |= kind == "manual stop" && wrong_mode(&error);
                report(StopEvent::Failed {
                    rejected: rejected(&error),
                    error: error.to_string(),
                })
            }
        }
        tokio::time::sleep(backoff).await;
    }
}

fn mode(session: &Session) -> Option<Mode> {
    let state = session.state();
    let state = state.borrow();
    state
        .telemetry
        .as_ref()
        .map(|telemetry| telemetry.message.mode())
}

pub(super) async fn trajectory_abort(session: &Session) -> Result<(), SessionError> {
    let response = session
        .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
        .await?;
    match response.result {
        Some(response::Result::Accepted(_)) => Ok(()),
        _ => Err(SessionError::UnexpectedReply),
    }
}

fn into(error: SessionError) -> TrackError {
    TrackError::Session(error)
}

impl Controller {
    /// Closes any session first (stop, then close), then connects in the background.
    pub(super) async fn connect(&mut self, telescope: SocketAddr, telemetry: SocketAddr) {
        self.close_session().await;
        self.sim = None;
        self.connect_to(telescope, telemetry);
    }

    /// Starts the simulator and connects to it; any session and simulator before end first.
    pub(super) async fn start_sim(&mut self) {
        self.close_session().await;
        self.sim = None;
        self.connection = ConnectionView::Connecting;
        self.log(LogKind::Info, "starting the simulator");
        self.publish();
        let binary = self.config.sim_binary.clone();
        let started = tokio::task::spawn_blocking(move || {
            let binary = match binary {
                Some(binary) => binary,
                None => find_binary()?,
            };
            SimProcess::start(&binary)
        })
        .await;
        match started {
            Ok(Ok(sim)) => {
                let telescope = sim.telescope;
                let telemetry = SocketAddr::from(([127, 0, 0, 1], sim.telemetry_port));
                self.sim = Some(sim);
                self.connect_to(telescope, telemetry);
            }
            Ok(Err(error)) => self.sim_failed(error.to_string()),
            Err(error) => self.sim_failed(format!("the simulator start task stopped: {error}")),
        }
    }

    fn sim_failed(&mut self, error: String) {
        self.log(LogKind::Warning, error.clone());
        self.connection = ConnectionView::Failed { error };
    }

    fn connect_to(&mut self, telescope: SocketAddr, telemetry: SocketAddr) {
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
                self.segments.clear();
                self.series_dirty = true;
                // A start that raced the close of the last session may have left one.
                drop(take(&self.tracker));
                self.telemetry = None;
                self.counters = Counters::default();
                self.pointing_new_session();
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
            self.sim = None;
            return;
        }
        self.close_session().await;
        self.sim = None;
        self.connection = ConnectionView::Disconnected;
        self.log(LogKind::Info, "disconnected");
    }

    /// Takes in the latest session state; `alive` is false once the session is gone.
    pub(super) fn session_changed(&mut self, alive: bool) {
        let Some(receiver) = self.session_state.as_mut() else {
            return;
        };
        let state = receiver.borrow_and_update().clone();
        let new_telemetry =
            state.telemetry.is_some() && state.telemetry_count != self.counters.telemetry_count;
        if let Some(received) = &state.telemetry
            && new_telemetry
        {
            self.store.push(received.message.clone());
            self.series_dirty = true;
            self.jog.telemetry(&received.message);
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
        self.pointing_session_changed(new_telemetry, state.clock_resets);
        let reason = match state.link {
            LinkState::Closed { reason } => reason,
            // The session redials by itself; the UI follows it in a later change.
            LinkState::Connected | LinkState::Reconnecting { .. } if alive => return,
            LinkState::Reconnecting { .. } => "the session ended".to_string(),
            LinkState::Connected => "the session ended".to_string(),
        };
        self.log(LogKind::Warning, format!("link closed: {reason}"));
        self.connection = ConnectionView::Closed { reason };
        self.cancel_motion();
        self.forget_motion();
        self.session_state = None;
        self.session = None;
        self.track_link_closed();
    }

    /// Without a session nothing is held or moving; the next step starts from telemetry.
    fn forget_motion(&mut self) {
        self.jog.release_all();
        self.jog.forget_target();
        self.manual_moved = false;
    }

    /// Stops the telescope, retrying until accepted, and ends any held jog. Runs after the
    /// motion command before it (which it cancels; a stop being retried is replaced).
    pub(super) fn stop(&mut self) {
        self.jog.release_all();
        let Some(session) = self.session.clone() else {
            self.log(LogKind::Warning, "stop: not connected");
            return;
        };
        self.stop_unconfirmed = None;
        self.track_stopping();
        let events = self.events.clone();
        let slot = self.tracker.clone();
        // Without a track of this app (or its start) any tracker left is stale.
        let own_track = self.own_track();
        let manual = self.manual_moved;
        let backoff = self.config.stop_retry_backoff;
        self.spawn_motion(true, move |generation| async move {
            // Taken now, not when the stop was queued: a track start before it may have
            // just left its tracker.
            let tracker = take(&slot).filter(|_| own_track);
            // A closed link shows in the session state.
            let _ = send_stop_until_accepted(&session, tracker, manual, backoff, |event| {
                let _ = events.send((generation, event.into()));
            })
            .await;
        });
    }

    pub(super) fn stop_event(&mut self, generation: u64, event: StopEvent) {
        if generation != self.motion_generation {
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
                self.manual_moved = false;
            }
        }
    }

    /// Stops the telescope, waiting up to `exit_stop_wait` for the stop to be accepted, then
    /// closes the session. Abandons a pending connect.
    pub(super) async fn close_session(&mut self) {
        if let Some(connecting) = self.connecting.take() {
            connecting.abort();
        }
        self.cancel_motion();
        self.session_state = None;
        let tracker = take(&self.tracker);
        let manual = self.manual_moved;
        self.forget_motion();
        let Some(session) = self.session.take() else {
            self.track_closed();
            return;
        };
        let generation = self.motion_generation;
        let backoff = self.config.stop_retry_backoff;
        let stopped = timeout(
            self.config.exit_stop_wait,
            send_stop_until_accepted(&session, tracker, manual, backoff, |event| {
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
        self.track_closed();
    }

    /// Stops and closes the session within `exit_stop_wait`.
    pub(super) async fn exit(&mut self) {
        let wait = self.config.exit_stop_wait;
        if timeout(wait, self.close_session()).await.is_err() {
            self.log(LogKind::Warning, "exit: the session did not close in time");
        }
        self.sim = None;
    }
}
