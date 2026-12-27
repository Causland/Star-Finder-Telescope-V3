//! Connecting, disconnecting, following the session state, and stopping the telescope.

use super::focus::AzElStop;
use super::track::{rejected, take};
use super::{Arrived, ConnectResult, ConnectionView, Controller, Counters, LogKind};
use crate::sim::{SimProcess, find_binary};
use ground_core::session::{
    LinkState, ReceivedLogLine, ReceivedTelemetry, Reconnect, Session, SessionConfig, SessionError,
    SessionState, UdpBind,
};
use ground_core::tracker::{TrackError, Tracker};
use starfinder_proto::{Mode, RejectReason, TrajectoryAbort, request, response};
use std::net::SocketAddr;
use std::time::{Duration, SystemTime};
use tokio::sync::{broadcast, watch};
use tokio::task::JoinHandle;
use tokio::time::timeout;

/// The session with the telescope and what the controller follows of it.
#[derive(Default)]
pub(super) struct Link {
    pub view: ConnectionView,
    /// The telescope address of the session, for `ConnectionView::Connected`.
    pub telescope: Option<SocketAddr>,
    pub connecting: Option<JoinHandle<ConnectResult>>,
    pub session: Option<Session>,
    pub state: Option<watch::Receiver<SessionState>>,
    /// Every telemetry sample of the session, in order.
    pub samples: Option<broadcast::Receiver<ReceivedTelemetry>>,
    /// The telescope's log lines of the session.
    pub logs: Option<broadcast::Receiver<ReceivedLogLine>>,
    /// The session's reconnects reported in the log so far.
    reconnects_seen: u32,
    /// When the session was last seen back after a drop.
    reconnected_at: Option<SystemTime>,
}

impl Link {
    /// Takes over a new session.
    fn opened(&mut self, telescope: SocketAddr, session: Session) {
        self.view = ConnectionView::Connected { telescope };
        self.telescope = Some(telescope);
        self.state = Some(session.state());
        self.samples = Some(session.telemetry_samples());
        self.logs = Some(session.log_lines());
        self.session = Some(session);
        self.reconnects_seen = 0;
        self.reconnected_at = None;
    }

    /// Follows the session no more.
    fn unfollow(&mut self) {
        self.state = None;
        self.samples = None;
        self.logs = None;
    }
}

/// The last stop sent, while it is not confirmed.
#[derive(Default)]
pub(super) struct StopState {
    /// Why it is not confirmed yet: the last error of a stop being retried.
    pub unconfirmed: Option<String>,
    /// It could not be sent and waits for the link: it stays unconfirmed until telemetry from
    /// after the reconnect shows the telescope stopped.
    queued: bool,
    /// The session's reconnects when it was asked for.
    reconnects: u32,
}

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
    /// The link is down: the session sends the stop first thing after it redials.
    Queued,
}

/// How often a stop asks again to be queued while the link is not up.
const QUEUE_RETRY: Duration = Duration::from_millis(50);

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
        // A track's own stop waits out a drop by itself. Any other is sent now, or, while
        // the link is down, left to the session to send first once it is back.
        if tracker.is_none() {
            match link(session) {
                LinkState::Closed { reason } => return Err(SessionError::Closed { reason }),
                LinkState::Reconnecting { .. } if session.stop_when_reconnected() => {
                    report(StopEvent::Queued);
                    return Ok(());
                }
                LinkState::Reconnecting { .. } | LinkState::Connected => {}
            }
        }
        let manual_stop = manual_stop_wanted(mode(session), manual, first, manual_refused);
        first = false;
        let tracker = tracker.take();
        let kind = match &tracker {
            Some(_) => "track stop",
            None if manual_stop => "manual stop",
            None => "trajectory abort",
        };
        if last_kind != Some(kind) {
            report(StopEvent::Sending(kind));
            last_kind = Some(kind);
        }
        let result = match tracker {
            Some(tracker) => tracker.stop().await,
            None if manual_stop => session.manual_stop().await.map_err(into),
            None => trajectory_abort(session).await.map_err(into),
        };
        match result {
            Ok(()) if kind == "track stop" && !matches!(link(session), LinkState::Connected) => {
                // The tracker left the stop to the session, for after the redial.
                report(StopEvent::Queued);
                return Ok(());
            }
            Ok(()) => {
                report(StopEvent::Accepted);
                return Ok(());
            }
            Err(TrackError::Session(error @ SessionError::Closed { .. })) => return Err(error),
            // The link died under the request: ask to have the stop queued at once.
            Err(TrackError::Session(SessionError::Reconnecting)) => {
                if session.stop_when_reconnected() {
                    report(StopEvent::Queued);
                    return Ok(());
                }
                tokio::time::sleep(QUEUE_RETRY).await;
                continue;
            }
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

fn link(session: &Session) -> LinkState {
    session.state().borrow().link.clone()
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
        let (logs, live_view) = (self.config.telescope_log_addr, self.config.live_view_addr);
        self.connect_to(telescope, telemetry, logs, live_view);
    }

    /// Starts the simulator and connects to it; any session and simulator before end first.
    pub(super) async fn start_sim(&mut self) {
        self.close_session().await;
        self.sim = None;
        self.link.view = ConnectionView::Connecting;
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
            Ok(Ok(mut sim)) => {
                if self.config.sim_sky {
                    sim.show_sky();
                }
                let telescope = sim.telescope;
                let telemetry = SocketAddr::from(([127, 0, 0, 1], sim.telemetry_port));
                let logs = SocketAddr::from(([127, 0, 0, 1], sim.log_port));
                let live_view = SocketAddr::from(([127, 0, 0, 1], sim.live_view_port));
                self.sim = Some(sim);
                self.connect_to(telescope, telemetry, logs, live_view);
            }
            Ok(Err(error)) => self.sim_failed(error.to_string()),
            Err(error) => self.sim_failed(format!("the simulator start task stopped: {error}")),
        }
    }

    fn sim_failed(&mut self, error: String) {
        self.log(LogKind::Warning, error.clone());
        self.link.view = ConnectionView::Failed { error };
    }

    fn connect_to(
        &mut self,
        telescope: SocketAddr,
        telemetry: SocketAddr,
        logs: SocketAddr,
        live_view: SocketAddr,
    ) {
        self.link.view = ConnectionView::Connecting;
        self.log(LogKind::Info, format!("connecting to {telescope}"));
        let config = SessionConfig {
            telescope,
            telemetry: UdpBind::Addr(telemetry),
            logs: UdpBind::Addr(logs),
            live_view: UdpBind::Addr(live_view),
            ..SessionConfig::default()
        };
        self.link.connecting = Some(tokio::spawn(async move {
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
                let log_bind_error = session.state().borrow().log_bind_error.clone();
                if let Some(reason) = log_bind_error {
                    self.log(LogKind::Warning, format!("telescope logs off: {reason}"));
                }
                let live_view_bind_error = session.state().borrow().live_view_bind_error.clone();
                if let Some(reason) = live_view_bind_error {
                    self.log(LogKind::Warning, format!("live view off: {reason}"));
                }
                self.stop.queued = false;
                self.store.clear();
                self.plots.clear();
                // A start that raced the close of the last session may have left one.
                drop(take(&self.tracker));
                self.telemetry = None;
                self.counters = Counters::default();
                self.pointing_new_session();
                self.focus_new_session(&session);
                self.camera_new_session(&session);
                self.link.opened(telescope, session);
                self.config_new_session();
                self.camera_send();
                self.session_changed(true);
            }
            Some((telescope, Err(error))) => {
                self.log(
                    LogKind::Warning,
                    format!("connecting to {telescope} failed: {error}"),
                );
                self.link.view = ConnectionView::Failed {
                    error: error.to_string(),
                };
            }
            None => {
                let error = "the connect task stopped".to_string();
                self.log(LogKind::Warning, error.clone());
                self.link.view = ConnectionView::Failed { error };
            }
        }
    }

    pub(super) async fn disconnect(&mut self) {
        if self.link.session.is_none() && self.link.connecting.is_none() {
            self.sim = None;
            return;
        }
        self.close_session().await;
        self.sim = None;
        self.link.view = ConnectionView::Disconnected;
        self.log(LogKind::Info, "disconnected");
    }

    /// Takes in the latest session state; `alive` is false once the session is gone.
    pub(super) fn session_changed(&mut self, alive: bool) {
        let Some(receiver) = self.link.state.as_mut() else {
            return;
        };
        let state = receiver.borrow_and_update().clone();
        self.time_sync = state.time_sync;
        self.take_counters(&state);
        self.pointing_clock_resets(state.clock_resets);
        let reason = match state.link {
            LinkState::Closed { reason } => reason,
            LinkState::Connected if alive => {
                self.link_connected(state.reconnects, state.last_reconnect);
                return;
            }
            LinkState::Reconnecting {
                since,
                attempts,
                reason,
            } if alive => {
                self.link_reconnecting(since, attempts, &reason);
                return;
            }
            LinkState::Connected | LinkState::Reconnecting { .. } => {
                "the session ended".to_string()
            }
        };
        self.log(LogKind::Warning, format!("link closed: {reason}"));
        self.link.view = ConnectionView::Closed { reason };
        self.cancel_motion();
        self.forget_motion();
        self.link.unfollow();
        self.link.session = None;
        self.focus_session_closed();
        self.firmware_session_closed();
        self.camera_session_closed();
        self.track_link_closed();
    }

    /// The counters the session keeps; the controller's own (`telemetry_lagged`) stay.
    fn take_counters(&mut self, state: &SessionState) {
        self.counters = Counters {
            telemetry_count: state.telemetry_count,
            decode_errors: state.telemetry_decode_errors,
            receive_errors: state.telemetry_receive_errors,
            out_of_order: state.telemetry_out_of_order,
            clock_resets: state.clock_resets,
            ..self.counters
        };
    }

    /// The link dropped and is being redialled. Nothing that was moving is carried on.
    fn link_reconnecting(&mut self, since: SystemTime, attempts: u32, reason: &str) {
        let first = !matches!(self.link.view, ConnectionView::Reconnecting { .. });
        self.link.view = ConnectionView::Reconnecting { since, attempts };
        if first {
            self.log(
                LogKind::Warning,
                format!("link lost: {reason} — reconnecting"),
            );
            self.link_lost();
        }
    }

    /// A held jog is released and Orient is given up, and a stop goes out, as soon as the
    /// link allows, when either may have moved the mount; neither is resumed.
    fn link_lost(&mut self) {
        let jogging = self.jog.release_all().is_some();
        let orienting = self.abort_orient();
        if orienting {
            self.log(LogKind::Warning, super::pointing::ORIENT_LINK_LOST);
        }
        if jogging || orienting {
            self.stop();
        }
    }

    /// The session shows the link up; says so after a drop.
    fn link_connected(&mut self, reconnects: u32, last: Option<Reconnect>) {
        let dropped = matches!(self.link.view, ConnectionView::Reconnecting { .. });
        if dropped && let Some(telescope) = self.link.telescope {
            self.link.view = ConnectionView::Connected { telescope };
        }
        if reconnects <= self.link.reconnects_seen {
            return;
        }
        self.link.reconnects_seen = reconnects;
        self.link.reconnected_at = Some(SystemTime::now());
        if !dropped {
            // The whole drop went by between two looks at the state.
            self.log(LogKind::Warning, "link lost and regained");
            self.link_lost();
        }
        let rebooted = last.as_ref().is_some_and(|last| last.rebooted);
        if rebooted {
            self.focus_rebooted();
        }
        self.config_reconnected(rebooted);
        self.camera_reconnected();
        let Some(last) = last else {
            return;
        };
        let rebooted = if last.rebooted {
            " (telescope rebooted: orientation and sync dropped)"
        } else {
            ""
        };
        self.log(
            LogKind::Info,
            format!(
                "reconnected after {:.1} s{rebooted}",
                last.down_for.as_secs_f64()
            ),
        );
    }

    /// Takes in the telemetry samples the session accepted, in order.
    pub(super) fn samples_arrived(&mut self, arrived: Arrived<ReceivedTelemetry>) {
        self.counters.telemetry_lagged += arrived.lagged;
        if arrived.closed {
            // The session ended; its link state says how.
            self.link.samples = None;
        }
        if arrived.lagged > 0 {
            self.log(
                LogKind::Warning,
                format!("telemetry history missed {} samples", arrived.lagged),
            );
        }
        if arrived.items.is_empty() {
            return;
        }
        for received in arrived.items {
            let sample = received.message;
            self.store.push(sample.clone());
            self.jog.telemetry(&sample);
            self.telemetry = Some(sample);
            self.focus_telemetry();
            self.pointing_telemetry();
            self.camera_telemetry();
            self.confirm_queued_stop(received.received);
        }
        self.plots.changed();
        // The count the session keeps is at least that of the samples shown.
        if let Some(receiver) = self.link.state.as_ref() {
            let state = receiver.borrow().clone();
            self.take_counters(&state);
        }
    }

    /// A stop that waited for the link is confirmed by a sample, received after the link was
    /// back, that shows the telescope neither jogging nor on a trajectory.
    fn confirm_queued_stop(&mut self, received: SystemTime) {
        if !self.stop.queued
            || self.stop.unconfirmed.is_none()
            || !matches!(self.link.view, ConnectionView::Connected { .. })
            || self.link.reconnects_seen <= self.stop.reconnects
            || self.link.reconnected_at.is_none_or(|at| received < at)
        {
            return;
        }
        let moving = self
            .telemetry
            .as_ref()
            .is_none_or(|t| matches!(t.mode(), Mode::Manual | Mode::Trajectory));
        if !moving {
            self.stop.queued = false;
            self.stop.unconfirmed = None;
            self.manual_moved = false;
            self.log(LogKind::Info, "stop confirmed by telemetry");
        }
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
        let Some(session) = self.link.session.clone() else {
            self.log(LogKind::Warning, "stop: not connected");
            return;
        };
        self.stop.unconfirmed = None;
        self.stop.queued = false;
        self.stop.reconnects = self.link.reconnects_seen;
        self.track_stopping();
        let events = self.events.clone();
        let slot = self.tracker.clone();
        // Without a track of this app (or its start) any tracker left is stale.
        let own_track = self.own_track();
        let manual = self.manual_moved;
        let backoff = self.config.stop_retry_backoff;
        // Started now, not by the motion task: a later move may cancel that task before the
        // az/el stop is answered, and focus must stop all the same.
        let focus_outcome = self
            .focus_stop_for_stop()
            .map(|focus_stop| focus_stop.start(session.clone(), backoff));
        self.spawn_motion(true, move |generation| async move {
            // Taken now, not when the stop was queued: a track start before it may have
            // just left its tracker.
            let tracker = take(&slot).filter(|_| own_track);
            let mut queued = false;
            // A closed link shows in the session state.
            let sent = send_stop_until_accepted(&session, tracker, manual, backoff, |event| {
                queued |= matches!(event, StopEvent::Queued);
                let _ = events.send((generation, event.into()));
            })
            .await;
            // The focus stop follows the az/el stop. A stop queued for the redial, or a closed
            // link, leaves focus to the session's queued stop.
            if let Some(focus_outcome) = focus_outcome {
                let ended = if sent.is_ok() && !queued {
                    AzElStop::Accepted
                } else {
                    AzElStop::LeftToSession
                };
                let _ = focus_outcome.send(ended);
            }
        });
    }

    pub(super) fn stop_event(&mut self, generation: u64, event: StopEvent) {
        if generation != self.motion_generation {
            return;
        }
        match event {
            StopEvent::Sending(kind) => self.log(LogKind::Command, format!("stop: {kind}")),
            StopEvent::Failed { error, rejected } => {
                if self.stop.unconfirmed.as_ref() != Some(&error) {
                    self.log(
                        LogKind::failure(rejected),
                        format!("stop not confirmed, retrying: {error}"),
                    );
                    self.stop.unconfirmed = Some(error);
                }
            }
            StopEvent::Accepted => {
                if self.stop.unconfirmed.take().is_some() {
                    self.log(LogKind::Info, "stop accepted");
                }
                self.stop.queued = false;
                self.manual_moved = false;
            }
            StopEvent::Queued => {
                self.log(
                    LogKind::Warning,
                    "stop queued: the link is down, it is sent when the link is back",
                );
                self.stop.unconfirmed =
                    Some("the link is down: the stop is sent when it is back".into());
                self.stop.queued = true;
            }
        }
    }

    /// Stops the telescope, waiting up to `exit_stop_wait` for the stop to be accepted, then
    /// closes the session. Abandons a pending connect.
    pub(super) async fn close_session(&mut self) {
        if let Some(connecting) = self.link.connecting.take() {
            connecting.abort();
        }
        // Before the motion task goes: Stop's focus stop would take its end as a later move.
        self.focus_session_closed();
        self.firmware_session_closed();
        self.camera_session_closed();
        self.cancel_motion();
        self.link.unfollow();
        let tracker = take(&self.tracker);
        let manual = self.manual_moved;
        self.forget_motion();
        let Some(session) = self.link.session.take() else {
            self.track_closed();
            return;
        };
        let generation = self.motion_generation;
        let backoff = self.config.stop_retry_backoff;
        self.stop.queued = false;
        let stopped = timeout(
            self.config.exit_stop_wait,
            send_stop_until_accepted(&session, tracker, manual, backoff, |event| {
                self.stop_event(generation, event);
                self.publish();
            }),
        )
        .await;
        // A stop queued for the link's return is lost with the session: not confirmed.
        if stopped.is_err() || self.stop.queued {
            self.log(
                LogKind::Warning,
                "closing the link without a confirmed stop",
            );
        }
        self.stop.queued = false;
        self.stop.unconfirmed = None;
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
