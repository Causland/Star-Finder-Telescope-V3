//! Focus nudges from the keys and the Motion page, through the session's `Focuser`. One
//! focus request runs at a time, in the background, and reports on `focus_events`, tagged
//! with the session it was sent on; nudges pressed meanwhile add up into one pending nudge.
//! Stop and Orient stop focus when a focus move may be active.

use super::autofocus::{AutofocusEvent, AutofocusView};
use super::{Controller, LogKind, Refusal};
use ground_core::focus::{FocusError, FocusLimit, FocusStatus, Focuser};
use ground_core::session::{LinkState, Session, SessionError};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::oneshot;
use tokio::task::JoinHandle;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FocusDir {
    /// Negative.
    In,
    /// Positive.
    Out,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StepSize {
    #[default]
    Fine,
    Medium,
    Coarse,
}

impl StepSize {
    /// Degrees of knob turn.
    pub fn degrees(self) -> f64 {
        match self {
            StepSize::Fine => 2.0,
            StepSize::Medium => 10.0,
            StepSize::Coarse => 45.0,
        }
    }
}

/// Focus as published.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FocusView {
    pub status: FocusStatus,
    /// The step the keys and buttons use; kept for the app's run only.
    pub step: StepSize,
    /// The last nudge's or focus stop's error, until the next nudge goes through.
    pub last_error: Option<String>,
    pub autofocus: AutofocusView,
}

/// The outcome of a focus request.
#[derive(Debug)]
pub(super) enum FocusEvent {
    /// A nudge was answered: the new target, or why not.
    Nudged(Result<f64, FocusError>),
    /// Progress of Stop's focus stop number `stop` (see `StopSlot::generation`).
    Stop { stop: u64, progress: StopProgress },
    /// News of autofocus run number `run`.
    Autofocus { run: u64, event: AutofocusEvent },
}

#[derive(Debug)]
pub(super) enum StopProgress {
    /// The focus stop is being sent.
    Sending,
    /// An attempt failed; another follows after the backoff.
    Failed(String),
    /// The telescope refused it; it is not sent again.
    Refused(String),
    Accepted,
    /// Given up without an answer: the link closed, or the session's stop queued for the
    /// redial stops focus instead.
    Ended,
}

/// Stop's focus stop, retried in a task of its own: a later move does not end it, the next
/// Stop or the session closing does.
#[derive(Default)]
pub(super) struct StopSlot {
    /// Bumped by every Stop and session close; a focus stop of an earlier number neither
    /// starts nor reports.
    generation: u64,
    task: Option<tokio::task::AbortHandle>,
}

/// The controller's focus state.
#[derive(Default)]
pub(super) struct FocusState {
    /// The session's; `None` without one.
    focuser: Option<Focuser>,
    /// Tags focus events; bumped at every new session, so a reply of an earlier one is
    /// dropped.
    session_id: u64,
    step: StepSize,
    last_error: Option<String>,
    /// A nudge was sent and not answered yet.
    in_flight: bool,
    /// The sum of the nudges pressed while one was in flight, sent once it is answered.
    pending: Option<f64>,
    /// Stop's focus stop being retried; shared with the stop task that starts it.
    stop_slot: Arc<Mutex<StopSlot>>,
    /// `last_error` is a failed attempt of the focus stop still being retried.
    stop_retrying: bool,
}

/// The text shown for a focus error.
fn error_text(error: &FocusError) -> String {
    match error {
        FocusError::AtLimit(FocusLimit::Low) => "at the inner limit".into(),
        FocusError::AtLimit(FocusLimit::High) => "at the outer limit".into(),
        FocusError::Refused { detail } => format!("focus refused: {detail}"),
        other => format!("focus: {other}"),
    }
}

/// How Stop's az/el stop ended, for the focus stop that follows it.
#[derive(Debug)]
pub(super) enum AzElStop {
    Accepted,
    /// Queued for the redial, or the link closed.
    LeftToSession,
}

/// A focus stop to send: the focuser, and where and how to report.
pub(super) struct FocusStop {
    focuser: Focuser,
    events: tokio::sync::mpsc::UnboundedSender<(u64, FocusEvent)>,
    session_id: u64,
    slot: Arc<Mutex<StopSlot>>,
    /// The slot's generation when the stop was asked for.
    generation: u64,
    /// The autofocus run this stop ended: its task is gone before the stop is sent, so none of
    /// its moves can follow.
    ended_run: Option<JoinHandle<()>>,
}

impl FocusStop {
    fn report(&self, progress: StopProgress) {
        let event = FocusEvent::Stop {
            stop: self.generation,
            progress,
        };
        let _ = self.events.send((self.session_id, event));
    }

    /// Starts the focus stop now, in a task of its own that only the next Stop or a session
    /// close ends, and returns the sender for the az/el stop's outcome. The task waits for
    /// that outcome, so focus is stopped after the az/el stop, never before:
    /// - `Accepted`: the focus stop is sent until accepted.
    /// - `LeftToSession` (queued for the redial, or the link closed): nothing; the session's
    ///   queued stop stops focus too.
    /// - the sender dropped (a later move cancelled the az/el stop): the focus stop is sent
    ///   anyway, after whatever the az/el stop already sent, on the session's FIFO.
    pub(super) fn start(
        mut self,
        session: Session,
        backoff: Duration,
    ) -> oneshot::Sender<AzElStop> {
        let (outcome, outcome_rx) = oneshot::channel();
        let slot = self.slot.clone();
        let mut slot = slot.lock().unwrap();
        if slot.generation == self.generation {
            let task = tokio::spawn(async move {
                self.run_gone().await;
                match outcome_rx.await {
                    Ok(AzElStop::LeftToSession) => self.report(StopProgress::Ended),
                    Ok(AzElStop::Accepted) | Err(_) => {
                        self.until_accepted(&session, backoff).await;
                    }
                }
            });
            slot.task = Some(task.abort_handle());
        }
        outcome
    }

    /// Waits until the autofocus run this stop ended is gone.
    async fn run_gone(&mut self) {
        if let Some(run) = self.ended_run.take() {
            // The error says that it was aborted.
            let _ = run.await;
        }
    }

    /// Stops focus once, for Orient: the error's text if it failed.
    pub(super) async fn once(mut self) -> Result<(), String> {
        self.run_gone().await;
        self.focuser
            .stop()
            .await
            .map_err(|error| error_text(&error))
    }

    /// Sends the focus stop until the telescope accepts it, retrying every `backoff`. A
    /// refusal ends it, and so does a closed link. While the link is down it is left to the
    /// session's stop queued for the redial, which stops focus too.
    async fn until_accepted(&self, session: &Session, backoff: Duration) {
        self.report(StopProgress::Sending);
        loop {
            let link = session.state().borrow().link.clone();
            match link {
                LinkState::Closed { .. } => return self.report(StopProgress::Ended),
                LinkState::Reconnecting { .. } if session.stop_when_reconnected() => {
                    return self.report(StopProgress::Ended);
                }
                LinkState::Reconnecting { .. } | LinkState::Connected => {}
            }
            match self.focuser.stop().await {
                Ok(()) => return self.report(StopProgress::Accepted),
                Err(FocusError::Session(SessionError::Closed { .. })) => {
                    return self.report(StopProgress::Ended);
                }
                Err(error @ FocusError::Refused { .. }) => {
                    return self.report(StopProgress::Refused(error_text(&error)));
                }
                Err(error) => self.report(StopProgress::Failed(error_text(&error))),
            }
            tokio::time::sleep(backoff).await;
        }
    }
}

impl Controller {
    /// A new session: earlier requests no longer report, and focus starts with no target.
    pub(super) fn focus_new_session(&mut self, session: &Session) {
        self.autofocus.view = AutofocusView::Idle;
        let state = &mut self.focus;
        state.session_id += 1;
        state.focuser = Some(Focuser::new(session.clone()));
        state.in_flight = false;
        state.pending = None;
        state.last_error = None;
    }

    /// The session is gone.
    pub(super) fn focus_session_closed(&mut self) {
        self.focus_abort_stop();
        if self.autofocus_abort().is_some() {
            self.autofocus.view = AutofocusView::Failed("the link closed".into());
        }
        self.focus.session_id += 1;
        self.focus.focuser = None;
        self.focus.in_flight = false;
        self.focus.pending = None;
    }

    /// The telescope rebooted: its focus angle counts from a new zero.
    pub(super) fn focus_rebooted(&mut self) {
        if self.autofocus_abort().is_some() {
            self.autofocus_failed("the telescope restarted".into());
        }
        if let Some(focuser) = &self.focus.focuser {
            focuser.forget();
        }
    }

    /// Takes in the latest telemetry sample.
    pub(super) fn focus_telemetry(&self) {
        if let Some(focuser) = &self.focus.focuser {
            focuser.observe(self.telemetry.as_ref());
        }
    }

    pub(super) fn focus_view(&self) -> FocusView {
        let status = self
            .focus
            .focuser
            .as_ref()
            .map(|focuser| focuser.status(self.telemetry.as_ref()))
            .unwrap_or_default();
        FocusView {
            status,
            step: self.focus.step,
            last_error: self.focus.last_error.clone(),
            autofocus: self.autofocus.view.clone(),
        }
    }

    pub(super) fn focus_step(&mut self, step: StepSize) {
        self.focus.step = step;
    }

    /// Nudges focus `step` towards `dir`; added to the pending nudge while one is in flight.
    pub(super) fn focus_nudge(&mut self, dir: FocusDir, step: StepSize) {
        if self.focus.focuser.is_none() {
            self.focus_failed(format!("focus: {}", Refusal::NotConnected.text()));
            return;
        }
        if self.pointing_orienting() {
            self.focus_failed(format!("focus: {}", Refusal::Orienting.text()));
            return;
        }
        if self.autofocus_running() {
            self.focus_failed("focus: autofocus is running".into());
            return;
        }
        let step_deg = match dir {
            FocusDir::In => -step.degrees(),
            FocusDir::Out => step.degrees(),
        };
        if self.focus.in_flight {
            *self.focus.pending.get_or_insert(0.0) += step_deg;
        } else {
            self.focus_send(step_deg);
        }
    }

    /// For autofocus: the focuser, with the pending nudge dropped.
    pub(super) fn focus_hand_over(&mut self) -> Option<(Focuser, u64)> {
        self.focus.pending = None;
        let focuser = self.focus.focuser.clone()?;
        Some((focuser, self.focus.session_id))
    }

    fn focus_send(&mut self, step_deg: f64) {
        let Some(focuser) = self.focus.focuser.clone() else {
            return;
        };
        self.focus.in_flight = true;
        let telemetry = self.telemetry.clone();
        let id = self.focus.session_id;
        let events = self.focus_events.clone();
        tokio::spawn(async move {
            let result = focuser.nudge(step_deg, telemetry.as_ref()).await;
            let _ = events.send((id, FocusEvent::Nudged(result)));
        });
    }

    fn focus_failed(&mut self, error: String) {
        self.log(LogKind::Warning, error.clone());
        self.focus.last_error = Some(error);
        self.focus.stop_retrying = false;
    }

    /// Whether Stop's focus stop is still being retried.
    pub(super) fn focus_stop_running(&self) -> bool {
        let slot = self.focus.stop_slot.lock().unwrap();
        slot.task.as_ref().is_some_and(|task| !task.is_finished())
    }

    /// Ends Stop's focus stop being retried, if any, and what it showed: for the next Stop
    /// or the session closing.
    fn focus_abort_stop(&mut self) {
        let mut slot = self.focus.stop_slot.lock().unwrap();
        slot.generation += 1;
        if let Some(task) = slot.task.take() {
            task.abort();
        }
        drop(slot);
        if std::mem::take(&mut self.focus.stop_retrying) {
            self.focus.last_error = None;
        }
    }

    /// For Stop: ends the focus stop being retried, then, when a focus move may be active,
    /// the focus stop to send (`focus_stop_wanted`). A focus stop being retried counts.
    pub(super) fn focus_stop_for_stop(&mut self) -> Option<FocusStop> {
        let retrying = self.focus_stop_running();
        self.focus_abort_stop();
        self.focus_stop_wanted(retrying)
    }

    /// When a focus move may be active (telemetry shows a setpoint, the focuser holds a
    /// target, a nudge is in flight or pending, autofocus runs, or `also`), autofocus and the
    /// pending nudge are dropped and the focus stop to send is returned.
    pub(super) fn focus_stop_wanted(&mut self, also: bool) -> Option<FocusStop> {
        let focuser = self.focus.focuser.clone()?;
        let ended_run = self.autofocus_abort();
        let active = also
            || ended_run.is_some()
            || focuser.status(self.telemetry.as_ref()).moving
            || focuser.holds_target()
            || self.focus.in_flight
            || self.focus.pending.is_some();
        self.focus.pending = None;
        let generation = self.focus.stop_slot.lock().unwrap().generation;
        active.then(|| FocusStop {
            focuser,
            events: self.focus_events.clone(),
            session_id: self.focus.session_id,
            slot: self.focus.stop_slot.clone(),
            generation,
            ended_run,
        })
    }

    pub(super) fn focus_event(&mut self, id: u64, event: FocusEvent) {
        if id != self.focus.session_id {
            return;
        }
        match event {
            FocusEvent::Nudged(result) => {
                self.focus.in_flight = false;
                match result {
                    Ok(target) => {
                        self.focus.last_error = None;
                        self.focus.stop_retrying = false;
                        self.log(LogKind::Command, format!("focus: go to {target:.1}°"));
                        // Sent from the target just accepted.
                        if let Some(step_deg) = self.focus.pending.take()
                            && step_deg != 0.0
                        {
                            self.focus_send(step_deg);
                        }
                    }
                    Err(error) => {
                        self.focus.pending = None;
                        self.focus_failed(error_text(&error));
                    }
                }
            }
            FocusEvent::Autofocus { run, event } => self.autofocus_event(run, event),
            FocusEvent::Stop { stop, progress } => {
                if stop == self.focus.stop_slot.lock().unwrap().generation {
                    self.focus_stop_progress(progress);
                }
            }
        }
    }

    fn focus_stop_progress(&mut self, progress: StopProgress) {
        let retrying = std::mem::take(&mut self.focus.stop_retrying);
        match progress {
            StopProgress::Sending => self.log(LogKind::Command, "stop: focus"),
            StopProgress::Failed(error) => {
                if !retrying || self.focus.last_error.as_ref() != Some(&error) {
                    self.log(
                        LogKind::Warning,
                        format!("focus stop not confirmed, retrying: {error}"),
                    );
                    self.focus.last_error = Some(error);
                }
                self.focus.stop_retrying = true;
            }
            StopProgress::Accepted | StopProgress::Ended if retrying => {
                if matches!(progress, StopProgress::Accepted) {
                    self.log(LogKind::Info, "focus stop accepted");
                }
                self.focus.last_error = None;
            }
            StopProgress::Accepted | StopProgress::Ended => {}
            StopProgress::Refused(error) => {
                self.log(LogKind::Warning, format!("focus stop: {error}"));
                self.focus.last_error = Some(error);
            }
        }
    }
}
