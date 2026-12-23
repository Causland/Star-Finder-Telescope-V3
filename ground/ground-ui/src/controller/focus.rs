//! Focus nudges from the keys and the Motion page, through the session's `Focuser`. One
//! focus request runs at a time, in the background, and reports on `focus_events`, tagged
//! with the session it was sent on; nudges pressed meanwhile add up into one pending nudge.
//! Stop and Orient stop focus when a focus move may be active.

use super::{Controller, LogKind};
use ground_core::focus::{FocusError, FocusLimit, FocusStatus, Focuser};
use ground_core::session::{LinkState, Session, SessionError};
use std::time::Duration;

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
}

/// The outcome of a focus request.
#[derive(Debug)]
pub(super) enum FocusEvent {
    /// A nudge was answered: the new target, or why not.
    Nudged(Result<f64, FocusError>),
    /// Stop's focus stop is being sent.
    StopSending,
    /// An attempt at the focus stop failed; another follows after the backoff.
    StopFailed(String),
    /// The telescope refused the focus stop; it is not sent again.
    StopRefused(String),
    /// The focus stop was accepted after failed attempts.
    StopAccepted,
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

/// A focus stop to send: the focuser, and where and how to report.
pub(super) struct FocusStop {
    focuser: Focuser,
    events: tokio::sync::mpsc::UnboundedSender<(u64, FocusEvent)>,
    session_id: u64,
}

impl FocusStop {
    fn report(&self, event: FocusEvent) {
        let _ = self.events.send((self.session_id, event));
    }

    /// Stops focus once, for Orient: the error's text if it failed.
    pub(super) async fn once(&self) -> Result<(), String> {
        self.focuser
            .stop()
            .await
            .map_err(|error| error_text(&error))
    }

    /// Sends the focus stop until the telescope accepts it, retrying every `backoff`. A
    /// refusal ends it, and so does a closed link. While the link is down it is left to the
    /// session's stop queued for the redial, which stops focus too.
    pub(super) async fn until_accepted(&self, session: &Session, backoff: Duration) {
        self.report(FocusEvent::StopSending);
        let mut failed = false;
        loop {
            let link = session.state().borrow().link.clone();
            match link {
                LinkState::Closed { .. } => return,
                LinkState::Reconnecting { .. } if session.stop_when_reconnected() => return,
                LinkState::Reconnecting { .. } | LinkState::Connected => {}
            }
            match self.focuser.stop().await {
                Ok(()) => {
                    if failed {
                        self.report(FocusEvent::StopAccepted);
                    }
                    return;
                }
                Err(FocusError::Session(SessionError::Closed { .. })) => return,
                Err(error @ FocusError::Refused { .. }) => {
                    self.report(FocusEvent::StopRefused(error_text(&error)));
                    return;
                }
                Err(error) => {
                    failed = true;
                    self.report(FocusEvent::StopFailed(error_text(&error)));
                }
            }
            tokio::time::sleep(backoff).await;
        }
    }
}

impl Controller {
    /// A new session: earlier requests no longer report, and focus starts with no target.
    pub(super) fn focus_new_session(&mut self, session: &Session) {
        let state = &mut self.focus;
        state.session_id += 1;
        state.focuser = Some(Focuser::new(session.clone()));
        state.in_flight = false;
        state.pending = None;
        state.last_error = None;
    }

    /// The session is gone.
    pub(super) fn focus_session_closed(&mut self) {
        self.focus.session_id += 1;
        self.focus.focuser = None;
        self.focus.in_flight = false;
        self.focus.pending = None;
    }

    /// The telescope rebooted: its focus angle counts from a new zero.
    pub(super) fn focus_rebooted(&mut self) {
        if let Some(focuser) = &self.focus.focuser {
            focuser.forget();
        }
    }

    /// Takes in the latest telemetry sample.
    pub(super) fn focus_telemetry(&mut self) {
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
        }
    }

    pub(super) fn focus_step(&mut self, step: StepSize) {
        self.focus.step = step;
    }

    /// Nudges focus `step` towards `dir`; added to the pending nudge while one is in flight.
    pub(super) fn focus_nudge(&mut self, dir: FocusDir, step: StepSize) {
        if self.focus.focuser.is_none() {
            self.focus_failed("focus: not connected".into());
            return;
        }
        if self.pointing_orienting() {
            self.focus_failed("focus: Orient is running — Stop it first".into());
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
    }

    /// When a focus move may be active (telemetry shows a setpoint, the focuser holds a
    /// target, or a nudge is in flight or pending), the pending nudge is dropped and the
    /// focus stop to send is returned.
    pub(super) fn focus_stop_wanted(&mut self) -> Option<FocusStop> {
        let focuser = self.focus.focuser.clone()?;
        let active = focuser.status(self.telemetry.as_ref()).moving
            || focuser.holds_target()
            || self.focus.in_flight
            || self.focus.pending.is_some();
        self.focus.pending = None;
        active.then(|| FocusStop {
            focuser,
            events: self.focus_events.clone(),
            session_id: self.focus.session_id,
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
            FocusEvent::StopSending => self.log(LogKind::Command, "stop: focus"),
            FocusEvent::StopFailed(error) => {
                if self.focus.last_error.as_ref() != Some(&error) {
                    self.log(
                        LogKind::Warning,
                        format!("focus stop not confirmed, retrying: {error}"),
                    );
                    self.focus.last_error = Some(error);
                }
            }
            FocusEvent::StopAccepted => {
                self.log(LogKind::Info, "focus stop accepted");
                self.focus.last_error = None;
            }
            FocusEvent::StopRefused(error) => {
                self.log(LogKind::Rejected, format!("focus stop: {error}"));
                self.focus.last_error = Some(error);
            }
        }
    }
}
