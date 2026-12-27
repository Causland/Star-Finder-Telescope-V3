//! Autofocus from the Camera page: one run at a time, in a task of its own. Stop, Cancel, Orient,
//! turning live view off and the session closing end it; the focus stop they send waits until
//! the task is gone.

use super::focus::{AzElStop, FocusEvent};
use super::{Controller, Interlocks, LogKind, Motion, PhotoStatus, Refusal, Snapshot};
use ground_core::autofocus::{AutofocusError, Focused, Progress, autofocus};
use starfinder_proto::{Mode, Telemetry};
use tokio::task::JoinHandle;

/// The run in progress, or how the last one ended.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum AutofocusView {
    #[default]
    Idle,
    Running(Progress),
    /// In focus at this focus angle.
    Done {
        angle_deg: f64,
    },
    /// Ended by the user, with focus left where it was.
    Stopped,
    Failed(String),
}

#[derive(Debug)]
pub(super) enum AutofocusEvent {
    Progress(Progress),
    Finished(Result<Focused, AutofocusError>),
}

#[derive(Default)]
pub(super) struct AutofocusState {
    pub(super) view: AutofocusView,
    task: Option<JoinHandle<()>>,
    /// Numbers the runs; news of an earlier one is dropped.
    run: u64,
}

/// Why autofocus cannot start, if it cannot.
fn refusal(
    interlocks: Interlocks,
    telemetry: Option<&Telemetry>,
    photo: &PhotoStatus,
) -> Option<&'static str> {
    let updating = telemetry.is_some_and(|t| t.mode() == Mode::Updating);
    interlocks
        .refusal(Motion::Move)
        .map(Refusal::text)
        .or(updating.then_some("the telescope is updating"))
        .or((*photo == PhotoStatus::Taking).then_some("taking a photo…"))
}

impl Snapshot {
    /// Why Autofocus cannot be pressed, if it cannot.
    pub fn autofocus_refusal(&self) -> Option<&'static str> {
        refusal(
            self.interlocks(),
            self.telemetry.as_ref(),
            &self.camera.photo,
        )
    }

    pub fn autofocus_running(&self) -> bool {
        matches!(self.focus.autofocus, AutofocusView::Running(_))
    }
}

impl Controller {
    pub(super) fn autofocus_running(&self) -> bool {
        self.autofocus.task.is_some()
    }

    /// Starts a run, turning live view on for it.
    pub(super) fn autofocus_start(&mut self) {
        if self.autofocus_running() {
            return self.log(LogKind::Warning, "autofocus: already running");
        }
        let refusal = refusal(
            self.interlocks(),
            self.telemetry.as_ref(),
            self.camera_photo(),
        )
        .or(self
            .focus_stop_running()
            .then_some(Refusal::StopUnconfirmed.text()));
        if let Some(refusal) = refusal {
            return self.autofocus_failed(refusal.into());
        }
        let Some(session) = self.link.session.clone() else {
            return;
        };
        let Some((focuser, session_id)) = self.focus_hand_over() else {
            return;
        };
        if !self.camera_live_view_on() {
            self.camera_live_view(true);
        }
        self.log(LogKind::Command, "autofocus");
        self.autofocus.run += 1;
        self.autofocus.view = AutofocusView::Running(Progress::default());
        let run = self.autofocus.run;
        let events = self.focus_events.clone();
        self.autofocus.task = Some(tokio::spawn(async move {
            let report = |event| {
                let _ = events.send((session_id, FocusEvent::Autofocus { run, event }));
            };
            let result = autofocus(&session, &focuser, |progress| {
                report(AutofocusEvent::Progress(progress));
            })
            .await;
            report(AutofocusEvent::Finished(result));
        }));
    }

    /// Ends the run and stops focus; az and el go on.
    pub(super) fn autofocus_cancel(&mut self) {
        if !self.autofocus_running() {
            return;
        }
        self.log(LogKind::Command, "autofocus: cancel");
        if self.interlocks().link.is_some() {
            // A stop could only be queued for the redial, and that one stops the mount too. A
            // focus move in progress ends by itself.
            self.autofocus_abort();
            return;
        }
        let backoff = self.config.stop_retry_backoff;
        if let Some(session) = self.link.session.clone()
            && let Some(focus_stop) = self.focus_stop_for_stop()
        {
            // There is no az/el stop to wait for.
            let _ = focus_stop.start(session, backoff).send(AzElStop::Accepted);
        }
    }

    /// Ends the run, if there is one, and returns its task, which is gone once awaited. Focus
    /// is left to the caller.
    pub(super) fn autofocus_abort(&mut self) -> Option<JoinHandle<()>> {
        let task = self.autofocus.task.take()?;
        task.abort();
        self.autofocus.run += 1;
        self.autofocus.view = AutofocusView::Stopped;
        Some(task)
    }

    pub(super) fn autofocus_failed(&mut self, error: String) {
        self.log(LogKind::Warning, format!("autofocus: {error}"));
        self.autofocus.view = AutofocusView::Failed(error);
    }

    pub(super) fn autofocus_event(&mut self, run: u64, event: AutofocusEvent) {
        if run != self.autofocus.run {
            return;
        }
        match event {
            AutofocusEvent::Progress(progress) => {
                self.autofocus.view = AutofocusView::Running(progress);
            }
            AutofocusEvent::Finished(result) => {
                self.autofocus.task = None;
                match result {
                    Ok(Focused { angle_deg }) => {
                        self.log(
                            LogKind::Info,
                            format!("autofocus: in focus at {angle_deg:.1}°"),
                        );
                        self.autofocus.view = AutofocusView::Done { angle_deg };
                    }
                    Err(error) => self.autofocus_failed(error.to_string()),
                }
            }
        }
    }
}
