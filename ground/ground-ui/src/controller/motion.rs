//! Sending motion commands in order: jogs, steps and go-tos, and the stops that end them,
//! plus the jog watchdog. The decisions are in `jog`; this applies them.
//!
//! Every command runs in its own task, one after another: a new task starts only once the
//! previous one has ended, so commands reach the session in the order they were given. A
//! new stop cancels the task before it (a move or a stop still being retried); a new move
//! cancels a stop still being retried (the move replaces it) but lets an earlier move
//! finish. Once a stop has failed (it shows as unconfirmed) only a rate jog may replace it;
//! a step, go-to or track start is refused until the telescope accepts it. A stop still
//! waiting for its first answer is replaced by any move. A step, go-to or track start that
//! fails after a manual move stops the mount. Cancelling never interrupts the wait for the
//! task before, which keeps the order through a chain of cancelled tasks.

use super::connection::trajectory_abort;
use super::jog::{JogCommand, Prelude, move_prelude, positive};
use super::track::{rejected, tracker_for};
use super::{ConnectionView, Controller, Dir, JogMode, LogKind};
use ground_core::session::{Session, SessionError};
use ground_core::tracker::{TrackError, Tracker};
use starfinder_proto::{AzElAngle, AzElRate, ManualMove, manual_move, request, response};
use std::future::Future;
use tokio::sync::oneshot;
use tokio::task::JoinHandle;
use tokio::time::Instant;

/// The latest motion task.
pub(super) struct MotionTask {
    handle: JoinHandle<()>,
    /// Sending (or dropping) cancels the task once the task before it has ended.
    cancel: oneshot::Sender<()>,
    stop: bool,
}

/// A manual move to send.
#[derive(Clone, Copy, Debug)]
pub(super) enum Move {
    /// az, el °/s.
    Rate(f64, f64),
    /// az, el °.
    GoTo(f64, f64),
}

/// Which user action a move came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MoveKind {
    Rate,
    Step,
    GoTo,
}

impl MoveKind {
    fn name(self) -> &'static str {
        match self {
            MoveKind::Rate => "jog rate",
            MoveKind::Step => "step",
            MoveKind::GoTo => "go-to",
        }
    }
}

/// How a move went.
#[derive(Debug)]
pub(super) enum MoveEvent {
    /// The trajectory this app did not start was aborted; the move follows.
    ForeignAborted,
    /// Accepted at this telescope time.
    Accepted { kind: MoveKind, at_us: u64 },
    Failed {
        kind: MoveKind,
        /// The command that failed: the move, or what had to happen before it.
        what: &'static str,
        error: String,
        rejected: bool,
        /// Whether a manual move of this app might still be in effect.
        was_moving: bool,
    },
}

/// Runs what must happen before the move, then the move; the telescope time of the move's
/// acceptance, or the command that failed and why. `aborted` is called once a foreign
/// trajectory has been aborted.
async fn run_move(
    session: &Session,
    prelude: Prelude,
    tracker: Option<Tracker>,
    kind: MoveKind,
    r#move: Move,
    aborted: impl FnOnce(),
) -> Result<u64, (&'static str, TrackError)> {
    match (prelude, tracker) {
        (Prelude::StopOwnTrack, Some(tracker)) => tracker
            .stop()
            .await
            .map_err(|error| ("track stop before the move", error))?,
        (Prelude::AbortForeign, _) => {
            trajectory_abort(session)
                .await
                .map_err(|error| ("trajectory abort before the move", error.into()))?;
            aborted();
        }
        _ => {}
    }
    let r#move = match r#move {
        Move::Rate(az, el) => manual_move::Move::Rate(AzElRate {
            az_deg_s: az as f32,
            el_deg_s: el as f32,
        }),
        Move::GoTo(az, el) => manual_move::Move::GoTo(AzElAngle {
            az_deg: az as f32,
            el_deg: el as f32,
        }),
    };
    let command = request::Command::ManualMove(ManualMove {
        r#move: Some(r#move),
    });
    let what = kind.name();
    let response = session
        .request(command)
        .await
        .map_err(|e| (what, e.into()))?;
    match response.result {
        Some(response::Result::Accepted(_)) => Ok(response.telescope_time_us),
        _ => Err((what, SessionError::UnexpectedReply.into())),
    }
}

impl Controller {
    /// Starts `work(generation)` as the latest motion task, after the one before it.
    pub(super) fn spawn_motion<F>(&mut self, stop: bool, work: impl FnOnce(u64) -> F)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let before = self.motion.take().map(|before| {
            if stop || before.stop {
                let _ = before.cancel.send(());
                (before.handle, None)
            } else {
                (before.handle, Some(before.cancel))
            }
        });
        self.motion_generation += 1;
        let work = work(self.motion_generation);
        let (cancel, cancelled) = oneshot::channel::<()>();
        let handle = tokio::spawn(async move {
            if let Some((handle, keep_running)) = before {
                let _ = handle.await;
                drop(keep_running);
            }
            tokio::select! {
                biased;
                _ = cancelled => {}
                () = work => {}
            }
        });
        self.motion = Some(MotionTask {
            handle,
            cancel,
            stop,
        });
    }

    /// Ends the motion tasks at once, without waiting, and clears the unconfirmed-stop
    /// flag: for a closed link, closing the session, and the controller ending.
    pub(super) fn cancel_motion(&mut self) {
        if let Some(task) = self.motion.take() {
            let _ = task.cancel.send(());
            // Dropping its future also cancels any task it was waiting for.
            task.handle.abort();
        }
        self.motion_generation += 1;
        self.stop_unconfirmed = None;
    }

    /// Sends a manual move after whatever must happen before it: stopping this app's track,
    /// or aborting a trajectory it did not start. A move replaces a stop still being
    /// retried (only a rate jog meets an unconfirmed one: `stop_pending_for` refuses the
    /// rest).
    fn send_move(&mut self, kind: MoveKind, r#move: Move) {
        let Some(session) = self.session.clone() else {
            return;
        };
        let mode = self.telemetry.as_ref().map(|telemetry| telemetry.mode());
        let prelude = move_prelude(mode, self.own_track());
        match prelude {
            Prelude::StopOwnTrack => {
                self.track_stopping();
                self.log(LogKind::Command, "stopping the track first");
            }
            Prelude::AbortForeign => self.log(LogKind::Command, "trajectory abort first"),
            Prelude::Nothing => {}
        }
        let text = match r#move {
            Move::Rate(az, el) => format!("{}: az {az:+.2} el {el:+.2} °/s", kind.name()),
            Move::GoTo(az, el) => format!("{}: az {az:.3} el {el:.3} °", kind.name()),
        };
        self.log(LogKind::Command, text);
        if self.stop_unconfirmed.take().is_some() {
            self.log(
                LogKind::Info,
                "the unconfirmed stop is replaced by this move",
            );
        }
        let was_moving = self.manual_moved;
        self.manual_moved = true;
        let events = self.events.clone();
        let slot = self.tracker.clone();
        self.spawn_motion(false, move |generation| async move {
            // Taken now, not when the move was queued: a track start before it may have
            // just left its tracker.
            let tracker = tracker_for(prelude, &slot);
            let aborted = || {
                let _ = events.send((generation, MoveEvent::ForeignAborted.into()));
            };
            let result = run_move(&session, prelude, tracker, kind, r#move, aborted).await;
            let event = match result {
                Ok(at_us) => MoveEvent::Accepted { kind, at_us },
                Err((what, error)) => MoveEvent::Failed {
                    kind,
                    what,
                    rejected: rejected(&error),
                    error: error.to_string(),
                    was_moving,
                },
            };
            let _ = events.send((generation, event.into()));
        });
    }

    pub(super) fn move_event(&mut self, generation: u64, event: MoveEvent) {
        let latest = generation == self.motion_generation;
        match event {
            MoveEvent::ForeignAborted => {
                self.log(LogKind::Info, "aborted a trajectory this app did not start");
            }
            MoveEvent::Accepted { kind, at_us } => {
                if latest && kind != MoveKind::Rate {
                    self.jog.target_accepted(at_us);
                }
            }
            MoveEvent::Failed {
                kind,
                what,
                error,
                rejected,
                was_moving,
            } => {
                let log_kind = if rejected {
                    LogKind::Rejected
                } else {
                    LogKind::Warning
                };
                self.log(log_kind, format!("{what} not accepted: {error}"));
                // A newer command has replaced this one; its own result decides.
                if !latest {
                    return;
                }
                if rejected {
                    self.manual_moved = was_moving;
                }
                match kind {
                    MoveKind::Rate => {
                        self.jog.release_all();
                        // An earlier rate may still drive the mount, or a timed-out one
                        // may have reached it.
                        if self.manual_moved {
                            self.stop();
                        }
                    }
                    MoveKind::Step | MoveKind::GoTo => {
                        self.jog.forget_target();
                        // It may have replaced a stop before that was sent: a rate jog
                        // of this app may still drive the mount.
                        if was_moving {
                            self.stop();
                        }
                    }
                }
            }
        }
    }

    /// Whether a command that moves the mount may be sent now; says why not in the log.
    /// Stop is not one of them: it waits for the link.
    pub(super) fn connected_for(&mut self, what: &str) -> bool {
        if self.session.is_none() {
            self.log(LogKind::Warning, format!("{what}: not connected"));
            return false;
        }
        if matches!(self.connection, ConnectionView::Reconnecting { .. }) {
            self.log(
                LogKind::Warning,
                format!("{what}: reconnecting — try again when the link is back"),
            );
            return false;
        }
        true
    }

    fn jog_command(&mut self, command: Option<JogCommand>) {
        match command {
            Some(JogCommand::Rate(az, el)) => self.send_move(MoveKind::Rate, Move::Rate(az, el)),
            Some(JogCommand::Stop) => self.stop(),
            None => {}
        }
    }

    pub(super) fn jog_pressed(&mut self, dir: Dir) {
        if self.jog.view.mode == JogMode::Rate
            && self.connected_for("jog")
            && !self.orienting_for("jog")
        {
            let command = self.jog.press(dir);
            self.jog_command(command);
        }
    }

    pub(super) fn jog_released(&mut self, dir: Dir) {
        let command = self.jog.release(dir);
        self.jog_command(command);
    }

    pub(super) fn jog_mode(&mut self, mode: JogMode) {
        let command = self.jog.set_mode(mode);
        self.jog_command(command);
    }

    pub(super) fn set_rate(&mut self, rate_dps: f64) {
        if !positive(rate_dps) {
            self.log(LogKind::Warning, format!("jog rate {rate_dps} °/s refused"));
            return;
        }
        let command = self.jog.set_rate(rate_dps);
        self.jog_command(command);
    }

    pub(super) fn set_step(&mut self, step_deg: f64) {
        if positive(step_deg) {
            self.jog.view.step_deg = step_deg;
        } else {
            self.log(LogKind::Warning, format!("step {step_deg} ° refused"));
        }
    }

    /// A step or go-to while a rate jog is held is refused: if the telescope rejected it,
    /// the rate would go on with nothing held to stop it.
    pub(super) fn jog_held_for(&mut self, what: &str) -> bool {
        let held = !self.jog.view.held.is_empty();
        if held {
            self.log(LogKind::Warning, format!("{what}: release the jog first"));
        }
        held
    }

    /// A step, go-to or track start is refused while a stop is still being retried: it
    /// would replace the stop, and if the telescope rejected it nothing would stop a jog.
    pub(super) fn stop_pending_for(&mut self, what: &str) -> bool {
        let pending = self.stop_unconfirmed.is_some();
        if pending {
            self.log(
                LogKind::Warning,
                format!("stop not confirmed yet — {what} refused"),
            );
        }
        pending
    }

    pub(super) fn step(&mut self, dir: Dir) {
        if !self.connected_for("step")
            || self.jog_held_for("step")
            || self.stop_pending_for("step")
            || self.orienting_for("step")
        {
            return;
        }
        match self.jog.step(dir, self.telemetry.as_ref()) {
            Some((az, el)) => self.send_move(MoveKind::Step, Move::GoTo(az, el)),
            None => self.log(LogKind::Warning, "step: no telemetry to start from"),
        }
    }

    pub(super) fn go_to(&mut self, az_deg: f64, el_deg: f64) {
        if !(az_deg.is_finite() && el_deg.is_finite()) {
            self.log(LogKind::Warning, "go-to: not a number");
            return;
        }
        if self.connected_for("go-to")
            && !self.jog_held_for("go-to")
            && !self.stop_pending_for("go-to")
            && !self.orienting_for("go-to")
        {
            self.jog.go_to(az_deg, el_deg);
            self.send_move(MoveKind::GoTo, Move::GoTo(az_deg, el_deg));
        }
    }

    /// Focus loss or a page change: a held jog stops, as the key-up may never come.
    pub(super) fn release_jog(&mut self, why: &str) {
        if let Some(command) = self.jog.release_all() {
            self.log(LogKind::Info, format!("jog stopped: {why}"));
            self.jog_command(Some(command));
        }
    }

    /// When the watchdog fires if no heartbeat comes; only armed while a jog is held.
    pub(super) fn watchdog_deadline(&self) -> Instant {
        self.last_heartbeat + self.config.heartbeat_timeout
    }

    pub(super) fn watchdog_fired(&mut self) {
        let silent = self.last_heartbeat.elapsed();
        if silent >= self.config.heartbeat_timeout && self.jog.release_all().is_some() {
            self.log(
                LogKind::Warning,
                format!(
                    "jog stopped: UI unresponsive (no heartbeat for {} ms)",
                    silent.as_millis()
                ),
            );
            self.stop();
        }
    }
}
