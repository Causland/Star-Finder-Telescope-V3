//! The tracker's uploads and its background task.

use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};

use starfinder_proto::{
    Mode, RejectReason, TrajectoryAbort, TrajectoryAppend, TrajectoryStart, request,
};
use tokio::sync::{mpsc, oneshot, watch};
use tokio::time::MissedTickBehavior;

use super::path::Path;
use super::plan::{self, Grid, MAX_BATCH_POINTS, TrackerConfig};
use super::{TrackEnd, TrackError, TrackPhase, TrackerMessage, TrackerStatus, TrackingClaim};
use crate::session::{LinkState, Session, SessionError, expect_accepted};
use crate::time_sync::{TimeSyncEstimate, micros};

/// The time sync estimate and the telescope clock now, by it.
pub(crate) fn telescope_now(session: &Session) -> Result<(TimeSyncEstimate, u64), TrackError> {
    let estimate = session.state().borrow().time_sync;
    let estimate = estimate.ok_or(TrackError::NoTimeSync)?;
    Ok((estimate, estimate.to_telescope_us(SystemTime::now())))
}

/// Sends `TrajectoryAbort` unless the link is already closed. A link that closes before
/// the abort is answered counts as closed: either way the telescope runs out its buffer.
pub(crate) async fn abort_unless_closed(session: &Session) -> Result<(), TrackError> {
    if matches!(session.state().borrow().link, LinkState::Closed { .. }) {
        return Ok(());
    }
    match session
        .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
        .await
    {
        Ok(response) => Ok(expect_accepted(response)?),
        Err(SessionError::Closed { .. }) => Ok(()),
        Err(error) => Err(error.into()),
    }
}

/// How often a stop asked for while the link is down is offered to the session again.
const STOP_RETRY: Duration = Duration::from_millis(50);

/// Aborts the trajectory for a stop, so that it is not lost while the link is down: if the
/// abort fails with `Reconnecting`, or the link is being redialled, the session is asked to
/// send the stop first after its next `Hello` (`stop_when_reconnected`); until that is
/// taken, or an abort goes through, this tries again every `STOP_RETRY`. The window where
/// the link has died but `Reconnecting` is not yet published is covered by the retry.
pub(crate) async fn stop_abort(session: &Session) -> Result<(), TrackError> {
    loop {
        let reconnecting = matches!(
            session.state().borrow().link,
            LinkState::Reconnecting { .. }
        );
        if !reconnecting {
            match abort_unless_closed(session).await {
                Err(TrackError::Session(SessionError::Reconnecting)) => {}
                result => return result,
            }
        }
        if session.stop_when_reconnected() {
            return Ok(());
        }
        tokio::time::sleep(STOP_RETRY).await;
    }
}

/// After the accepted start, how long telemetry outside Trajectory is taken as sent
/// before the start took effect, unless Trajectory telemetry came first.
const START_GRACE: Duration = Duration::from_millis(500);

/// Which points an upload sends.
#[derive(Clone, Copy, PartialEq)]
enum Upload {
    /// From after the last uploaded point: the first upload, or a top-up.
    Append,
    /// From now plus the margin, replacing the buffered points from there on.
    Splice,
}

/// One track: what is uploaded so far, and its status.
pub(crate) struct Run {
    session: Session,
    path: Arc<dyn Path>,
    config: TrackerConfig,
    id: u32,
    /// Set by the first upload: its first point is the origin.
    grid: Option<Grid>,
    last_point_us: Option<u64>,
    /// The path's end is uploaded: nothing more to top up.
    end_uploaded: bool,
    status: watch::Sender<TrackerStatus>,
    claim: TrackingClaim,
    /// When `TrajectoryStart` was accepted.
    started: Option<Instant>,
    /// The session's telemetry count when the start was sent: telemetry up to it is
    /// older than the trajectory.
    telemetry_before_start: u64,
    /// Telemetry since the start has shown Trajectory.
    seen_trajectory: bool,
    /// The link dropped: the track waits for it, keeping the path and what was uploaded.
    waiting: bool,
    /// `reconnects` and `clock_resets` of the session as far as the track has dealt with.
    known_reconnects: u32,
    known_clock_resets: u32,
    /// After a reconnect, the telemetry count to get past before deciding what the
    /// telescope did meanwhile: the decision needs telemetry from after the reconnect.
    decide_after: Option<u64>,
    /// A clearing abort was accepted, so points may have been sent since: a failed start
    /// then aborts. Before it, nothing of this track can be on the telescope.
    cleared: bool,
}

impl Run {
    pub(crate) fn new(
        session: Session,
        path: Arc<dyn Path>,
        config: TrackerConfig,
        id: u32,
        claim: TrackingClaim,
    ) -> Self {
        let (known_reconnects, known_clock_resets) = {
            let state = session.state();
            let state = state.borrow();
            (state.reconnects, state.clock_resets)
        };
        let (status, _) = watch::channel(TrackerStatus {
            phase: TrackPhase::Starting,
            trajectory_id: id,
            uploads: 0,
            points_uploaded: 0,
            last_point_us: None,
            buffered_horizon: None,
            retries: 0,
            last_error: None,
        });
        Run {
            session,
            path,
            config,
            id,
            grid: None,
            last_point_us: None,
            end_uploaded: false,
            status,
            claim,
            started: None,
            telemetry_before_start: 0,
            seen_trajectory: false,
            waiting: false,
            known_reconnects,
            known_clock_resets,
            decide_after: None,
            cleared: false,
        }
    }

    pub(crate) fn subscribe(&self) -> watch::Receiver<TrackerStatus> {
        self.status.subscribe()
    }

    /// Uploads the first points and starts the trajectory. `reconnects` is the session's
    /// count the start is made under: a different count by the start means the link
    /// dropped and came back meanwhile.
    async fn start(&mut self, reconnects: u32) -> Result<(), TrackError> {
        self.upload(Upload::Append).await?;
        if self.last_point_us.is_none() {
            return Err(TrackError::PathEnded);
        }
        let (now_reconnects, telemetry_count) = {
            let state = self.session.state();
            let state = state.borrow();
            (state.reconnects, state.telemetry_count)
        };
        // The link dropped and came back during the upload: what is buffered is not known,
        // so the start is redone from the clear (and a reboot found) as for any drop.
        if now_reconnects != reconnects {
            return Err(SessionError::Reconnecting.into());
        }
        self.telemetry_before_start = telemetry_count;
        let response = self
            .session
            .request(request::Command::TrajectoryStart(TrajectoryStart {}))
            .await?;
        expect_accepted(response)?;
        self.started = Some(Instant::now());
        let phase = self.running_phase();
        self.status.send_modify(|s| s.phase = phase);
        Ok(())
    }

    /// Clears the telescope's buffer and `start`s, redone from the clear whenever the link
    /// drops before the start is acknowledged, once the link is back. A telescope that
    /// rebooted meanwhile ends it with `TelescopeRebooted`, with nothing more sent.
    pub(crate) async fn start_through_drops(&mut self) -> Result<(), TrackError> {
        let mut result = self.restart(self.known_reconnects).await;
        while matches!(result, Err(TrackError::Session(SessionError::Reconnecting))) {
            self.wait_connected().await?;
            result = self.restart(self.known_reconnects).await;
        }
        result
    }

    /// Waits for the link to be back after the drop the track saw, and takes the session's
    /// counts as dealt with. A closed link is an error, and so is a telescope that
    /// rebooted while the link was down.
    async fn wait_connected(&mut self) -> Result<(), TrackError> {
        let known = self.known_reconnects;
        let mut state = self.session.state();
        let state = state
            .wait_for(|s| match s.link {
                LinkState::Connected => s.reconnects > known,
                LinkState::Reconnecting { .. } => false,
                LinkState::Closed { .. } => true,
            })
            .await
            .map_err(|_| SessionError::Closed {
                reason: "the session ended".into(),
            })?;
        if let LinkState::Closed { reason } = &state.link {
            return Err(SessionError::Closed {
                reason: reason.clone(),
            }
            .into());
        }
        if state.clock_resets > self.known_clock_resets {
            return Err(TrackError::TelescopeRebooted);
        }
        self.known_reconnects = state.reconnects;
        Ok(())
    }

    /// Clears the telescope's buffer and starts the same path afresh, under the session's
    /// `reconnects` count (see `start`).
    async fn restart(&mut self, reconnects: u32) -> Result<(), TrackError> {
        abort_unless_closed(&self.session).await?;
        self.cleared = true;
        self.grid = None;
        self.last_point_us = None;
        self.end_uploaded = false;
        self.started = None;
        self.seen_trajectory = false;
        self.status.send_modify(|s| s.phase = TrackPhase::Starting);
        self.start(reconnects).await
    }

    /// Tops up on every `step`, splices in replaced paths, and watches the session,
    /// until the track ends.
    pub(crate) async fn run(mut self, mut messages: mpsc::Receiver<TrackerMessage>) {
        let mut tick = tokio::time::interval(self.config.step);
        tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
        let mut state = self.session.state();
        let mut handle_alive = true;
        loop {
            // Each arm runs to completion before the next is picked, so a stop or a
            // splice never overtakes an upload that is already being sent, and top-ups
            // never run inside a splice. Every arm first looks for an end the session
            // shows, so nothing more is appended once one is seen. Session changes are
            // looked at first, so an end the telescope shows wins over a stop that came
            // with it.
            tokio::select! {
                biased;
                changed = state.changed() => {
                    let end = match changed {
                        Ok(()) => match self.observed_end() {
                            Some(end) => Some(end),
                            None => self.check_link().await,
                        },
                        // The command task is gone, and the link with it.
                        Err(_) => Some(self.link_closed_end().unwrap_or(TrackEnd::LinkClosed {
                            reason: "the session ended".into(),
                        })),
                    };
                    if let Some(end) = end {
                        self.end(end).await;
                        return;
                    }
                }
                message = messages.recv(), if handle_alive => match message {
                    Some(TrackerMessage::Stop(reply)) => {
                        // An end the session already shows is why the track ended, not
                        // the stop; the abort is sent all the same.
                        let end = self.observed_end().unwrap_or(TrackEnd::Stopped);
                        let result = stop_abort(&self.session).await;
                        if let Err(error) = &result {
                            self.status
                                .send_modify(|s| s.last_error = Some(error.to_string()));
                        }
                        self.end(end).await;
                        let _ = reply.send(result);
                        return;
                    }
                    Some(TrackerMessage::ReplacePath(path, reply)) => {
                        if let Some(end) = self.observed_end() {
                            self.end(end).await;
                            let _ = reply.send(Err(TrackError::NotTracking));
                            return;
                        }
                        if self.waiting {
                            // Resuming or restarting after the reconnect uses it.
                            self.path = path;
                            let _ = reply.send(Ok(()));
                        } else if let Err(end) = self.replace_path(path, reply).await {
                            self.end(end).await;
                            return;
                        }
                    }
                    // The Tracker was dropped: the track goes on.
                    None => handle_alive = false,
                },
                _ = tick.tick() => {
                    let end = match self.observed_end() {
                        Some(end) => Some(end),
                        None => self.check_link().await,
                    };
                    if let Some(end) = end {
                        self.end(end).await;
                        return;
                    }
                    if !self.waiting
                        && let Err(error) = self.top_up().await
                    {
                        if is_reconnecting(&error) {
                            self.enter_waiting();
                        } else {
                            let end = self.failure(&error);
                            self.end(end).await;
                            return;
                        }
                    }
                }
            }
        }
    }

    /// Splices `path` in and answers `reply`. Gives the track's end if the splice failed
    /// it; a path that could not be sampled is refused and the old one kept.
    async fn replace_path(
        &mut self,
        path: Arc<dyn Path>,
        reply: oneshot::Sender<Result<(), TrackError>>,
    ) -> Result<(), TrackEnd> {
        let previous = std::mem::replace(&mut self.path, path);
        let uploads = self.status.borrow().uploads;
        let result = self.upload(Upload::Splice).await;
        let nothing_sent = self.status.borrow().uploads == uploads;
        let outcome = match &result {
            Ok(()) => {
                let phase = self.running_phase();
                self.status.send_if_modified(|s| {
                    let changed = s.phase != phase;
                    s.phase = phase;
                    changed
                });
                Ok(())
            }
            Err(TrackError::PathEnded | TrackError::InvalidPath(_)) if nothing_sent => {
                self.path = previous;
                Ok(())
            }
            // The link dropped: the new path is kept, and the track waits.
            Err(error) if is_reconnecting(error) => {
                self.enter_waiting();
                let _ = reply.send(Ok(()));
                return Ok(());
            }
            Err(error) => Err(self.failure(error)),
        };
        let _ = reply.send(result);
        outcome
    }

    /// Uploads more points once the buffered horizon drops below `refill_below`.
    async fn top_up(&mut self) -> Result<(), TrackError> {
        let Some(last_point_us) = self.last_point_us else {
            return Ok(());
        };
        let (_, now_us) = telescope_now(&self.session)?;
        let horizon = Duration::from_micros(last_point_us.saturating_sub(now_us));
        // The horizon shrinks on every tick: keep it fresh for readers, but wake
        // watchers only for uploads and phase changes.
        self.status.send_if_modified(|s| {
            s.buffered_horizon = Some(horizon);
            false
        });
        if self.end_uploaded || horizon >= self.config.refill_below {
            return Ok(());
        }
        self.upload(Upload::Append).await?;
        let phase = self.running_phase();
        self.status.send_if_modified(|s| {
            let changed = s.phase != phase;
            s.phase = phase;
            changed
        });
        Ok(())
    }

    /// Uploads up to `lead` ahead, retrying once from twice the margin if the telescope
    /// finds a point already past.
    async fn upload(&mut self, kind: Upload) -> Result<(), TrackError> {
        match self.upload_from_margins(kind, 1).await {
            Err(error) if is_point_in_past(&error) => {
                self.status.send_modify(|s| {
                    s.retries += 1;
                    s.last_error = Some(error.to_string());
                });
                self.upload_from_margins(kind, 2).await
            }
            result => result,
        }
    }

    /// Uploads the path from the next grid time at least `margins` margins past now (for
    /// an append, also after the last uploaded point) to `lead` past now, in batches.
    async fn upload_from_margins(&mut self, kind: Upload, margins: u32) -> Result<(), TrackError> {
        let (estimate, now_us) = telescope_now(&self.session)?;
        let margin = plan::margin(&self.config, &estimate) * margins;
        let earliest_us = now_us.saturating_add(micros(margin));
        let grid = *self.grid.get_or_insert(Grid {
            origin_us: earliest_us,
            // `validate` makes the step at least 1 µs.
            step_us: micros(self.config.step),
        });
        let from_us = match (kind, self.last_point_us) {
            (Upload::Append, Some(last)) => earliest_us.max(last.saturating_add(1)),
            _ => earliest_us,
        };
        let until_us = now_us.saturating_add(micros(self.config.lead));
        let points = plan::sample(&*self.path, &estimate, grid, from_us, until_us)?;
        if kind == Upload::Splice && points.is_empty() {
            return Err(TrackError::PathEnded);
        }
        for batch in points.chunks(MAX_BATCH_POINTS) {
            let response = self
                .session
                .request(request::Command::TrajectoryAppend(TrajectoryAppend {
                    trajectory_id: self.id,
                    points: batch.to_vec(),
                }))
                .await?;
            expect_accepted(response)?;
            let last_us = batch[batch.len() - 1].t_us;
            self.last_point_us = Some(last_us);
            self.status.send_modify(|s| {
                s.uploads += 1;
                s.points_uploaded += batch.len() as u64;
                s.last_point_us = Some(last_us);
                s.buffered_horizon = Some(Duration::from_micros(last_us.saturating_sub(now_us)));
            });
        }
        // `sample` covers the path up to its end when the end is within this upload.
        let end_us = self.path.end().map(|end| estimate.to_telescope_us(end));
        self.end_uploaded = end_us.is_some_and(|end| end <= until_us);
        Ok(())
    }

    /// After a failed start, `abort_best_effort` unless the clearing abort never went
    /// through: then nothing of this track was sent.
    pub(crate) async fn abort_failed_start(&self) {
        if self.cleared {
            self.abort_best_effort().await;
        }
    }

    /// Aborts the trajectory unless the link is closed, so accepted points do not run
    /// with nothing topping them up. A failed abort is only recorded in `last_error`.
    pub(crate) async fn abort_best_effort(&self) {
        if let Err(error) = abort_unless_closed(&self.session).await {
            self.status
                .send_modify(|s| s.last_error = Some(format!("abort failed: {error}")));
        }
    }

    /// An end the session shows: the link closed, or the telescope left Trajectory.
    /// Telemetry from before the start is not looked at, and telemetry outside
    /// Trajectory only once Trajectory was seen or the start grace is over.
    fn observed_end(&mut self) -> Option<TrackEnd> {
        if let Some(end) = self.link_closed_end() {
            return Some(end);
        }
        let state = self.session.state();
        let state = state.borrow();
        // Telemetry from a drop, or from before the track has dealt with its reconnect,
        // says nothing about the track: `check_link` decides from it.
        if self.waiting
            || state.reconnects != self.known_reconnects
            || matches!(state.link, LinkState::Reconnecting { .. })
        {
            return None;
        }
        if state.telemetry_count <= self.telemetry_before_start {
            return None;
        }
        let telemetry = &state.telemetry.as_ref()?.message;
        let mode = telemetry.mode();
        if mode == Mode::Trajectory {
            self.seen_trajectory = true;
            return None;
        }
        let in_grace = self.started.is_none_or(|at| at.elapsed() < START_GRACE);
        if in_grace && !self.seen_trajectory {
            return None;
        }
        let path_end_us = self
            .path
            .end()
            .zip(state.time_sync)
            .map(|(end, estimate)| estimate.to_telescope_us(end));
        Some(plan::classify_end(
            mode,
            path_end_us,
            telemetry.telescope_time_us,
        ))
    }

    fn enter_waiting(&mut self) {
        if !self.waiting {
            self.waiting = true;
            self.status.send_modify(|s| s.phase = TrackPhase::Waiting);
        }
    }

    /// Looks at the link after a drop: keeps waiting while it is down, and once it is back
    /// and telemetry from after it has come, resumes the track or gives its end by what the
    /// telescope did meanwhile.
    async fn check_link(&mut self) -> Option<TrackEnd> {
        let (link, reconnects, clock_resets, telemetry_count, telemetry, time_sync) = {
            let state = self.session.state();
            let state = state.borrow();
            (
                state.link.clone(),
                state.reconnects,
                state.clock_resets,
                state.telemetry_count,
                state.telemetry.as_ref().map(|t| t.message.mode()),
                state.time_sync,
            )
        };
        match link {
            LinkState::Closed { .. } => return self.link_closed_end(),
            LinkState::Reconnecting { .. } => {
                self.enter_waiting();
                self.decide_after = None;
                return None;
            }
            LinkState::Connected => {}
        }
        // Nothing dropped yet, or a failed upload told of a drop the session has not
        // shown: keep waiting for it.
        if reconnects == self.known_reconnects {
            return None;
        }
        self.enter_waiting();
        if clock_resets > self.known_clock_resets {
            return Some(TrackEnd::TelescopeRebooted);
        }
        let estimate = time_sync?;
        let now_us = estimate.to_telescope_us(SystemTime::now());
        if self
            .path
            .end()
            .is_some_and(|end| estimate.to_telescope_us(end) <= now_us)
        {
            return Some(TrackEnd::Completed);
        }
        let after = *self.decide_after.get_or_insert(telemetry_count);
        if telemetry_count <= after {
            return None;
        }
        let mode = telemetry?;
        let outcome = if self.started.is_none() {
            self.restart(reconnects).await
        } else {
            match mode {
                Mode::Trajectory => self.resume().await,
                Mode::Hold if self.last_point_us.is_none_or(|last| last <= now_us) => {
                    self.restart(reconnects).await
                }
                mode => return Some(TrackEnd::TelescopeEnded { mode }),
            }
        };
        match outcome {
            Ok(()) => {
                self.waiting = false;
                self.decide_after = None;
                self.known_reconnects = reconnects;
                self.known_clock_resets = clock_resets;
                let phase = self.running_phase();
                self.status.send_modify(|s| s.phase = phase);
                None
            }
            // Dropped again: wait for the next reconnect and decide anew.
            Err(error) if is_reconnecting(&error) => {
                self.decide_after = None;
                None
            }
            Err(TrackError::PathEnded) => Some(TrackEnd::Completed),
            Err(error) => Some(self.failure(&error)),
        }
    }

    /// The telescope still runs the trajectory: splices the path in from the margin on, in
    /// case an upload cut off by the drop was applied after all, and tops up from there.
    async fn resume(&mut self) -> Result<(), TrackError> {
        self.seen_trajectory = true;
        match self.upload(Upload::Splice).await {
            // Everything up to the path's end is uploaded already.
            Err(TrackError::PathEnded) => {
                self.end_uploaded = true;
                Ok(())
            }
            result => result,
        }
    }

    fn link_closed_end(&self) -> Option<TrackEnd> {
        match &self.session.state().borrow().link {
            LinkState::Closed { reason } => Some(TrackEnd::LinkClosed {
                reason: reason.clone(),
            }),
            // The track waits out a drop.
            LinkState::Connected | LinkState::Reconnecting { .. } => None,
        }
    }

    /// Records `error` and says how it ends the track: an upload that failed because
    /// the link closed ends it as `LinkClosed`.
    fn failure(&self, error: &TrackError) -> TrackEnd {
        let reason = error.to_string();
        self.status
            .send_modify(|s| s.last_error = Some(reason.clone()));
        self.link_closed_end().unwrap_or(TrackEnd::Failed(reason))
    }

    fn running_phase(&self) -> TrackPhase {
        if self.end_uploaded {
            TrackPhase::Finishing
        } else {
            TrackPhase::Tracking
        }
    }

    /// Frees the session for another track, then publishes the end. A failed track
    /// first aborts the trajectory, best effort.
    async fn end(self, end: TrackEnd) {
        if matches!(end, TrackEnd::Failed(_)) {
            self.abort_best_effort().await;
        }
        let Run { status, claim, .. } = self;
        drop(claim);
        status.send_modify(|s| s.phase = TrackPhase::Ended(end));
    }
}

fn is_reconnecting(error: &TrackError) -> bool {
    matches!(error, TrackError::Session(SessionError::Reconnecting))
}

fn is_point_in_past(error: &TrackError) -> bool {
    matches!(
        error,
        TrackError::Session(SessionError::Rejected {
            reason: RejectReason::PointInPast,
            ..
        })
    )
}
