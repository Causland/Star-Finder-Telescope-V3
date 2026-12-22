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
}

impl Run {
    pub(crate) fn new(
        session: Session,
        path: Arc<dyn Path>,
        config: TrackerConfig,
        id: u32,
        claim: TrackingClaim,
    ) -> Self {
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
        }
    }

    pub(crate) fn subscribe(&self) -> watch::Receiver<TrackerStatus> {
        self.status.subscribe()
    }

    /// Uploads the first points and starts the trajectory.
    pub(crate) async fn start(&mut self) -> Result<(), TrackError> {
        self.upload(Upload::Append).await?;
        if self.last_point_us.is_none() {
            return Err(TrackError::PathEnded);
        }
        self.telemetry_before_start = self.session.state().borrow().telemetry_count;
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
                        Ok(()) => self.observed_end(),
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
                        let result = abort_unless_closed(&self.session).await;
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
                        if let Err(end) = self.replace_path(path, reply).await {
                            self.end(end).await;
                            return;
                        }
                    }
                    // The Tracker was dropped: the track goes on.
                    None => handle_alive = false,
                },
                _ = tick.tick() => {
                    if let Some(end) = self.observed_end() {
                        self.end(end).await;
                        return;
                    }
                    if let Err(error) = self.top_up().await {
                        let end = self.failure(&error);
                        self.end(end).await;
                        return;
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

    fn link_closed_end(&self) -> Option<TrackEnd> {
        match &self.session.state().borrow().link {
            LinkState::Closed { reason } => Some(TrackEnd::LinkClosed {
                reason: reason.clone(),
            }),
            // Until a track can wait out a drop, an upload that fails while reconnecting
            // ends it as `Failed`.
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

fn is_point_in_past(error: &TrackError) -> bool {
    matches!(
        error,
        TrackError::Session(SessionError::Rejected {
            reason: RejectReason::PointInPast,
            ..
        })
    )
}
