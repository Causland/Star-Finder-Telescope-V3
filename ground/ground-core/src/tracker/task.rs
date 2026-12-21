//! The tracker's uploads and its background task.

use std::sync::Arc;
use std::time::{Duration, SystemTime};

use starfinder_proto::{RejectReason, TrajectoryAbort, TrajectoryAppend, TrajectoryStart, request};
use tokio::sync::{mpsc, watch};
use tokio::time::MissedTickBehavior;

use super::path::Path;
use super::plan::{self, Grid, MAX_BATCH_POINTS, TrackerConfig};
use super::{TrackEnd, TrackError, TrackPhase, TrackerMessage, TrackerStatus, TrackingClaim};
use crate::session::{Session, SessionError, expect_accepted};
use crate::time_sync::{TimeSyncEstimate, micros};

/// The time sync estimate and the telescope clock now, by it.
pub(crate) fn telescope_now(session: &Session) -> Result<(TimeSyncEstimate, u64), TrackError> {
    let estimate = session.state().borrow().time_sync;
    let estimate = estimate.ok_or(TrackError::NoTimeSync)?;
    Ok((estimate, estimate.to_telescope_us(SystemTime::now())))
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
        }
    }

    pub(crate) fn subscribe(&self) -> watch::Receiver<TrackerStatus> {
        self.status.subscribe()
    }

    /// Uploads the first points and starts the trajectory.
    pub(crate) async fn start(&mut self) -> Result<(), TrackError> {
        self.upload().await?;
        if self.last_point_us.is_none() {
            return Err(TrackError::PathEnded);
        }
        let response = self
            .session
            .request(request::Command::TrajectoryStart(TrajectoryStart {}))
            .await?;
        expect_accepted(response)?;
        let phase = self.running_phase();
        self.status.send_modify(|s| s.phase = phase);
        Ok(())
    }

    /// Tops up on every `step` until stopped or an upload fails.
    pub(crate) async fn run(mut self, mut messages: mpsc::Receiver<TrackerMessage>) {
        let mut tick = tokio::time::interval(self.config.step);
        tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
        let mut handle_alive = true;
        loop {
            // A tick's top-up runs to completion before the next message is read, so a
            // stop never overtakes an append that is already being sent.
            tokio::select! {
                message = messages.recv(), if handle_alive => match message {
                    Some(TrackerMessage::Stop(reply)) => {
                        let result = self.abort().await;
                        if let Err(error) = &result {
                            self.status
                                .send_modify(|s| s.last_error = Some(error.to_string()));
                        }
                        self.end(TrackEnd::Stopped);
                        let _ = reply.send(result);
                        return;
                    }
                    Some(TrackerMessage::ReplacePath(..)) => {
                        unreachable!("replace_path is not written yet")
                    }
                    // The Tracker was dropped: the track goes on.
                    None => handle_alive = false,
                },
                _ = tick.tick() => {
                    if let Err(error) = self.top_up().await {
                        let reason = error.to_string();
                        self.status.send_modify(|s| s.last_error = Some(reason.clone()));
                        self.end(TrackEnd::Failed(reason));
                        return;
                    }
                }
            }
        }
    }

    /// Uploads more points once the buffered horizon drops below `refill_below`.
    async fn top_up(&mut self) -> Result<(), TrackError> {
        let Some(last_point_us) = self.last_point_us else {
            return Ok(());
        };
        let (_, now_us) = telescope_now(&self.session)?;
        let horizon = Duration::from_micros(last_point_us.saturating_sub(now_us));
        self.status
            .send_modify(|s| s.buffered_horizon = Some(horizon));
        if self.end_uploaded || horizon >= self.config.refill_below {
            return Ok(());
        }
        self.upload().await?;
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
    async fn upload(&mut self) -> Result<(), TrackError> {
        match self.upload_from_margins(1).await {
            Err(error) if is_point_in_past(&error) => {
                self.status.send_modify(|s| {
                    s.retries += 1;
                    s.last_error = Some(error.to_string());
                });
                self.upload_from_margins(2).await
            }
            result => result,
        }
    }

    /// Uploads the path from the next grid time after the last uploaded point, but at
    /// least `margins` margins past now, to `lead` past now, in batches.
    async fn upload_from_margins(&mut self, margins: u32) -> Result<(), TrackError> {
        let (estimate, now_us) = telescope_now(&self.session)?;
        let margin = plan::margin(&self.config, &estimate) * margins;
        let earliest_us = now_us.saturating_add(micros(margin));
        let grid = *self.grid.get_or_insert(Grid {
            origin_us: earliest_us,
            // `validate` makes the step at least 1 µs.
            step_us: micros(self.config.step),
        });
        let from_us = match self.last_point_us {
            Some(last) => earliest_us.max(last.saturating_add(1)),
            None => earliest_us,
        };
        let until_us = now_us.saturating_add(micros(self.config.lead));
        let points = plan::sample(&*self.path, &estimate, grid, from_us, until_us)?;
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

    async fn abort(&self) -> Result<(), TrackError> {
        let response = self
            .session
            .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
            .await?;
        Ok(expect_accepted(response)?)
    }

    fn running_phase(&self) -> TrackPhase {
        if self.end_uploaded {
            TrackPhase::Finishing
        } else {
            TrackPhase::Tracking
        }
    }

    /// Frees the session for another track, then publishes the end.
    fn end(self, end: TrackEnd) {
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
