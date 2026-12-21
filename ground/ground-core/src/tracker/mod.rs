//! Rolling trajectory tracker: follows a path by keeping the telescope's trajectory
//! buffer filled a little ahead of the clock.

pub mod path;
pub mod plan;
mod task;

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use starfinder_proto::{Mode, TrajectoryAbort, request};
use tokio::sync::{mpsc, oneshot, watch};

use self::path::Path;
use self::plan::TrackerConfig;
use self::task::Run;
use crate::session::{Session, SessionError, expect_accepted};
use crate::time_sync::micros;

#[derive(Debug, thiserror::Error)]
pub enum TrackError {
    #[error("{0}")]
    Session(#[from] SessionError),
    #[error("invalid tracker config: {0}")]
    Config(String),
    #[error("invalid path: {0}")]
    InvalidPath(String),
    #[error("the path has already ended")]
    PathEnded,
    #[error("a track is already running")]
    AlreadyTracking,
    #[error("the telescope is already running a trajectory")]
    TelescopeInTrajectory,
    #[error("no track is running")]
    NotTracking,
    #[error("no time sync with the telescope")]
    NoTimeSync,
}

/// Why a track finished.
#[derive(Clone, Debug, PartialEq)]
pub enum TrackEnd {
    /// The path ended and the telescope played out its trajectory.
    Completed,
    /// The caller stopped the track.
    Stopped,
    /// The telescope left trajectory mode on its own.
    TelescopeEnded { mode: Mode },
    /// The session to the telescope closed.
    LinkClosed { reason: String },
    /// The tracker gave up.
    Failed(String),
}

/// Where a track is in its life.
#[derive(Clone, Debug, PartialEq)]
pub enum TrackPhase {
    /// Clearing the buffer, uploading the first points and starting the trajectory.
    Starting,
    /// Running, topping up the buffer as the telescope plays it.
    Tracking,
    /// The path's end is uploaded; nothing more to top up.
    Finishing,
    Ended(TrackEnd),
}

/// A track's progress, published on a `watch` channel.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackerStatus {
    pub phase: TrackPhase,
    pub trajectory_id: u32,
    /// Accepted `TrajectoryAppend` batches.
    pub uploads: u32,
    pub points_uploaded: u64,
    /// Telescope time of the last uploaded point.
    pub last_point_us: Option<u64>,
    /// How far the last uploaded point was ahead of the telescope clock when last checked.
    pub buffered_horizon: Option<Duration>,
    /// Uploads repeated after a `POINT_IN_PAST` rejection.
    pub retries: u32,
    pub last_error: Option<String>,
}

/// Sent by `Tracker` to its task.
pub(crate) enum TrackerMessage {
    #[expect(dead_code, reason = "sent by replace_path, which is not written yet")]
    ReplacePath(Arc<dyn Path>, oneshot::Sender<Result<(), TrackError>>),
    Stop(oneshot::Sender<Result<(), TrackError>>),
}

/// A running track; see `Session::track`.
///
/// Dropping the `Tracker` does not stop the track: its task keeps topping up the
/// telescope's buffer until the track ends on its own. `stop()` is the way to stop it.
pub struct Tracker {
    messages: mpsc::Sender<TrackerMessage>,
    status: watch::Receiver<TrackerStatus>,
}

impl Tracker {
    /// The latest status; `changed()` / `wait_for()` follow updates.
    pub fn status(&self) -> watch::Receiver<TrackerStatus> {
        self.status.clone()
    }

    /// Resolves when the track ends, with why.
    pub async fn finished(&self) -> TrackEnd {
        let mut status = self.status.clone();
        let ended = status
            .wait_for(|s| matches!(s.phase, TrackPhase::Ended(_)))
            .await
            .map(|s| s.phase.clone());
        match ended {
            Ok(TrackPhase::Ended(end)) => end,
            _ => TrackEnd::Failed("the tracker task stopped without ending the track".into()),
        }
    }

    /// Stops topping up, then aborts the trajectory (`TrajectoryAbort`), and waits for the
    /// task to end the track as `Stopped`. A track that has already ended is left as it
    /// ended, and nothing is sent.
    pub async fn stop(self) -> Result<(), TrackError> {
        let (reply, result) = oneshot::channel();
        if self
            .messages
            .send(TrackerMessage::Stop(reply))
            .await
            .is_err()
        {
            return Ok(());
        }
        // A dropped reply means the track ended on its own before seeing the stop.
        result.await.unwrap_or(Ok(()))
    }
}

/// Trajectory ids, fresh for every tracker in this process.
static NEXT_TRAJECTORY_ID: AtomicU32 = AtomicU32::new(1);

/// Holds the session's tracking flag; dropping it clears the flag.
pub(crate) struct TrackingClaim {
    session: Session,
}

impl TrackingClaim {
    fn new(session: &Session) -> Result<Self, TrackError> {
        if session.tracking().swap(true, Ordering::AcqRel) {
            return Err(TrackError::AlreadyTracking);
        }
        Ok(TrackingClaim {
            session: session.clone(),
        })
    }
}

impl Drop for TrackingClaim {
    fn drop(&mut self) {
        self.session.tracking().store(false, Ordering::Release);
    }
}

impl Session {
    /// Starts following `path`: clears the telescope's trajectory buffer, uploads the
    /// first `config.lead` of points, starts the trajectory, and leaves a task topping up
    /// the buffer. Returns once the start was accepted; errors up to then are returned
    /// here and leave no task behind.
    pub async fn track(
        &self,
        path: Arc<dyn Path>,
        config: TrackerConfig,
    ) -> Result<Tracker, TrackError> {
        plan::validate(&config)?;
        let claim = TrackingClaim::new(self)?;
        let in_trajectory = self
            .state()
            .borrow()
            .telemetry
            .as_ref()
            .is_some_and(|t| t.message.mode() == Mode::Trajectory);
        if in_trajectory {
            return Err(TrackError::TelescopeInTrajectory);
        }
        let (estimate, now_us) = task::telescope_now(self)?;
        let first_us = now_us.saturating_add(micros(plan::margin(&config, &estimate)));
        if let Some(end) = path.end()
            && estimate.to_telescope_us(end) < first_us
        {
            return Err(TrackError::PathEnded);
        }

        // Stale points, from anyone, must never run with this trajectory.
        let response = self
            .request(request::Command::TrajectoryAbort(TrajectoryAbort {}))
            .await?;
        expect_accepted(response)?;

        let id = NEXT_TRAJECTORY_ID.fetch_add(1, Ordering::Relaxed);
        let mut run = Run::new(self.clone(), path, config, id, claim);
        run.start().await?;
        let status = run.subscribe();
        let (messages, receiver) = mpsc::channel(4);
        tokio::spawn(run.run(receiver));
        Ok(Tracker { messages, status })
    }
}

#[cfg(test)]
mod tests {
    use super::path::{AxisTarget, Point, Sweep};
    use super::plan::{MAX_BATCH_POINTS, TrackerConfig};
    use super::*;
    use crate::test_support::{Fake, connected, send_telemetry, wait_state};
    use starfinder_proto::{RejectReason, Telemetry, TrajectoryAppend, request};
    use std::sync::atomic::Ordering;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, SystemTime};
    use tokio::time::{Instant, timeout};

    /// A command the fake received, with the stamp of the fake's last reply before it.
    #[derive(Clone, Debug)]
    struct Received {
        command: request::Command,
        clock_us: u64,
    }

    type Log = Arc<Mutex<Vec<Received>>>;

    /// Accepts every command, except that the first `rejections` appends get
    /// `POINT_IN_PAST`; logs them all.
    fn serve(fake: Fake, rejections: usize) -> Log {
        serve_with(fake, move |append| {
            (append < rejections).then_some(RejectReason::PointInPast)
        })
    }

    /// Accepts every command, except appends for which `reject(n)` (n counting appends
    /// from 0) gives a reason; logs them all.
    fn serve_with(
        mut fake: Fake,
        mut reject: impl FnMut(usize) -> Option<RejectReason> + Send + 'static,
    ) -> Log {
        let log = Log::default();
        let written = log.clone();
        tokio::spawn(async move {
            let mut appends = 0;
            while let Some(command) = fake.try_next_command().await {
                let rejection = match command {
                    request::Command::TrajectoryAppend(_) => {
                        appends += 1;
                        reject(appends - 1)
                    }
                    _ => None,
                };
                written.lock().unwrap().push(Received {
                    command,
                    clock_us: fake.clock_us,
                });
                match rejection {
                    Some(reason) => fake.reject(reason).await,
                    None => fake.accept().await,
                }
            }
        });
        log
    }

    fn commands(log: &Log) -> Vec<request::Command> {
        log.lock()
            .unwrap()
            .iter()
            .map(|r| r.command.clone())
            .collect()
    }

    fn appends(log: &Log) -> Vec<TrajectoryAppend> {
        commands(log)
            .into_iter()
            .filter_map(|command| match command {
                request::Command::TrajectoryAppend(append) => Some(append),
                _ => None,
            })
            .collect()
    }

    async fn wait_log(log: &Log, within: Duration, mut f: impl FnMut(&[Received]) -> bool) {
        let deadline = Instant::now() + within;
        while !f(&log.lock().unwrap()) {
            assert!(
                Instant::now() < deadline,
                "the fake never saw the expected commands; saw {:?}",
                commands(log)
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    fn is_abort(command: &request::Command) -> bool {
        matches!(command, request::Command::TrajectoryAbort(_))
    }

    fn is_start(command: &request::Command) -> bool {
        matches!(command, request::Command::TrajectoryStart(_))
    }

    fn config() -> TrackerConfig {
        TrackerConfig {
            step: Duration::from_millis(100),
            lead: Duration::from_secs(6),
            refill_below: Duration::from_secs(3),
            min_margin: Duration::from_millis(200),
        }
    }

    fn sweep() -> Arc<dyn Path> {
        Arc::new(Sweep {
            start_utc: SystemTime::now(),
            start: AxisTarget {
                az_deg: 0.0,
                el_deg: 45.0,
            },
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            end: None,
        })
    }

    fn rejected_point_in_past(result: &Result<Tracker, TrackError>) -> bool {
        matches!(
            result,
            Err(TrackError::Session(SessionError::Rejected {
                reason: RejectReason::PointInPast,
                ..
            }))
        )
    }

    #[tokio::test]
    async fn track_clears_then_uploads_then_starts() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let config = config();
        let tracker = session.track(sweep(), config.clone()).await.unwrap();

        let received = log.lock().unwrap().clone();
        let kinds: Vec<_> = received.iter().map(|r| &r.command).collect();
        assert_eq!(kinds.len(), 4, "{kinds:?}");
        assert!(is_abort(kinds[0]) && is_start(kinds[3]), "{kinds:?}");
        let batches = appends(&log);
        assert_eq!(batches.len(), 2);
        assert_eq!(batches[0].trajectory_id, batches[1].trajectory_id);
        assert!(batches.iter().all(|b| b.points.len() <= MAX_BATCH_POINTS));
        let times: Vec<u64> = batches
            .iter()
            .flat_map(|b| b.points.iter().map(|p| p.t_us))
            .collect();
        assert!(times.windows(2).all(|w| w[0] < w[1]), "{times:?}");
        // Points every step from now + margin to now + lead, both ends included (the
        // link is fast, so the margin is min_margin).
        let window = config.lead - config.min_margin;
        let expected = (window.as_micros() / config.step.as_micros()) as u64 + 1;
        assert_eq!(times.len() as u64, expected);
        // The abort's reply was stamped before the tracker read its clock, and the fake's
        // clock is real time, so the tracker's "now" is past that stamp.
        assert!(times[0] >= received[1].clock_us + 200_000, "{times:?}");

        let status = tracker.status().borrow().clone();
        assert_eq!(status.phase, TrackPhase::Tracking);
        assert_eq!(status.trajectory_id, batches[0].trajectory_id);
        assert_eq!(status.uploads, 2);
        assert_eq!(status.points_uploaded, expected);
        assert_eq!(status.last_point_us, times.last().copied());
        assert_eq!(status.retries, 0);
    }

    #[tokio::test]
    async fn point_in_past_is_retried_once_with_a_later_start() {
        let (session, fake) = connected().await;
        let log = serve(fake, 1);
        let tracker = session.track(sweep(), config()).await.unwrap();
        let batches = appends(&log);
        assert!(batches[1].points[0].t_us > batches[0].points[0].t_us);
        assert!(commands(&log).iter().any(is_start));
        assert_eq!(tracker.status().borrow().retries, 1);
    }

    #[tokio::test]
    async fn second_point_in_past_fails_the_track() {
        let (session, fake) = connected().await;
        let log = serve(fake, 2);
        let result = session.track(sweep(), config()).await;
        assert!(rejected_point_in_past(&result), "{:?}", result.err());
        assert!(!commands(&log).iter().any(is_start));
        assert!(!session.tracking().load(Ordering::Acquire));
    }

    #[tokio::test]
    async fn track_refuses_while_telescope_in_trajectory() {
        let (session, mut fake) = connected().await;
        send_telemetry(
            &session,
            Telemetry {
                telescope_time_us: 1,
                mode: Mode::Trajectory as i32,
                ..Default::default()
            },
        )
        .await;
        wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.mode() == Mode::Trajectory)
        })
        .await;
        let result = session.track(sweep(), config()).await;
        assert!(
            matches!(result, Err(TrackError::TelescopeInTrajectory)),
            "{:?}",
            result.err()
        );
        fake.expect_no_command(Duration::from_millis(250)).await;
        assert!(!session.tracking().load(Ordering::Acquire));
    }

    #[tokio::test]
    async fn second_track_is_refused() {
        let (session, fake) = connected().await;
        let _log = serve(fake, 0);
        let first = session.track(sweep(), config()).await.unwrap();
        let second = session.track(sweep(), config()).await;
        assert!(
            matches!(second, Err(TrackError::AlreadyTracking)),
            "{:?}",
            second.err()
        );
        first.stop().await.unwrap();
        session.track(sweep(), config()).await.unwrap();
    }

    #[tokio::test]
    async fn path_ending_before_the_margin_is_refused() {
        let (session, mut fake) = connected().await;
        let path = Arc::new(Point {
            target: AxisTarget {
                az_deg: 10.0,
                el_deg: 45.0,
            },
            at: SystemTime::now() + Duration::from_millis(50),
        });
        let result = session.track(path, config()).await;
        assert!(
            matches!(result, Err(TrackError::PathEnded)),
            "{:?}",
            result.err()
        );
        fake.expect_no_command(Duration::from_millis(250)).await;
        assert!(!session.tracking().load(Ordering::Acquire));
    }

    #[tokio::test]
    async fn top_up_appends_after_the_last_point() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let config = TrackerConfig {
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(500),
            ..config()
        };
        let _tracker = session.track(sweep(), config).await.unwrap();
        let first_upload = appends(&log).len();
        wait_log(&log, Duration::from_secs(2), |received| {
            received
                .iter()
                .filter(|r| matches!(r.command, request::Command::TrajectoryAppend(_)))
                .count()
                > first_upload
        })
        .await;
        let batches = appends(&log);
        let (before, top_up) = (&batches[first_upload - 1], &batches[first_upload]);
        assert_eq!(top_up.trajectory_id, before.trajectory_id);
        assert!(top_up.points[0].t_us > before.points.last().unwrap().t_us);
        let start = commands(&log).iter().position(is_start).unwrap();
        let top_up_at = commands(&log)
            .iter()
            .enumerate()
            .filter(|(_, c)| matches!(c, request::Command::TrajectoryAppend(_)))
            .nth(first_upload)
            .unwrap()
            .0;
        assert!(top_up_at > start);
    }

    #[tokio::test]
    async fn stop_aborts_after_stopping_uploads() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        // Refill on nearly every tick so a top-up is likely in flight when stop() comes.
        let config = TrackerConfig {
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(950),
            ..config()
        };
        let tracker = session.track(sweep(), config).await.unwrap();
        let status = tracker.status();
        tokio::time::sleep(Duration::from_millis(350)).await;
        tracker.stop().await.unwrap();
        assert_eq!(status.borrow().phase, TrackPhase::Ended(TrackEnd::Stopped));
        assert!(!session.tracking().load(Ordering::Acquire));

        // Nothing more is sent once stopped.
        tokio::time::sleep(Duration::from_millis(250)).await;
        let sent = commands(&log);
        let start = sent.iter().position(is_start).unwrap();
        let top_ups = sent[start..]
            .iter()
            .filter(|c| matches!(c, request::Command::TrajectoryAppend(_)))
            .count();
        assert!(top_ups > 0, "no top-up ran before the stop: {sent:?}");
        let last_abort = sent.iter().rposition(is_abort).unwrap();
        assert!(last_abort > start, "{sent:?}");
        assert_eq!(last_abort, sent.len() - 1, "{sent:?}");
    }

    #[tokio::test]
    async fn rejected_top_up_fails_the_track() {
        let (session, fake) = connected().await;
        // The first upload is one batch; every later append is a top-up.
        let _log = serve_with(fake, |append| {
            (append >= 1).then_some(RejectReason::BufferFull)
        });
        let config = TrackerConfig {
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(500),
            ..config()
        };
        let tracker = session.track(sweep(), config).await.unwrap();
        let end = timeout(Duration::from_secs(2), tracker.finished())
            .await
            .expect("the track did not end");
        assert!(
            matches!(&end, TrackEnd::Failed(reason) if reason.contains("BufferFull")),
            "{end:?}"
        );
        let status = tracker.status().borrow().clone();
        assert_eq!(status.phase, TrackPhase::Ended(end));
        assert!(status.last_error.is_some());
        assert!(!session.tracking().load(Ordering::Acquire));
    }

    #[tokio::test]
    async fn config_is_validated_before_sending() {
        let (session, mut fake) = connected().await;
        let config = TrackerConfig {
            refill_below: Duration::from_secs(7),
            ..config()
        };
        let result = session.track(sweep(), config).await;
        assert!(
            matches!(result, Err(TrackError::Config(_))),
            "{:?}",
            result.err()
        );
        fake.expect_no_command(Duration::from_millis(250)).await;
        assert!(!session.tracking().load(Ordering::Acquire));
    }
}
