//! Rolling trajectory tracker: follows a path by keeping the telescope's trajectory
//! buffer filled a little ahead of the clock.

pub mod path;
pub mod plan;
mod task;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::Duration;

use starfinder_proto::Mode;
use tokio::sync::{mpsc, oneshot, watch};

use self::path::Path;
use self::plan::TrackerConfig;
use self::task::Run;
use crate::session::{Session, SessionError, WeakSession};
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
    /// The telescope restarted while the link was down during the start: its clock and
    /// buffer are new, so the start is not redone on it.
    #[error("the telescope restarted while the link was down")]
    TelescopeRebooted,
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
    /// The telescope restarted while the link was down: its buffer and clock are new, so
    /// the track is not resumed.
    TelescopeRebooted,
    /// The session to the telescope closed.
    LinkClosed { reason: String },
    /// The tracker gave up. With the link still up, it sends `TrajectoryAbort` (best
    /// effort) before publishing this, so the telescope does not run out a buffer that
    /// nothing tops up; a failed abort shows only in `last_error`.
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
    /// The link is down; the path and what was uploaded are kept. The track resumes,
    /// restarts or ends by what the telescope did meanwhile once the link is back.
    Waiting,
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
    /// How far the last uploaded point was ahead of the telescope clock when last checked
    /// (every `step`). Checks alone do not wake watchers; uploads, retries, errors and
    /// phase changes do.
    pub buffered_horizon: Option<Duration>,
    /// Uploads repeated after a `POINT_IN_PAST` rejection.
    pub retries: u32,
    pub last_error: Option<String>,
}

/// Sent by `Tracker` to its task.
pub(crate) enum TrackerMessage {
    ReplacePath(Arc<dyn Path>, oneshot::Sender<Result<(), TrackError>>),
    Stop(oneshot::Sender<Result<(), TrackError>>),
}

/// A running track; see `Session::track`.
///
/// Dropping the `Tracker` does not stop the track: its task keeps topping up the
/// telescope's buffer until the track ends on its own. `stop()` is the way to stop it.
/// The `Tracker` does not hold the session open by itself.
pub struct Tracker {
    messages: mpsc::Sender<TrackerMessage>,
    status: watch::Receiver<TrackerStatus>,
    session: WeakSession,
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

    /// Switches the track to `path` without stopping: samples it from the telescope's
    /// now plus the margin, on the track's grid, to `lead` ahead, and uploads that under
    /// the same id, replacing the buffered points from there on. Returns once the splice
    /// was accepted; then top-ups follow `path`. A path that has ended by the splice
    /// point is refused with `PathEnded` and the old one kept. After the track ended:
    /// `NotTracking`.
    pub async fn replace_path(&self, path: Arc<dyn Path>) -> Result<(), TrackError> {
        let (reply, result) = oneshot::channel();
        self.messages
            .send(TrackerMessage::ReplacePath(path, reply))
            .await
            .map_err(|_| TrackError::NotTracking)?;
        // A dropped reply means the track ended before seeing the splice.
        result.await.unwrap_or(Err(TrackError::NotTracking))
    }

    /// Stops topping up, then aborts the trajectory (`TrajectoryAbort`), and waits for the
    /// task to end the track as `Stopped`, or as the end the session already showed (the
    /// telescope leaving Trajectory, the link closing). A track that has already ended
    /// keeps its end, but the abort is still sent: the telescope may still be running
    /// buffered points (after `Failed`, say), and outside Trajectory the abort only
    /// clears the buffer. Nothing is sent once the link is closed: the telescope runs
    /// out its buffer, and this returns `Ok`. Nor is anything sent if another track has
    /// started on the session since this one ended.
    pub async fn stop(self) -> Result<(), TrackError> {
        let (reply, result) = oneshot::channel();
        if self
            .messages
            .send(TrackerMessage::Stop(reply))
            .await
            .is_ok()
        {
            // A dropped reply means the track ended on its own before seeing the stop.
            if let Ok(result) = result.await {
                return result;
            }
        }
        // The track has ended. No session means no link, so nothing to send.
        let Some(session) = self.session.upgrade() else {
            return Ok(());
        };
        // Held while aborting, so no new track starts under the abort; taken means a
        // new track runs, and its trajectory is not this one's to abort.
        let Ok(_claim) = TrackingClaim::new(&session) else {
            return Ok(());
        };
        task::stop_abort(&session).await
    }
}

/// Trajectory ids, fresh for every tracker in this process.
static NEXT_TRAJECTORY_ID: AtomicU32 = AtomicU32::new(1);

/// Holds the session's tracking flag; dropping it clears the flag.
pub(crate) struct TrackingClaim {
    flag: Arc<AtomicBool>,
}

impl TrackingClaim {
    fn new(session: &Session) -> Result<Self, TrackError> {
        let flag = session.tracking().clone();
        if flag.swap(true, Ordering::AcqRel) {
            return Err(TrackError::AlreadyTracking);
        }
        Ok(TrackingClaim { flag })
    }
}

impl Drop for TrackingClaim {
    fn drop(&mut self) {
        self.flag.store(false, Ordering::Release);
    }
}

impl Session {
    /// Starts following `path`: clears the telescope's trajectory buffer, uploads the
    /// first `config.lead` of points, starts the trajectory, and leaves a task topping up
    /// the buffer. Returns once the start was accepted; errors up to then are returned
    /// here and leave no task behind.
    ///
    /// The task holds a clone of the session, so the session stays open while the track
    /// runs, even with every other handle dropped: to disconnect, `close()` the session
    /// (the track then ends as `LinkClosed`). An infinite path tracked with every handle
    /// dropped keeps the link and the motion going until the track ends on its own (the telescope
    /// leaving Trajectory, the link failing) or the process exits.
    ///
    /// If uploading the first points or starting fails, a `TrajectoryAbort` is sent (best
    /// effort) so no accepted points stay buffered. Cancelling this future after the
    /// clear-first abort may leave points buffered on the telescope, or a started
    /// trajectory that nothing tops up; the next `track` clears the buffer first.
    ///
    /// A link drop before the start is acknowledged, the clearing abort included, waits
    /// for the redial and redoes the whole start from the clear. If the telescope
    /// rebooted meanwhile, this returns `TelescopeRebooted` and starts nothing on it.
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

        let id = NEXT_TRAJECTORY_ID.fetch_add(1, Ordering::Relaxed);
        let mut run = Run::new(self.clone(), path, config, id, claim);
        // Clears first: stale points, from anyone, must never run with this trajectory.
        if let Err(error) = run.start_through_drops().await {
            run.abort_failed_start().await;
            return Err(error);
        }
        let status = run.subscribe();
        let (messages, receiver) = mpsc::channel(4);
        tokio::spawn(run.run(receiver));
        Ok(Tracker {
            messages,
            status,
            session: self.downgrade(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::path::{AxisTarget, Point, Sweep};
    use super::plan::{MAX_BATCH_POINTS, TrackerConfig};
    use super::*;
    use crate::session::LinkState;
    use crate::test_support::{Fake, connected, send_telemetry, wait_state};
    use starfinder_proto::{RejectReason, Telemetry, TrajectoryAbort, TrajectoryAppend, request};
    use std::sync::atomic::Ordering;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, SystemTime};
    use tokio::time::{Instant, timeout};

    /// A command the fake received, with the stamp of the fake's last reply before it.
    #[derive(Clone, Debug)]
    struct Received {
        command: request::Command,
        clock_us: u64,
        /// Another request had already arrived when this one was read.
        overlapped: bool,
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
                let mut byte = [0];
                let overlapped = timeout(Duration::from_millis(1), fake.stream.peek(&mut byte))
                    .await
                    .is_ok_and(|read| read.is_ok_and(|n| n > 0));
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
                    overlapped,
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

    fn overlapped(log: &Log) -> bool {
        log.lock().unwrap().iter().any(|r| r.overlapped)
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
        let sent = commands(&log);
        assert!(!sent.iter().any(is_start));
        // Batches accepted before the rejection are aborted.
        assert!(is_abort(sent.last().unwrap()), "{sent:?}");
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
        let log = serve_with(fake, |append| {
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
        // The trajectory is aborted after the rejection, before the end is published.
        let sent = commands(&log);
        let rejected = sent
            .iter()
            .rposition(|c| matches!(c, request::Command::TrajectoryAppend(_)))
            .unwrap();
        assert!(sent[rejected..].iter().any(is_abort), "{sent:?}");
    }

    /// Sends telemetry in `mode` and waits until the session holds it.
    async fn telemetry_in(session: &Session, mode: Mode, telescope_time_us: u64) {
        send_telemetry(
            session,
            Telemetry {
                telescope_time_us,
                mode: mode as i32,
                ..Default::default()
            },
        )
        .await;
        wait_state(session, Duration::from_secs(1), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.telescope_time_us == telescope_time_us)
        })
        .await;
    }

    /// The telescope clock now, by the session's time sync estimate.
    fn telemetry_time(session: &Session) -> u64 {
        let estimate = session.state().borrow().time_sync.unwrap();
        estimate.to_telescope_us(SystemTime::now())
    }

    /// Ends `tracker` by telemetry: Trajectory, then Hold.
    async fn end_by_hold(session: &Session, tracker: &Tracker) -> TrackEnd {
        let t = telemetry_time(session);
        telemetry_in(session, Mode::Trajectory, t).await;
        telemetry_in(session, Mode::Hold, t + 100_000).await;
        timeout(Duration::from_secs(2), tracker.finished())
            .await
            .expect("the track did not end")
    }

    fn reversed_sweep() -> Arc<dyn Path> {
        Arc::new(Sweep {
            start_utc: SystemTime::now(),
            start: AxisTarget {
                az_deg: 0.0,
                el_deg: 45.0,
            },
            az_rate_dps: -2.0,
            el_rate_dps: 0.0,
            end: None,
        })
    }

    fn times(append: &TrajectoryAppend) -> Vec<u64> {
        append.points.iter().map(|p| p.t_us).collect()
    }

    #[tokio::test]
    async fn replace_path_splices_from_margin_on_the_grid() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let config = config();
        let tracker = session.track(sweep(), config.clone()).await.unwrap();
        let first = appends(&log);
        let origin = first[0].points[0].t_us;
        let previous_last = tracker.status().borrow().last_point_us.unwrap();
        let before = log.lock().unwrap().len();

        tracker.replace_path(reversed_sweep()).await.unwrap();

        let received = log.lock().unwrap().clone();
        let splice = received[before..]
            .iter()
            .find_map(|r| match &r.command {
                request::Command::TrajectoryAppend(append) => Some((append.clone(), r.clock_us)),
                _ => None,
            })
            .expect("no splice was sent");
        let (splice, clock_us) = splice;
        assert_eq!(splice.trajectory_id, first[0].trajectory_id);
        let t = times(&splice);
        assert!(t.windows(2).all(|w| w[0] < w[1]), "{t:?}");
        let step_us = config.step.as_micros() as u64;
        assert_eq!((t[0] - origin) % step_us, 0, "off the grid: {t:?}");
        assert!(t[0] >= clock_us + 200_000, "{} < {clock_us} + margin", t[0]);
        assert!(t[0] < previous_last, "not inside the buffered window");
        // The points follow the new path: azimuth falls.
        assert!(splice.points.windows(2).all(|w| w[1].az_deg < w[0].az_deg));
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    }

    #[tokio::test]
    async fn rapid_replace_paths_are_serialised() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let config = config();
        let tracker = session.track(sweep(), config.clone()).await.unwrap();
        let before = appends(&log).len();

        let results = tokio::join!(
            tracker.replace_path(reversed_sweep()),
            tracker.replace_path(sweep()),
            tracker.replace_path(reversed_sweep()),
            tracker.replace_path(sweep()),
            tracker.replace_path(reversed_sweep()),
        );
        for result in [results.0, results.1, results.2, results.3, results.4] {
            result.unwrap();
        }

        // Each splice is one upload of whole batches: a batch that starts inside the
        // buffer, then batches that each go on one step after the one before. No other
        // request runs between them.
        let step_us = config.step.as_micros() as u64;
        let batches = appends(&log);
        let mut splices = 0;
        for pair in batches[before - 1..].windows(2) {
            let (previous, next) = (times(&pair[0]), times(&pair[1]));
            assert!(next.windows(2).all(|w| w[0] < w[1]), "{next:?}");
            let previous_last = *previous.last().unwrap();
            if next[0] <= previous_last {
                splices += 1;
            } else {
                assert_eq!(next[0], previous_last + step_us, "a batch was cut in");
            }
        }
        assert_eq!(splices, 5);
        assert!(!overlapped(&log));
    }

    #[tokio::test]
    async fn telescope_leaving_trajectory_ends_the_track() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        // Top up on nearly every tick, so a missed end would show as appends.
        let config = TrackerConfig {
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(950),
            ..config()
        };
        let tracker = session.track(sweep(), config).await.unwrap();
        let end = end_by_hold(&session, &tracker).await;
        assert_eq!(end, TrackEnd::TelescopeEnded { mode: Mode::Hold });
        assert!(!session.tracking().load(Ordering::Acquire));

        let sent = log.lock().unwrap().len();
        tokio::time::sleep(Duration::from_millis(300)).await;
        let after = commands(&log);
        assert!(
            !after[sent..]
                .iter()
                .any(|c| is_start(c) || matches!(c, request::Command::TrajectoryAppend(_))),
            "{after:?}"
        );
    }

    #[tokio::test]
    async fn non_trajectory_mode_inside_the_grace_is_ignored() {
        let (session, fake) = connected().await;
        let _log = serve(fake, 0);
        let tracker = session.track(sweep(), config()).await.unwrap();
        tokio::time::sleep(Duration::from_millis(100)).await;
        let t = telemetry_time(&session);
        telemetry_in(&session, Mode::Hold, t).await;
        telemetry_in(&session, Mode::Trajectory, t + 100_000).await;
        // Well past the grace, with Trajectory the latest telemetry.
        tokio::time::sleep(Duration::from_millis(600)).await;
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    }

    #[tokio::test]
    async fn telemetry_from_before_the_start_is_ignored() {
        let (session, fake) = connected().await;
        let _log = serve(fake, 0);
        telemetry_in(&session, Mode::Hold, telemetry_time(&session)).await;
        let tracker = session.track(sweep(), config()).await.unwrap();
        // Past the grace, with no telemetry since the start.
        tokio::time::sleep(Duration::from_millis(700)).await;
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
    }

    #[tokio::test]
    async fn link_close_ends_the_track() {
        let (session, mut fake) = connected().await;
        // Accepts everything up to the start, then drops the connection.
        tokio::spawn(async move {
            loop {
                let command = fake.next_command().await;
                fake.accept().await;
                if is_start(&command) {
                    break;
                }
            }
        });
        let tracker = session.track(sweep(), config()).await.unwrap();
        let status = tracker.status();
        // A dropped link is redialled, not closed: close it for good.
        let mut state = session.state();
        state
            .wait_for(|s| matches!(s.link, LinkState::Reconnecting { .. }))
            .await
            .unwrap();
        session.clone().close().await;
        let end = timeout(Duration::from_secs(2), tracker.finished())
            .await
            .expect("the track did not end");
        assert!(matches!(end, TrackEnd::LinkClosed { .. }), "{end:?}");
        assert!(!session.tracking().load(Ordering::Acquire));
        // With the link gone there is nothing to abort: the stop is a no-op.
        tracker.stop().await.unwrap();
        assert_eq!(status.borrow().phase, TrackPhase::Ended(end));
    }

    #[tokio::test]
    async fn finite_path_completes_on_hold_after_its_end() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let end = SystemTime::now() + Duration::from_secs(1);
        let path = Arc::new(Sweep {
            start_utc: SystemTime::now(),
            start: AxisTarget {
                az_deg: 0.0,
                el_deg: 45.0,
            },
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            end: Some(end),
        });
        let tracker = session.track(path, config()).await.unwrap();
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Finishing);
        let estimate = session.state().borrow().time_sync.unwrap();
        let end_us = estimate.to_telescope_us(end);
        let last = appends(&log).last().unwrap().points.last().unwrap().t_us;
        assert_eq!(last, end_us);

        let t = telemetry_time(&session);
        telemetry_in(&session, Mode::Trajectory, t).await;
        telemetry_in(&session, Mode::Hold, end_us.max(t) + 1_000).await;
        let ended = timeout(Duration::from_secs(2), tracker.finished())
            .await
            .expect("the track did not end");
        assert_eq!(ended, TrackEnd::Completed);
    }

    #[tokio::test]
    async fn stop_after_the_track_ended_is_ok() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let tracker = session.track(sweep(), config()).await.unwrap();
        let status = tracker.status();
        let end = end_by_hold(&session, &tracker).await;
        assert_eq!(end, TrackEnd::TelescopeEnded { mode: Mode::Hold });
        let sent = log.lock().unwrap().len();

        tracker.stop().await.unwrap();

        // The end stays as it was, and the buffer is still cleared.
        assert_eq!(
            status.borrow().phase,
            TrackPhase::Ended(TrackEnd::TelescopeEnded { mode: Mode::Hold })
        );
        tokio::time::sleep(Duration::from_millis(100)).await;
        let after = commands(&log);
        assert_eq!(after.len(), sent + 1, "{after:?}");
        assert!(is_abort(&after[sent]), "{after:?}");
    }

    #[tokio::test]
    async fn stop_with_a_telescope_end_reports_that_end() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let tracker = session.track(sweep(), config()).await.unwrap();
        let status = tracker.status();
        // Past the start grace, so Hold ends the track wherever it is looked at.
        tokio::time::sleep(Duration::from_millis(600)).await;
        let t = telemetry_time(&session);
        telemetry_in(&session, Mode::Trajectory, t).await;
        let start = commands(&log).iter().position(is_start).unwrap();

        // Hold arrives with the stop: the task may see either first.
        send_telemetry(
            &session,
            Telemetry {
                telescope_time_us: t + 100_000,
                mode: Mode::Hold as i32,
                ..Default::default()
            },
        )
        .await;
        wait_state(&session, Duration::from_secs(1), |s| {
            s.telemetry
                .as_ref()
                .is_some_and(|t| t.message.mode() == Mode::Hold)
        })
        .await;
        tracker.stop().await.unwrap();

        assert_eq!(
            status.borrow().phase,
            TrackPhase::Ended(TrackEnd::TelescopeEnded { mode: Mode::Hold })
        );
        tokio::time::sleep(Duration::from_millis(100)).await;
        let sent = commands(&log);
        let aborts = sent[start..].iter().filter(|c| is_abort(c)).count();
        assert_eq!(aborts, 1, "{sent:?}");
    }

    #[tokio::test]
    async fn stop_after_the_end_leaves_a_newer_track_alone() {
        let (session, fake) = connected().await;
        let log = serve(fake, 0);
        let old = session.track(sweep(), config()).await.unwrap();
        end_by_hold(&session, &old).await;
        let new = session.track(sweep(), config()).await.unwrap();
        let sent = log.lock().unwrap().len();

        old.stop().await.unwrap();

        tokio::time::sleep(Duration::from_millis(100)).await;
        let after = commands(&log);
        assert!(!after[sent..].iter().any(is_abort), "{after:?}");
        assert_eq!(new.status().borrow().phase, TrackPhase::Tracking);
    }

    #[tokio::test]
    async fn replace_path_after_end_is_not_tracking() {
        let (session, fake) = connected().await;
        let _log = serve(fake, 0);
        let tracker = session.track(sweep(), config()).await.unwrap();
        end_by_hold(&session, &tracker).await;
        let result = tracker.replace_path(reversed_sweep()).await;
        assert!(matches!(result, Err(TrackError::NotTracking)), "{result:?}");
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

    /// A session with a listener for its redials.
    async fn connected_with_listener() -> (Session, Fake, tokio::net::TcpListener) {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let config = crate::test_support::test_config(listener.local_addr().unwrap());
        let (session, (fake, _)) = tokio::join!(
            Session::connect(config),
            crate::test_support::accept_fake(&listener, 1)
        );
        (session.unwrap(), fake, listener)
    }

    /// Accepts commands up to and including the start, then drops the connection and
    /// gives the fake's clock.
    fn serve_until_start(mut fake: Fake) -> tokio::task::JoinHandle<u64> {
        tokio::spawn(async move {
            loop {
                let command = fake.next_command().await;
                fake.accept().await;
                if is_start(&command) {
                    return fake.clock_us;
                }
            }
        })
    }

    /// Accepts the redial that the session keeps: dials left in the backlog while nobody
    /// accepted were given up by the session, and are skipped.
    async fn accept_live(listener: &tokio::net::TcpListener, clock_us: u64) -> Fake {
        loop {
            let (mut fake, _) = crate::test_support::accept_fake_at(listener, 1, clock_us).await;
            let given_up = timeout(Duration::from_millis(250), fake.try_next_command())
                .await
                .is_ok();
            if !given_up {
                return fake;
            }
        }
    }

    /// Answers commands on `fake` for `within`; gives them.
    async fn commands_within(fake: &mut Fake, within: Duration) -> Vec<request::Command> {
        let deadline = Instant::now() + within;
        let mut seen = Vec::new();
        while let Ok(Some(command)) =
            tokio::time::timeout_at(deadline, fake.try_next_command()).await
        {
            fake.accept().await;
            seen.push(command);
        }
        seen
    }

    #[tokio::test]
    async fn stop_while_the_link_is_dying_is_sent_first_after_the_redial() {
        let (session, fake, listener) = connected_with_listener().await;
        let clock = serve_until_start(fake);
        let tracker = session.track(sweep(), config()).await.unwrap();
        let clock_us = clock.await.unwrap() + 100_000;
        // The fake's stream is dropped; ask for the stop at once, whether or not the
        // session has noticed yet.
        let status = tracker.status();
        timeout(Duration::from_secs(3), tracker.stop())
            .await
            .expect("stop did not return")
            .unwrap();
        assert_eq!(status.borrow().phase, TrackPhase::Ended(TrackEnd::Stopped));
        assert!(!session.tracking().load(Ordering::Acquire));

        let (mut fake, _) = timeout(
            Duration::from_secs(2),
            crate::test_support::accept_fake_at(&listener, 1, clock_us),
        )
        .await
        .expect("no redial");
        let seen = commands_within(&mut fake, Duration::from_millis(700)).await;
        assert_eq!(
            seen,
            vec![
                request::Command::TrajectoryAbort(TrajectoryAbort {}),
                request::Command::ManualMove(starfinder_proto::ManualMove {
                    r#move: Some(starfinder_proto::manual_move::Move::Stop(
                        starfinder_proto::manual_move::Stop {}
                    ))
                }),
            ]
        );
    }

    #[tokio::test]
    async fn finite_path_finished_during_drop_completes() {
        let (session, fake, listener) = connected_with_listener().await;
        let clock = serve_until_start(fake);
        let end = SystemTime::now() + Duration::from_millis(1200);
        let path = Arc::new(Sweep {
            start_utc: SystemTime::now(),
            start: AxisTarget {
                az_deg: 0.0,
                el_deg: 45.0,
            },
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            end: Some(end),
        });
        let tracker = session.track(path, config()).await.unwrap();
        let dropped = Instant::now();
        let clock_us = clock.await.unwrap();
        let mut status = tracker.status();
        status
            .wait_for(|s| s.phase == TrackPhase::Waiting)
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(1500)).await;
        let clock_us = clock_us + dropped.elapsed().as_micros() as u64;
        let _fake = accept_live(&listener, clock_us).await;
        let end = timeout(Duration::from_secs(3), tracker.finished())
            .await
            .expect("the track did not end");
        assert_eq!(end, TrackEnd::Completed);
    }

    #[tokio::test]
    async fn drop_during_start_redoes_start() {
        let (session, mut fake, listener) = connected_with_listener().await;
        // Reads the start, then drops the connection without answering it.
        let first = tokio::spawn(async move {
            loop {
                let command = fake.next_command().await;
                if is_start(&command) {
                    return fake.clock_us;
                }
                fake.accept().await;
            }
        });
        let tracking = {
            let session = session.clone();
            tokio::spawn(async move { session.track(sweep(), config()).await })
        };
        let clock_us = first.await.unwrap() + 100_000;
        let (fake, _) = crate::test_support::accept_fake_at(&listener, 1, clock_us).await;
        let log = serve(fake, 0);
        let tracker = timeout(Duration::from_secs(3), tracking)
            .await
            .expect("track did not return")
            .unwrap()
            .expect("the start was not redone");
        let sent = commands(&log);
        assert!(is_abort(&sent[0]), "{sent:?}");
        assert!(
            sent.iter()
                .any(|c| matches!(c, request::Command::TrajectoryAppend(_)))
        );
        assert_eq!(sent.iter().filter(|c| is_start(c)).count(), 1, "{sent:?}");
        assert!(is_start(sent.last().unwrap()), "{sent:?}");
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
        tracker.stop().await.unwrap();
    }

    fn is_upload_or_start(command: &request::Command) -> bool {
        matches!(
            command,
            request::Command::TrajectoryAppend(_) | request::Command::TrajectoryStart(_)
        )
    }

    #[tokio::test]
    async fn reboot_during_a_drop_in_the_start_ends_it_rebooted() {
        let (session, mut fake, listener) = connected_with_listener().await;
        // Runs the clock well ahead, reads the start, then drops the connection without
        // answering it.
        let first = tokio::spawn(async move {
            fake.clock_us = 50_000_000;
            loop {
                let command = fake.next_command().await;
                if is_start(&command) {
                    return;
                }
                fake.accept().await;
            }
        });
        let tracking = {
            let session = session.clone();
            tokio::spawn(async move { session.track(sweep(), config()).await })
        };
        first.await.unwrap();
        // The telescope comes back with its clock from boot: behind the one before.
        let (fake, _) = crate::test_support::accept_fake(&listener, 1).await;
        let log = serve(fake, 0);
        let result = timeout(Duration::from_secs(3), tracking)
            .await
            .expect("track did not return")
            .unwrap();
        assert!(
            matches!(result, Err(TrackError::TelescopeRebooted)),
            "{:?}",
            result.err()
        );
        assert!(!session.tracking().load(Ordering::Acquire));
        tokio::time::sleep(Duration::from_millis(300)).await;
        let sent = commands(&log);
        assert!(!sent.iter().any(is_upload_or_start), "{sent:?}");
    }

    #[tokio::test]
    async fn drop_during_the_clearing_abort_redoes_start() {
        let (session, mut fake, listener) = connected_with_listener().await;
        // Reads the clearing abort, then drops the connection without answering it.
        let first = tokio::spawn(async move {
            let command = fake.next_command().await;
            assert!(is_abort(&command), "{command:?}");
            fake.clock_us
        });
        let tracking = {
            let session = session.clone();
            tokio::spawn(async move { session.track(sweep(), config()).await })
        };
        let clock_us = first.await.unwrap() + 100_000;
        let (fake, _) = crate::test_support::accept_fake_at(&listener, 1, clock_us).await;
        let log = serve(fake, 0);
        let tracker = timeout(Duration::from_secs(3), tracking)
            .await
            .expect("track did not return")
            .unwrap()
            .expect("the start was not redone");
        let sent = commands(&log);
        assert!(is_abort(&sent[0]), "{sent:?}");
        assert_eq!(sent.iter().filter(|c| is_start(c)).count(), 1, "{sent:?}");
        assert!(is_start(sent.last().unwrap()), "{sent:?}");
        assert_eq!(tracker.status().borrow().phase, TrackPhase::Tracking);
        tracker.stop().await.unwrap();
    }

    #[tokio::test]
    async fn stop_wins_over_a_start_waiting_through_a_drop() {
        let (session, mut fake, listener) = connected_with_listener().await;
        let first = tokio::spawn(async move {
            loop {
                let command = fake.next_command().await;
                if is_start(&command) {
                    return fake.clock_us;
                }
                fake.accept().await;
            }
        });
        let tracking = {
            let session = session.clone();
            tokio::spawn(async move { session.track(sweep(), config()).await })
        };
        let clock_us = first.await.unwrap() + 100_000;
        wait_state(&session, Duration::from_secs(2), |s| {
            matches!(s.link, LinkState::Reconnecting { .. })
        })
        .await;
        // The caller cancels the start and stops through the session, as the controller
        // does.
        tracking.abort();
        let _ = tracking.await;
        timeout(Duration::from_secs(2), async {
            while !session.stop_when_reconnected() {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        })
        .await
        .expect("the stop was not queued");
        let (mut fake, _) = timeout(
            Duration::from_secs(2),
            crate::test_support::accept_fake_at(&listener, 1, clock_us),
        )
        .await
        .expect("no redial");
        let seen = commands_within(&mut fake, Duration::from_millis(700)).await;
        assert_eq!(
            seen,
            vec![
                request::Command::TrajectoryAbort(TrajectoryAbort {}),
                request::Command::ManualMove(starfinder_proto::ManualMove {
                    r#move: Some(starfinder_proto::manual_move::Move::Stop(
                        starfinder_proto::manual_move::Stop {}
                    ))
                }),
            ]
        );
    }
}
