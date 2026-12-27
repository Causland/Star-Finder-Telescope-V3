//! This app's track: starting one (a test sweep, or a target from `pointing`), nudging it,
//! following the tracker's status and recording how the track ended.
//!
//! The `Tracker` itself lives in a `TrackerSlot` that the motion tasks take it from when
//! they run, not when they are queued: a stop or a move queued behind a track start that
//! has not finished yet still finds the tracker that start leaves there.

use super::jog::Prelude;
use super::{Controller, FinishGuard, LogKind, Motion, Refusal};
use ephemeris::Target;
use ground_core::pointing::{AxisOffset, Landing, PointingLimits, SkyPath};
use ground_core::session::{Session, SessionError};
use ground_core::tracker::path::{AxisTarget, Path, Sweep};
use ground_core::tracker::plan::TrackerConfig;
use ground_core::tracker::{TrackEnd, TrackError, TrackPhase, Tracker, TrackerStatus};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};
use tokio::sync::watch;

/// Where the running track's `Tracker` is kept; empty while a motion task has it.
pub(super) type TrackerSlot = Arc<Mutex<Option<Tracker>>>;

/// Takes the tracker out of `slot`, if there is one.
pub(super) fn take(slot: &TrackerSlot) -> Option<Tracker> {
    slot.lock().unwrap().take()
}

/// What the log says when a track ends: a track that follows a target completes only where its
/// path ends, when the target leaves the telescope's reach.
pub(super) fn track_end_text(end: &TrackEnd, target: Option<Target>) -> String {
    match (end, target) {
        (TrackEnd::Completed, Some(target)) => {
            format!("{} left the telescope's reach — track ended", target.name())
        }
        (TrackEnd::TelescopeRebooted, _) => "track ended: telescope rebooted".into(),
        _ => format!("track ended: {end:?}"),
    }
}

/// A path shifted by a constant offset; ends with it.
pub(crate) struct Offset(pub Arc<dyn Path>, pub AxisTarget);

impl Path for Offset {
    fn at(&self, utc: SystemTime) -> AxisTarget {
        let base = self.0.at(utc);
        AxisTarget {
            az_deg: base.az_deg + self.1.az_deg,
            el_deg: base.el_deg + self.1.el_deg,
        }
    }

    fn end(&self) -> Option<SystemTime> {
        self.0.end()
    }
}

/// What the tracker follows: `base` plus `offset`. Changed only by the motion tasks once
/// the tracker accepted the change; they run one after another, so each starts from what
/// the ones before it left.
#[derive(Clone)]
pub(super) struct Followed {
    /// The path asked for, or the synced path that replaced it.
    pub base: Arc<dyn Path>,
    /// `base` as a sky path, for a track that follows a target.
    pub sky: Option<SkyPath>,
    /// The nudges the tracker accepted, added up.
    pub offset: AxisTarget,
    /// When the axes should rest on the path after the last go-to or nudge.
    pub landed: SystemTime,
}

/// How the axes land on a changed path of a track that follows a target.
pub(super) struct LandingRequest {
    /// Whether azimuth and elevation land; both do while an earlier landing goes on.
    pub axes: [bool; 2],
    pub play: AxisOffset,
    pub limits: PointingLimits,
}

/// A path in an event; shown without its contents.
#[derive(Clone)]
struct EventPath(Arc<dyn Path>);

impl std::fmt::Debug for EventPath {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("EventPath")
    }
}

/// This app's track, from the request to start it until it ended.
pub(super) struct Track {
    /// Tells this track's start events from an earlier one's.
    pub id: u64,
    /// `None` while the track is starting.
    status: Option<watch::Receiver<TrackerStatus>>,
    pub followed: Arc<Mutex<Followed>>,
    /// The path the track started on: with the landing, for a go-to-target track.
    first: Arc<dyn Path>,
    /// The target followed, for a go-to-target track.
    pub target: Option<Target>,
    /// Telescope time the path starts being plotted at.
    since_us: u64,
    /// A stop or a move is ending the track: no more nudges.
    pub stopping: bool,
    /// A manual move of this app may have been in effect when the start was asked for: a
    /// start that fails (or is cancelled other than by a stop) stops the mount.
    was_moving: bool,
    /// The track went through `Waiting` and has not been running since.
    waited: bool,
    /// ... and was started afresh meanwhile (`Starting` after `Waiting`).
    restarted: bool,
}

impl Track {
    /// The tracker has started; its status is followed.
    pub fn started(&self) -> bool {
        self.status.is_some()
    }

    /// The status to publish; while starting, one made up to say so.
    pub fn status(&self) -> TrackerStatus {
        match &self.status {
            Some(status) => status.borrow().clone(),
            None => TrackerStatus {
                phase: TrackPhase::Starting,
                trajectory_id: 0,
                uploads: 0,
                points_uploaded: 0,
                last_point_us: None,
                buffered_horizon: None,
                retries: 0,
                last_error: None,
            },
        }
    }
}

/// Progress of a track start or a nudge.
#[derive(Debug)]
pub(super) enum TrackEvent {
    Started {
        id: u64,
        status: watch::Receiver<TrackerStatus>,
    },
    Failed {
        id: u64,
        error: String,
        rejected: bool,
    },
    /// The start was cancelled (by a stop, or the session closing) before it finished.
    Cancelled { id: u64 },
    /// The tracker follows the path with the nudges added up to `offset`.
    NudgeAccepted {
        id: u64,
        offset: AxisTarget,
        replaced: Replaced,
    },
    /// The nudge by (`daz_deg`, `del_deg`) was not taken: the offset stays as it was.
    NudgeFailed {
        daz_deg: f64,
        del_deg: f64,
        error: String,
        rejected: bool,
    },
}

/// The telescope refused the request.
pub(super) fn rejected(error: &TrackError) -> bool {
    matches!(error, TrackError::Session(SessionError::Rejected { .. }))
}

/// The request may have reached the telescope and been carried out: a session error that
/// is not an explicit rejection (a timeout, a garbled answer, the link closing).
fn maybe_applied(error: &TrackError) -> bool {
    matches!(error, TrackError::Session(error) if !matches!(error, SessionError::Rejected { .. }))
}

/// The tracker taken out of its slot for a while; put back when dropped, also when the
/// task is cancelled, unless its track has ended or the slot has been filled meanwhile.
struct Loan {
    slot: TrackerSlot,
    tracker: Option<Tracker>,
}

impl Drop for Loan {
    fn drop(&mut self) {
        if let Some(tracker) = self.tracker.take() {
            let ended = matches!(tracker.status().borrow().phase, TrackPhase::Ended(_));
            let mut slot = self.slot.lock().unwrap();
            if !ended && slot.is_none() {
                *slot = Some(tracker);
            }
        }
    }
}

/// A change of the running path that the tracker took.
#[derive(Debug)]
pub(super) struct Replaced {
    path: EventPath,
    /// About when it took effect, in telescope time (when the splice was accepted); `None`
    /// without time sync.
    at_us: Option<u64>,
    /// The error of a splice that got no clear answer (a timeout, say): it may have been
    /// applied, so it is taken as applied rather than silently undone.
    pub uncertain: Option<String>,
}

/// The axis angles in the session's newest telemetry.
fn measured(session: &Session) -> Option<AxisTarget> {
    let state = session.state();
    let state = state.borrow();
    let telemetry = &state.telemetry.as_ref()?.message;
    Some(AxisTarget {
        az_deg: telemetry.az.as_ref()?.angle_deg.into(),
        el_deg: telemetry.el.as_ref()?.angle_deg.into(),
    })
}

/// Has the running track follow what `change` makes of what it follows now; `followed` changes
/// only if the tracker takes it. A path that follows a target is entered through a landing if
/// `landing` is set. `None` without a tracker: the track is ending, and its end shows in its
/// status.
pub(super) async fn replace_followed(
    session: &Session,
    slot: TrackerSlot,
    followed: &Mutex<Followed>,
    landing: Option<LandingRequest>,
    change: impl FnOnce(&Followed) -> Followed,
) -> Option<Result<Replaced, TrackError>> {
    let loan = Loan {
        tracker: take(&slot),
        slot,
    };
    let tracker = loan.tracker.as_ref()?;
    let mut next = change(&followed.lock().unwrap());
    let mut path: Arc<dyn Path> = Arc::new(Offset(next.base.clone(), next.offset));
    if let (Some(landing), Some(sky), Some(measured)) = (landing, &next.sky, measured(session)) {
        let now = SystemTime::now();
        let axes = landing.axes.map(|lands| lands || next.landed > now);
        let landing = Landing::plan(
            path,
            sky,
            axes,
            now,
            measured,
            landing.play,
            &landing.limits,
        );
        next.landed = landing.landed();
        path = Arc::new(landing);
    }
    let uncertain = match tracker.replace_path(path.clone()).await {
        Ok(()) => None,
        Err(error) if maybe_applied(&error) => Some(error.to_string()),
        Err(error) => return Some(Err(error)),
    };
    *followed.lock().unwrap() = next;
    let estimate = session.state().borrow().time_sync;
    Some(Ok(Replaced {
        path: EventPath(path),
        at_us: estimate.map(|e| e.to_telescope_us(SystemTime::now())),
        uncertain,
    }))
}

/// Starts the tracker on `path` and leaves it in `slot`.
async fn start(session: &Session, path: Arc<dyn Path>, slot: &TrackerSlot, id: u64) -> TrackEvent {
    match session.track(path, TrackerConfig::default()).await {
        Ok(tracker) => {
            let status = tracker.status();
            *slot.lock().unwrap() = Some(tracker);
            TrackEvent::Started { id, status }
        }
        Err(error) => TrackEvent::Failed {
            id,
            rejected: rejected(&error),
            error: error.to_string(),
        },
    }
}

/// Waits for the track's status to change; `false` once the tracker task is gone. Only
/// polled while there is a started track.
pub(super) async fn status_changed(track: &mut Option<Track>) -> bool {
    match track.as_mut().and_then(|track| track.status.as_mut()) {
        Some(status) => status.changed().await.is_ok(),
        None => std::future::pending().await,
    }
}

impl Controller {
    /// Starts tracking a sweep from the measured position, at constant rates, for
    /// `duration` or without end. Refused while a jog is held or a track runs.
    pub(super) fn track_sweep(
        &mut self,
        az_rate_dps: f64,
        el_rate_dps: f64,
        duration: Option<Duration>,
    ) {
        if !(az_rate_dps.is_finite() && el_rate_dps.is_finite()) {
            self.log(LogKind::Warning, "track: not a number");
            return;
        }
        if !self.allowed(Motion::Start, "track") {
            return;
        }
        let measured = self.telemetry.as_ref().and_then(|telemetry| {
            let az = telemetry.az.as_ref()?.angle_deg;
            let el = telemetry.el.as_ref()?.angle_deg;
            Some(AxisTarget {
                az_deg: az.into(),
                el_deg: el.into(),
            })
        });
        let Some(start) = measured else {
            self.log(LogKind::Warning, "track: no telemetry to start from");
            return;
        };
        if self.time_sync.is_none() {
            self.log(LogKind::Warning, "track: no time sync with the telescope");
            return;
        }
        let now = SystemTime::now();
        let path: Arc<dyn Path> = Arc::new(Sweep {
            start_utc: now,
            start,
            az_rate_dps,
            el_rate_dps,
            end: duration.map(|duration| now + duration),
        });
        let lasting = match duration {
            Some(duration) => format!("for {:.1} s", duration.as_secs_f64()),
            None => "without end".to_string(),
        };
        self.log(
            LogKind::Command,
            format!(
                "track sweep: az {az_rate_dps:+.3} el {el_rate_dps:+.3} °/s from az {:.3} \
                 el {:.3} °, {lasting}",
                start.az_deg, start.el_deg
            ),
        );
        self.start_track(now, path, None);
    }

    /// Starts tracking `path` from `now`, plotted from then; `sky` is the path as a sky
    /// path and the landing on it, for a go-to-target track. The caller has checked that no
    /// track runs, a session and time sync exist, and logged the command.
    pub(super) fn start_track(
        &mut self,
        now: SystemTime,
        path: Arc<dyn Path>,
        sky: Option<(Target, SkyPath, Landing)>,
    ) {
        let (Some(session), Some(estimate)) = (self.link.session.clone(), self.time_sync) else {
            return;
        };
        self.track_ids += 1;
        let id = self.track_ids;
        let (target, sky, landed, first) = match sky {
            Some((target, sky, landing)) => {
                let landed = landing.landed();
                let first: Arc<dyn Path> = Arc::new(landing);
                (Some(target), Some(sky), landed, first)
            }
            None => (None, None, now, path.clone()),
        };
        self.track = Some(Track {
            id,
            status: None,
            followed: Arc::new(Mutex::new(Followed {
                base: path,
                sky,
                offset: AxisTarget {
                    az_deg: 0.0,
                    el_deg: 0.0,
                },
                landed,
            })),
            first: first.clone(),
            target,
            since_us: estimate.to_telescope_us(now),
            stopping: false,
            was_moving: self.manual_moved,
            waited: false,
            restarted: false,
        });
        self.plots.changed();
        let slot = self.tracker.clone();
        let events = self.events.clone();
        self.spawn_motion(false, move |generation| {
            // Made before the task is polled, so a start cancelled before it ran is told.
            let guard = FinishGuard::new(generation, events, TrackEvent::Cancelled { id });
            async move {
                let event = start(&session, first, &slot, id).await;
                guard.finish(event);
            }
        });
    }

    /// Shifts the running track by (`daz_deg`, `del_deg`), adding up with earlier nudges.
    pub(super) fn nudge(&mut self, daz_deg: f64, del_deg: f64) {
        if !(daz_deg.is_finite() && del_deg.is_finite()) {
            self.log(LogKind::Warning, "nudge: not a number");
            return;
        }
        if self.centring() {
            self.log(
                LogKind::Warning,
                format!("nudge: {}", Refusal::Centring.text()),
            );
            return;
        }
        let running = self
            .track
            .as_mut()
            .filter(|track| track.status.is_some() && !track.stopping);
        let Some(track) = running else {
            self.log(LogKind::Warning, "nudge: no track running");
            return;
        };
        let (id, followed) = (track.id, track.followed.clone());
        let Some(session) = self.link.session.clone() else {
            return;
        };
        self.log(
            LogKind::Command,
            format!("nudge: az {daz_deg:+.3} el {del_deg:+.3} °"),
        );
        let landing = self.landing_request([daz_deg != 0.0, del_deg != 0.0]);
        let slot = self.tracker.clone();
        let events = self.events.clone();
        self.spawn_motion(false, move |generation| async move {
            // Added to the nudges accepted before this one runs, not when it was asked
            // for: one that failed meanwhile is not sent along. The base too is the one
            // when it runs: a sync before it may have replaced it.
            let mut offset = AxisTarget {
                az_deg: daz_deg,
                el_deg: del_deg,
            };
            let result = replace_followed(&session, slot, &followed, Some(landing), |followed| {
                offset.az_deg += followed.offset.az_deg;
                offset.el_deg += followed.offset.el_deg;
                Followed {
                    offset,
                    ..followed.clone()
                }
            })
            .await;
            let event = match result {
                None => return,
                Some(Ok(replaced)) => TrackEvent::NudgeAccepted {
                    id,
                    offset,
                    replaced,
                },
                Some(Err(error)) => TrackEvent::NudgeFailed {
                    daz_deg,
                    del_deg,
                    rejected: rejected(&error),
                    error: error.to_string(),
                },
            };
            let _ = events.send((generation, event.into()));
        });
    }

    /// `generation` is the motion task's that sent `event`.
    pub(super) fn track_event(&mut self, generation: u64, event: TrackEvent) {
        let current = |track: &Option<Track>, id: u64| {
            track
                .as_ref()
                .is_some_and(|track| track.id == id && track.status.is_none())
        };
        match event {
            TrackEvent::Started { id, status } => {
                if !current(&self.track, id) {
                    return;
                }
                // The start's abort ended any manual move of this app.
                self.manual_moved = false;
                let trajectory_id = status.borrow().trajectory_id;
                if let Some(track) = self.track.as_mut() {
                    track.status = Some(status);
                    let path = track.first.clone();
                    let since_us = track.since_us;
                    self.plots.open_segment(path, since_us);
                }
                self.log(
                    LogKind::Info,
                    format!("tracking, trajectory {trajectory_id}"),
                );
                // It may have ended already: no change would tell.
                self.track_status_changed(true);
            }
            TrackEvent::Failed {
                id,
                error,
                rejected,
            } => {
                if current(&self.track, id) {
                    self.log(
                        LogKind::failure(rejected),
                        format!("track not started: {error}"),
                    );
                    self.track_start_ended(generation);
                }
            }
            TrackEvent::Cancelled { id } => {
                if current(&self.track, id) {
                    self.log(LogKind::Info, "track start cancelled");
                    self.track_start_ended(generation);
                }
            }
            TrackEvent::NudgeAccepted {
                id,
                offset,
                replaced,
            } => {
                let (az, el) = (offset.az_deg, offset.el_deg);
                // Logged even if the track has ended meanwhile, as a failed splice ends it.
                match &replaced.uncertain {
                    None => self.log(
                        LogKind::Info,
                        format!("nudge accepted: offset az {az:+.3} el {el:+.3} °"),
                    ),
                    Some(error) => self.log(
                        LogKind::Warning,
                        format!(
                            "nudge may have been applied ({error}): taken as offset az \
                             {az:+.3} el {el:+.3} °"
                        ),
                    ),
                }
                self.path_replaced(id, replaced);
            }
            TrackEvent::NudgeFailed {
                daz_deg,
                del_deg,
                error,
                rejected,
            } => {
                self.log(
                    LogKind::failure(rejected),
                    format!("nudge az {daz_deg:+.3} el {del_deg:+.3} ° not accepted: {error}"),
                );
            }
        }
    }

    /// The track start failed or was cancelled: the track goes. If the start was the latest
    /// motion command (not cancelled by a stop or the session closing) and replaced a manual
    /// move of this app, that move may still drive the mount: stop it.
    fn track_start_ended(&mut self, generation: u64) {
        let was_moving = self.track.take().is_some_and(|track| track.was_moving);
        self.plots.changed();
        if was_moving && generation == self.motion_generation {
            self.stop();
        }
    }

    /// Takes in the track's latest status; `alive` is false once the tracker task is gone.
    pub(super) fn track_status_changed(&mut self, alive: bool) {
        let Some(track) = self.track.as_mut() else {
            return;
        };
        let Some(status) = track.status.as_mut() else {
            return;
        };
        let phase = status.borrow_and_update().phase.clone();
        let resumed = match &phase {
            TrackPhase::Waiting => {
                track.waited = true;
                track.restarted = false;
                None
            }
            TrackPhase::Starting if track.waited => {
                track.restarted = true;
                None
            }
            TrackPhase::Tracking | TrackPhase::Finishing if track.waited => {
                track.waited = false;
                Some(if track.restarted {
                    "track restarted from Hold"
                } else {
                    "track resumed"
                })
            }
            _ => None,
        };
        if let Some(text) = resumed {
            self.log(LogKind::Info, text);
        }
        match phase {
            TrackPhase::Ended(end) => self.end_track(end),
            _ if !alive => {
                self.end_track(TrackEnd::Failed("the tracker task stopped".into()));
            }
            _ => {}
        }
    }

    /// Records how the track ended and drops it, and its tracker. The next step starts
    /// from telemetry.
    fn end_track(&mut self, end: TrackEnd) {
        self.centre_track_ended();
        let kind = match end {
            TrackEnd::Completed | TrackEnd::Stopped => LogKind::Info,
            _ => LogKind::Warning,
        };
        let target = self.track.as_ref().and_then(|track| track.target);
        self.log(kind, track_end_text(&end, target));
        let now_us = self.telescope_now_us();
        self.plots.close_segment(now_us);
        self.last_track_end = Some(end);
        self.track = None;
        drop(take(&self.tracker));
        self.jog.forget_target();
        self.plots.changed();
    }

    /// Track `id`, if it is still the current one, follows another path: a new plot segment
    /// starts.
    pub(super) fn path_replaced(&mut self, id: u64, replaced: Replaced) {
        if !self.track.as_ref().is_some_and(|track| track.id == id) {
            return;
        }
        let at_us = replaced.at_us.unwrap_or_else(|| self.telescope_now_us());
        self.plots.close_segment(at_us);
        self.plots.open_segment(replaced.path.0, at_us);
    }

    /// The telescope clock now, by time sync, else the newest telemetry's time.
    fn telescope_now_us(&self) -> u64 {
        let now = self.time_sync.map(|e| e.to_telescope_us(SystemTime::now()));
        now.or_else(|| self.store.latest().map(|t| t.telescope_time_us))
            .unwrap_or(u64::MAX)
    }

    /// A stop or a move is about to take the tracker: no more nudges.
    pub(super) fn track_stopping(&mut self) {
        if let Some(track) = self.track.as_mut() {
            track.stopping = true;
        }
    }

    /// What a move needs before it, given this app's track.
    pub(super) fn own_track(&self) -> bool {
        self.track.is_some()
    }

    /// After the session closed (by this app): the track's end, as its status shows it,
    /// else the link closing. A track still starting just goes.
    pub(super) fn track_closed(&mut self) {
        let Some(track) = self.track.take() else {
            return;
        };
        self.plots.changed();
        let Some(status) = track.status else {
            return;
        };
        let end = match &status.borrow().phase {
            TrackPhase::Ended(end) => end.clone(),
            _ => TrackEnd::LinkClosed {
                reason: "disconnected".into(),
            },
        };
        self.end_track(end);
    }

    /// The link closed: the tracker goes (its task sees the link closed and ends the
    /// track, which the status shows); a track still starting just goes.
    pub(super) fn track_link_closed(&mut self) {
        drop(take(&self.tracker));
        if self.track.as_ref().is_some_and(|t| t.status.is_none()) {
            self.track = None;
            self.plots.changed();
        }
    }
}

/// A move's prelude takes the tracker only to stop this app's track.
pub(super) fn tracker_for(prelude: Prelude, slot: &TrackerSlot) -> Option<Tracker> {
    match prelude {
        Prelude::StopOwnTrack => take(slot),
        Prelude::Nothing | Prelude::AbortForeign => None,
    }
}
