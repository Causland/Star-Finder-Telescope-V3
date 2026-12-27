//! Pointing: Orient, the target table, going to a target and following it, and the sync
//! offset.
//!
//! Orient runs as a motion task, so Stop cancels it like any move (the procedure stops the
//! mount when dropped, and the Stop sends its own stop). It does not hold the session's
//! tracking flag: the interlock is here. Orient is refused while a track runs, and every
//! move (jog, step, go-to, sweep, go to a target) while Orient runs.
//!
//! The orientation is only good for the axis angles it was measured with: a new session, a
//! telescope reboot (not a reconnect) or a turn count lost on either axis (`epoch`) discards it and the sync,
//! and stops a track that follows a target.

use super::track::{Followed, LandingRequest, Replaced, rejected, replace_followed};
use super::{CentreView, Controller, FinishGuard, LogKind, Motion, MotionEvent, Refusal};
use ephemeris::{Body, Ephemeris, Meeus, Observer, Target};
use ground_core::pointing::{
    AxisOffset, ELEVATION_MARGIN_DEG, FIRMWARE_DEFAULT_LIMITS, Landing, MAX_ELEVATION_DEG,
    MAX_GEAR_PLAY_DEG, OrientPhase, Oriented, PLAN_WINDOW, PointingError, PointingLimits, Sides,
    SkyPath, check_plan, fetch_limits, orient, plan_end, settled_axes, sync_offset,
};
use ground_core::session::SessionError;
use ground_core::time_sync::TimeSyncEstimate;
use ground_core::tracker::path::{AxisTarget, Path};
use starfinder_proto::{Config, Mode, Telemetry};
use std::ops::RangeInclusive;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// The pointing state, as published.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PointingView {
    pub orientation: OrientationView,
    /// Every body, as seen from the GPS fix now; empty without a fix.
    pub targets: Vec<TargetRow>,
    /// The named stars in the telescope's reach now, by name; empty without a fix.
    pub stars: Vec<TargetRow>,
    /// The target this app's track follows.
    pub tracking: Option<Target>,
    /// The sync offset added to every go-to-target path.
    pub sync: Option<AxisOffset>,
    /// The axes have not come to rest on the path since the last go-to or nudge: no sync yet.
    pub landing: bool,
    /// The total play of the az and el gears, as the user entered it.
    pub gear_play: AxisOffset,
    /// GPS UTC and this computer's UTC differ by more than `UTC_WARNING_S`.
    pub utc_warning: Option<String>,
    /// The limits plans keep to: read at Orient, refreshed after an accepted config change.
    pub limits: Option<PointingLimits>,
    pub centre: CentreView,
}

#[derive(Clone, Debug, PartialEq)]
pub enum OrientationView {
    /// `reason` says why the last orientation was discarded.
    NotOriented {
        reason: Option<String>,
    },
    Orienting(OrientPhase),
    Oriented {
        heading_deg: f64,
        pitch_deg: f64,
        roll_deg: f64,
        /// RMS residual of the hard-iron fit.
        bias_residual_ut: f64,
        at: SystemTime,
    },
}

impl Default for OrientationView {
    fn default() -> Self {
        OrientationView::NotOriented { reason: None }
    }
}

/// A target's apparent place now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetRow {
    pub target: Target,
    pub az_deg: f64,
    pub el_deg: f64,
    /// Between the horizon limit plus its margin and the mount's highest elevation.
    pub reachable: bool,
    /// Visual magnitude; `None` for bodies.
    pub magnitude: Option<f64>,
}

/// GPS and laptop UTC may differ by this much before the header warns.
pub const UTC_WARNING_S: f64 = 2.0;

/// The window of telemetry Sync averages.
pub const SYNC_WINDOW: Duration = Duration::from_secs(1);

/// A go to a target is refused when the target leaves the reachable elevation sooner than this.
pub const MIN_TIME_UP: Duration = Duration::from_secs(5 * 60);

/// What `axis turn count lost` and the other discards say, and log.
const EPOCH_LOST: &str = "axis turn count lost — orient again";
const REBOOTED: &str = "telescope rebooted — orient again";
const NEW_SESSION: &str = "new session — orient again";

/// The controller's pointing state.
pub(super) struct Pointing {
    eph: Arc<dyn Ephemeris>,
    oriented: Option<Oriented>,
    /// Read with ConfigGet at the start of the last Orient; refreshed after an accepted
    /// Apply or Reset.
    limits: Option<PointingLimits>,
    /// Why the last orientation was discarded; cleared by the next.
    discarded: Option<String>,
    orienting: Option<Orienting>,
    orient_ids: u64,
    sync: Option<AxisOffset>,
    /// The sides the gears were on at the sync.
    sync_sides: Option<Sides>,
    gear_play: AxisOffset,
    /// Counts every Sync, Clear sync and change of orientation. A path replaced under an
    /// older count does not set the sync: a later Clear sync, Sync or Orient wins.
    sync_seq: u64,
    /// The count of the Sync whose path is being replaced, if any.
    sync_in_flight: Option<u64>,
    targets: Vec<TargetRow>,
    stars: Vec<TargetRow>,
    utc_warning: Option<String>,
    /// The session's count of telescope reboots seen so far.
    clock_resets: u32,
}

struct Orienting {
    id: u64,
    phase: OrientPhase,
}

impl Default for Pointing {
    fn default() -> Self {
        Pointing {
            eph: Arc::new(Meeus),
            oriented: None,
            limits: None,
            discarded: None,
            orienting: None,
            orient_ids: 0,
            sync: None,
            sync_sides: None,
            gear_play: AxisOffset::default(),
            sync_seq: 0,
            sync_in_flight: None,
            targets: Vec::new(),
            stars: Vec::new(),
            utc_warning: None,
            clock_resets: 0,
        }
    }
}

impl Pointing {
    pub fn view(&self, tracking: Option<Target>, landing: bool) -> PointingView {
        let orientation = match (&self.orienting, &self.oriented) {
            (Some(orienting), _) => OrientationView::Orienting(orienting.phase.clone()),
            (None, Some(oriented)) => OrientationView::Oriented {
                heading_deg: oriented.orientation.base_heading_deg,
                pitch_deg: oriented.orientation.base_pitch_deg,
                roll_deg: oriented.orientation.base_roll_deg,
                bias_residual_ut: oriented.fit.residual_ut,
                at: oriented.at,
            },
            (None, None) => OrientationView::NotOriented {
                reason: self.discarded.clone(),
            },
        };
        PointingView {
            orientation,
            targets: self.targets.clone(),
            stars: self.stars.clone(),
            tracking,
            sync: self.sync,
            landing,
            gear_play: self.gear_play,
            utc_warning: self.utc_warning.clone(),
            limits: self.limits,
            centre: CentreView::default(),
        }
    }

    /// The elevations the telescope can follow a target at, in degrees.
    fn reach_deg(&self) -> RangeInclusive<f64> {
        let limits = self.limits.unwrap_or(FIRMWARE_DEFAULT_LIMITS);
        limits.horizon_limit_deg + ELEVATION_MARGIN_DEG..=MAX_ELEVATION_DEG
    }
}

/// Logged when Orient is given up because the link dropped.
pub(super) const ORIENT_LINK_LOST: &str = "orient: aborted — link lost";

/// Progress of Orient, and of a sync or a cleared sync replacing a running path.
#[derive(Debug)]
pub(super) enum PointingEvent {
    OrientPhase {
        id: u64,
        phase: OrientPhase,
    },
    Oriented {
        id: u64,
        result: Result<(Box<Oriented>, PointingLimits), PointingError>,
    },
    /// Orient was cancelled (by a stop, or the session closing) before it finished.
    OrientCancelled {
        id: u64,
    },
    /// Orient did not start: the focus stop before it failed, for `reason`.
    OrientRefused {
        id: u64,
        reason: String,
    },
    /// Track `id` follows its target with `sync`, and the nudges as before or reset. `seq` is
    /// the pointing's `sync_seq` when the replacement was asked for.
    Rebased {
        id: u64,
        seq: u64,
        sync: Option<AxisOffset>,
        sides: Option<Sides>,
        replaced: Replaced,
    },
    RebaseFailed {
        seq: u64,
        what: &'static str,
        error: String,
        rejected: bool,
    },
}

impl From<PointingEvent> for MotionEvent {
    fn from(event: PointingEvent) -> Self {
        MotionEvent::Pointing(event)
    }
}

/// The azimuth and elevation axis epochs of `telemetry`.
fn epochs(telemetry: &Telemetry) -> (u32, u32) {
    (
        telemetry.az.map_or(0, |a| a.epoch),
        telemetry.el.map_or(0, |a| a.epoch),
    )
}

/// The warning when the GPS fix's UTC and this computer's differ by more than
/// `UTC_WARNING_S`. The fix's UTC is advanced by its age; this computer's UTC at the sample
/// is the time sync's mapping of the sample's telescope time, else now.
pub(super) fn utc_warning(
    telemetry: &Telemetry,
    estimate: Option<&TimeSyncEstimate>,
) -> Option<String> {
    let gps = telemetry.gps.as_ref()?;
    let gps_s = gps.utc_unix_ms as f64 / 1e3 + gps.age_us as f64 / 1e6;
    let laptop = match estimate {
        Some(estimate) => estimate.to_utc(telemetry.telescope_time_us),
        None => SystemTime::now(),
    };
    let laptop_s = laptop.duration_since(UNIX_EPOCH).ok()?.as_secs_f64();
    let ahead_s = gps_s - laptop_s;
    if ahead_s.abs() <= UTC_WARNING_S {
        return None;
    }
    let side = if ahead_s > 0.0 { "ahead of" } else { "behind" };
    Some(format!(
        "GPS time is {:.1} s {side} this computer's clock",
        ahead_s.abs()
    ))
}

/// Minutes, rounded up.
fn minutes(duration: Duration) -> u64 {
    duration.as_secs().div_ceil(60)
}

impl Controller {
    /// The target this app's track follows.
    pub(super) fn tracking_target(&self) -> Option<Target> {
        self.track.as_ref().and_then(|track| track.target)
    }

    /// The limits plans keep to, once read.
    pub(super) fn pointing_limits(&self) -> Option<PointingLimits> {
        self.pointing.limits
    }

    /// Whether Orient runs.
    pub(super) fn pointing_orienting(&self) -> bool {
        self.pointing.orienting.is_some()
    }

    /// Gives up a running Orient; true if there was one. Its task is not cancelled here: the
    /// stop that follows does.
    pub(super) fn abort_orient(&mut self) -> bool {
        self.pointing.orienting.take().is_some()
    }

    /// A new session: nothing measured before applies.
    pub(super) fn pointing_new_session(&mut self) {
        let had = self.pointing.oriented.is_some() || self.pointing.sync.is_some();
        let eph = self.pointing.eph.clone();
        let gear_play = self.pointing.gear_play;
        // Counting on, so that nothing asked for in the session before sets the sync.
        let sync_seq = self.pointing.sync_seq + 1;
        self.pointing = super::Pointing {
            eph,
            gear_play,
            sync_seq,
            discarded: had.then(|| NEW_SESSION.to_string()),
            ..super::Pointing::default()
        };
    }

    /// The config changed on the telescope: plans from now on keep to its limits. Without an
    /// Orient in this session there are none to refresh.
    pub(super) fn pointing_refresh_limits(&mut self, config: &Config) {
        if self.pointing.limits.is_some() {
            self.pointing.limits = Some(PointingLimits::from_config(config));
        }
    }

    /// Takes in the telescope reboots the session counts: each drops the orientation and
    /// the sync. A reconnect without a reboot keeps them.
    pub(super) fn pointing_clock_resets(&mut self, clock_resets: u32) {
        let rebooted = clock_resets > self.pointing.clock_resets;
        self.pointing.clock_resets = clock_resets;
        if rebooted {
            self.discard_orientation(REBOOTED);
        }
    }

    /// Takes in a new telemetry sample (already the controller's latest): the UTC check
    /// and the epochs.
    pub(super) fn pointing_telemetry(&mut self) {
        let Some(telemetry) = self.telemetry.as_ref() else {
            return;
        };
        self.pointing.utc_warning = utc_warning(telemetry, self.time_sync.as_ref());
        let now = epochs(telemetry);
        if self
            .pointing
            .oriented
            .as_ref()
            .is_some_and(|oriented| oriented.epochs != now)
        {
            self.discard_orientation(EPOCH_LOST);
        }
    }

    /// Drops the orientation and the sync, saying why, and stops a track that follows a
    /// target.
    fn discard_orientation(&mut self, reason: &str) {
        self.pointing.sync_seq += 1;
        self.pointing.sync_in_flight = None;
        if self.pointing.oriented.is_none() && self.pointing.sync.is_none() {
            return;
        }
        self.pointing.oriented = None;
        self.pointing.sync = None;
        self.pointing.sync_sides = None;
        self.pointing.discarded = Some(reason.to_string());
        self.log(LogKind::Warning, reason);
        if self.tracking_target().is_some() {
            self.stop();
        }
    }

    /// The target table, from the latest telemetry's fix; empty without one or without a
    /// session.
    pub(super) fn refresh_targets(&mut self) {
        let live = self.link.session.is_some();
        let fix = live
            .then(|| self.telemetry.as_ref().and_then(|telemetry| telemetry.gps))
            .flatten();
        let Some(gps) = fix else {
            self.pointing.targets.clear();
            self.pointing.stars.clear();
            return;
        };
        let observer = Observer {
            lat_deg: gps.lat_deg,
            lon_deg: gps.lon_deg,
            alt_m: f64::from(gps.alt_m),
        };
        let now = SystemTime::now();
        let reach_deg = self.pointing.reach_deg();
        let eph = &self.pointing.eph;
        let row = |target: Target| {
            let place = eph.apparent(target, now, &observer);
            TargetRow {
                target,
                az_deg: place.az_deg,
                el_deg: place.el_deg,
                reachable: reach_deg.contains(&place.el_deg),
                magnitude: target.magnitude(),
            }
        };
        let targets = Body::ALL.map(Target::Body).map(row).to_vec();
        let mut stars: Vec<TargetRow> = Target::stars().map(row).filter(|r| r.reachable).collect();
        stars.sort_by_cached_key(|r| r.target.name().to_lowercase());
        self.pointing.targets = targets;
        self.pointing.stars = stars;
    }

    /// Starts Orient: focus stopped when a focus move may be active (the quiet reading needs
    /// its servo unpowered), limits by ConfigGet, then the procedure. Refused without a fix,
    /// while a jog is held, a stop is unconfirmed, a track runs, or Orient already runs, and
    /// when the focus stop fails.
    pub(super) fn orient(&mut self) {
        let what = "orient";
        if !self.allowed(Motion::Start, what) {
            return;
        }
        if self.telemetry.as_ref().and_then(|t| t.gps).is_none() {
            self.log(LogKind::Warning, "orient: no GPS fix");
            return;
        }
        let Some(session) = self.link.session.clone() else {
            return;
        };
        self.pointing.orient_ids += 1;
        let id = self.pointing.orient_ids;
        self.pointing.orienting = Some(Orienting {
            id,
            phase: OrientPhase::Spinning { turned_deg: 0.0 },
        });
        // The spin is a manual move: a stop meanwhile is a manual stop.
        self.manual_moved = true;
        self.log(
            LogKind::Command,
            "orient: a full turn in azimuth, then a quiet reading",
        );
        let config = self.config.orient.clone();
        let events = self.events.clone();
        let focus_stop = self.focus_stop_wanted(false);
        self.spawn_motion(false, move |generation| {
            let guard = FinishGuard::new(
                generation,
                events.clone(),
                PointingEvent::OrientCancelled { id },
            );
            async move {
                let progress = move |phase| {
                    let event = PointingEvent::OrientPhase { id, phase };
                    let _ = events.send((generation, event.into()));
                };
                if let Some(focus_stop) = focus_stop
                    && let Err(reason) = focus_stop.once().await
                {
                    guard.finish(PointingEvent::OrientRefused { id, reason });
                    return;
                }
                let result = async {
                    let limits = fetch_limits(&session).await?;
                    let oriented = orient(&session, config, progress).await?;
                    Ok::<_, PointingError>((Box::new(oriented), limits))
                }
                .await;
                guard.finish(PointingEvent::Oriented { id, result });
            }
        });
    }

    /// Goes to `target` and follows it: refused without an orientation or a current GPS fix,
    /// while a jog is held, a stop is unconfirmed, Orient or a track runs, or when the plan
    /// is refused (the refusal's text as is) or the target leaves the reachable elevation
    /// within `MIN_TIME_UP`. The path ends when it does.
    pub(super) fn go_to_target(&mut self, target: Target) {
        let what = format!("go to {}", target.name());
        if !self.allowed(Motion::Start, &what) {
            return;
        }
        let Some(oriented) = self.pointing.oriented.as_ref() else {
            let text = match &self.pointing.discarded {
                Some(reason) => format!("{what}: not oriented ({reason})"),
                None => format!("{what}: not oriented — orient first"),
            };
            self.log(LogKind::Warning, text);
            return;
        };
        let (observer, orientation) = (oriented.observer, oriented.orientation);
        if self.telemetry.as_ref().and_then(|t| t.gps).is_none() {
            self.log(LogKind::Warning, format!("{what}: no GPS fix"));
            return;
        }
        let axes = self.telemetry.as_ref().and_then(|t| t.az.zip(t.el));
        let Some((az, el)) = axes else {
            self.log(
                LogKind::Warning,
                format!("{what}: no telemetry to start from"),
            );
            return;
        };
        if self.time_sync.is_none() {
            self.log(
                LogKind::Warning,
                format!("{what}: no time sync with the telescope"),
            );
            return;
        }
        let limits = self.pointing.limits.unwrap_or(FIRMWARE_DEFAULT_LIMITS);
        let eph = self.pointing.eph.clone();
        let now = SystemTime::now();
        let end = plan_end(eph.as_ref(), target, &observer, now, &limits);
        let sync = self.pointing.sync.unwrap_or_default();
        let current_az = f64::from(az.angle_deg);
        let play = self.pointing.gear_play;
        let mut path = SkyPath::new(
            eph,
            target,
            observer,
            orientation,
            sync,
            now,
            current_az,
            end,
        );
        let sides = path.sides(now);
        let synced = self.pointing.sync_sides;
        if let Some(synced) = synced {
            path = path.with_gear_play(play, synced);
        }
        if let Err(refusal) = check_plan(&path, now, PLAN_WINDOW, &limits) {
            self.log(LogKind::Warning, format!("{what} refused: {refusal}"));
            return;
        }
        if let Some(end) = end
            && end < now + MIN_TIME_UP
        {
            let left = end.duration_since(now).unwrap_or_default();
            self.log(
                LogKind::Warning,
                format!(
                    "{what} refused: {} leaves the telescope's reach in {} min",
                    target.name(),
                    minutes(left)
                ),
            );
            return;
        }
        let sky = path.sky(now);
        let lasting = match end {
            Some(end) => format!(
                "until it leaves the telescope's reach in {} min",
                minutes(end.duration_since(now).unwrap_or_default())
            ),
            None => "without end".into(),
        };
        self.log(
            LogKind::Command,
            format!(
                "{what}: az {:.2} el {:.2} °, sync az {:+.3} el {:+.3} °, {lasting}",
                sky.az_deg, sky.el_deg, sync.az_deg, sync.el_deg
            ),
        );
        let mut unknown = Vec::new();
        if synced.is_some_and(|s| s.az != sides.az) && play.az_deg == 0.0 {
            unknown.push("azimuth");
        }
        if synced.is_some_and(|s| s.el != sides.el) && play.el_deg == 0.0 {
            unknown.push("elevation");
        }
        if !unknown.is_empty() {
            self.log(
                LogKind::Warning,
                format!(
                    "{} turns the other way than the sync target in {}: enter the gear play or \
                     sync again",
                    target.name(),
                    unknown.join(" and ")
                ),
            );
        }
        let measured = AxisTarget {
            az_deg: current_az,
            el_deg: el.angle_deg.into(),
        };
        let base = Arc::new(path.clone());
        let landing = Landing::plan(base, &path, [true, true], now, measured, play, &limits);
        self.start_track(now, Arc::new(path.clone()), Some((target, path, landing)));
    }

    /// Sets the gear play used from the next go-to or sync: from 0 to `MAX_GEAR_PLAY_DEG`, and 0
    /// for what is not a number.
    pub(super) fn set_gear_play(&mut self, play: AxisOffset) {
        let usable = |deg: f64| {
            if deg.is_finite() {
                deg.clamp(0.0, MAX_GEAR_PLAY_DEG)
            } else {
                0.0
            }
        };
        self.pointing.gear_play = AxisOffset {
            az_deg: usable(play.az_deg),
            el_deg: usable(play.el_deg),
        };
    }

    /// Whether the axes have yet to rest on the target's path for a whole `SYNC_WINDOW`: on the
    /// overshoot of a landing they look settled, but off the target.
    pub(super) fn landing(&self) -> bool {
        self.track.as_ref().is_some_and(|track| {
            track.target.is_some()
                && track.followed.lock().unwrap().landed + SYNC_WINDOW > SystemTime::now()
        })
    }

    /// Syncs on the target followed: the sync offset that makes its path go through the axis
    /// angles measured over the last `SYNC_WINDOW`, once settled within the hold band plus
    /// `sync_overshoot_deg` of their setpoints. The running path is replaced with the synced
    /// one; the nudges are in the measured angles, so they start again from zero. Refused
    /// when not connected, while a jog is held or a stop is unconfirmed.
    pub(super) fn sync(&mut self) {
        if !self.allowed(Motion::Move, "sync") {
            return;
        }
        let Some((id, followed, target)) = self.running_sky_track("sync") else {
            return;
        };
        let what = format!("sync on {}", target.name());
        if self.landing() {
            self.log(
                LogKind::Warning,
                format!("{what} refused: still settling on the target"),
            );
            return;
        }
        let Some(sky) = followed.lock().unwrap().sky.clone() else {
            return;
        };
        let (Some(estimate), Some(latest)) = (self.time_sync, self.store.latest()) else {
            self.log(LogKind::Warning, format!("{what}: no telemetry"));
            return;
        };
        let from_us = latest
            .telescope_time_us
            .saturating_sub(SYNC_WINDOW.as_micros() as u64);
        let window: Vec<(u64, AxisTarget, AxisTarget)> = self
            .store
            .samples()
            .filter(|t| t.telescope_time_us >= from_us && t.mode() == Mode::Trajectory)
            .filter_map(|t| {
                let (az, el) = (t.az?, t.el?);
                let measured = AxisTarget {
                    az_deg: az.angle_deg.into(),
                    el_deg: el.angle_deg.into(),
                };
                let setpoint = AxisTarget {
                    az_deg: az.setpoint_deg?.into(),
                    el_deg: el.setpoint_deg?.into(),
                };
                Some((t.telescope_time_us, measured, setpoint))
            })
            .collect();
        let pairs: Vec<_> = window.iter().map(|&(_, m, s)| (m, s)).collect();
        let limits = self.pointing.limits.unwrap_or(FIRMWARE_DEFAULT_LIMITS);
        let band =
            limits.az.hold_band_deg.max(limits.el.hold_band_deg) + self.config.sync_overshoot_deg;
        let Some(measured) = settled_axes(&pairs, band) else {
            self.log(
                LogKind::Warning,
                format!(
                    "{what} refused: the axes have not settled within {band:.1}° of the path \
                     ({} samples in the last {} s)",
                    pairs.len(),
                    SYNC_WINDOW.as_secs_f64()
                ),
            );
            return;
        };
        let mid_us = (window[0].0 + window[window.len() - 1].0) / 2;
        self.sync_at(
            id,
            followed,
            target,
            &sky,
            estimate.to_utc(mid_us),
            measured,
        );
    }

    /// Syncs track `id`, which follows `target` along `sky`: at `mid` the target was where the
    /// telescope points with its axes at `measured`. False without an orientation.
    pub(super) fn sync_at(
        &mut self,
        id: u64,
        followed: Arc<std::sync::Mutex<Followed>>,
        target: Target,
        sky: &SkyPath,
        mid: SystemTime,
        measured: AxisTarget,
    ) -> bool {
        let Some(oriented) = self.pointing.oriented.as_ref() else {
            return false;
        };
        let offset = sync_offset(sky, mid, measured);
        let now = SystemTime::now();
        // On the turn of the path it replaces.
        let current_az = sky.model_axes(now).az_deg + offset.az_deg;
        let synced = SkyPath::new(
            self.pointing.eph.clone(),
            target,
            oriented.observer,
            oriented.orientation,
            offset,
            now,
            current_az,
            sky.end(),
        )
        .with_gear_play(self.pointing.gear_play, sky.sides(mid));
        self.log(
            LogKind::Command,
            format!(
                "sync on {}: offsets az {:+.3} el {:+.3} °",
                target.name(),
                offset.az_deg,
                offset.el_deg
            ),
        );
        self.pointing.sync_seq += 1;
        self.pointing.sync_in_flight = Some(self.pointing.sync_seq);
        self.rebase(id, followed, synced, true, None, "sync");
        true
    }

    /// Clears the sync, also one whose path is still being replaced; a track that follows a
    /// target goes on without it (and with its nudges).
    pub(super) fn clear_sync(&mut self) {
        if self.centring() {
            self.log(
                LogKind::Warning,
                format!("clear sync: {}", Refusal::Centring.text()),
            );
            return;
        }
        let in_flight = self.pointing.sync_in_flight.take().is_some();
        self.pointing.sync_seq += 1;
        self.pointing.sync_sides = None;
        if self.pointing.sync.take().is_none() && !in_flight {
            return;
        }
        self.log(LogKind::Info, "sync cleared");
        let running = self
            .track
            .as_ref()
            .filter(|t| t.started() && !t.stopping && t.target.is_some());
        let Some(track) = running else {
            return;
        };
        let (id, followed, target) = (track.id, track.followed.clone(), track.target.unwrap());
        let Some(sky) = followed.lock().unwrap().sky.clone() else {
            return;
        };
        let Some(oriented) = self.pointing.oriented.as_ref() else {
            return;
        };
        let now = SystemTime::now();
        let current_az = sky.model_axes(now).az_deg;
        let unsynced = SkyPath::new(
            self.pointing.eph.clone(),
            target,
            oriented.observer,
            oriented.orientation,
            AxisOffset::default(),
            now,
            current_az,
            sky.end(),
        );
        let landing = Some(self.landing_request([true, true]));
        self.rebase(id, followed, unsynced, false, landing, "clearing the sync");
    }

    /// The running track that follows a target: its id, what it follows and the target.
    #[allow(clippy::type_complexity)]
    pub(super) fn running_sky_track(
        &mut self,
        what: &str,
    ) -> Option<(u64, Arc<std::sync::Mutex<Followed>>, Target)> {
        let running = self
            .track
            .as_ref()
            .filter(|t| t.started() && !t.stopping)
            .and_then(|t| Some((t.id, t.followed.clone(), t.target?)));
        if running.is_none() {
            self.log(LogKind::Warning, format!("{what}: not following a target"));
        }
        running
    }

    /// How a change of the running path lands, with the gear play and limits of now.
    pub(super) fn landing_request(&self, axes: [bool; 2]) -> LandingRequest {
        LandingRequest {
            axes,
            play: self.pointing.gear_play,
            limits: self.pointing.limits.unwrap_or(FIRMWARE_DEFAULT_LIMITS),
        }
    }

    /// Replaces the running path's base with `sky`, the nudges reset to zero if
    /// `reset_nudges`, else kept; the axes land on it as `landing` says.
    fn rebase(
        &mut self,
        id: u64,
        followed: Arc<std::sync::Mutex<Followed>>,
        sky: SkyPath,
        reset_nudges: bool,
        landing: Option<LandingRequest>,
        what: &'static str,
    ) {
        let Some(session) = self.link.session.clone() else {
            return;
        };
        let slot = self.tracker.clone();
        let events = self.events.clone();
        let seq = self.pointing.sync_seq;
        self.spawn_motion(false, move |generation| async move {
            let sync = sky.sync();
            let sides = sky.synced_sides();
            let result =
                replace_followed(&session, slot, &followed, landing, |followed| Followed {
                    base: Arc::new(sky.clone()),
                    sky: Some(sky),
                    offset: if reset_nudges {
                        AxisTarget {
                            az_deg: 0.0,
                            el_deg: 0.0,
                        }
                    } else {
                        followed.offset
                    },
                    landed: followed.landed,
                })
                .await;
            let event = match result {
                None => return,
                Some(Ok(replaced)) => PointingEvent::Rebased {
                    id,
                    seq,
                    sync: (sync != AxisOffset::default()).then_some(sync),
                    sides,
                    replaced,
                },
                Some(Err(error)) => PointingEvent::RebaseFailed {
                    seq,
                    what,
                    rejected: rejected(&error),
                    error: error.to_string(),
                },
            };
            let _ = events.send((generation, event.into()));
        });
    }

    pub(super) fn pointing_event(&mut self, event: PointingEvent) {
        let current = |pointing: &super::Pointing, id: u64| {
            pointing
                .orienting
                .as_ref()
                .is_some_and(|orienting| orienting.id == id)
        };
        match event {
            PointingEvent::OrientPhase { id, phase } => {
                if let Some(orienting) = self.pointing.orienting.as_mut().filter(|o| o.id == id) {
                    orienting.phase = phase;
                }
            }
            PointingEvent::OrientCancelled { id } => {
                if current(&self.pointing, id) {
                    self.pointing.orienting = None;
                    self.log(LogKind::Info, "orient cancelled");
                }
            }
            PointingEvent::OrientRefused { id, reason } => {
                if current(&self.pointing, id) {
                    self.pointing.orienting = None;
                    self.log(LogKind::Warning, format!("orient refused: {reason}"));
                }
            }
            PointingEvent::Oriented { id, result } => {
                if !current(&self.pointing, id) {
                    return;
                }
                self.pointing.orienting = None;
                match result {
                    Ok((oriented, limits)) => self.oriented(*oriented, limits),
                    // The link dropped under a request, and the controller may not have seen
                    // the drop yet: aborted as the drop aborts it, stop included, as the
                    // spin may have the mount turning. Orient is over, so the drop, when it
                    // is seen, neither logs nor stops for it again.
                    Err(PointingError::Session(SessionError::Reconnecting)) => {
                        self.log(LogKind::Warning, ORIENT_LINK_LOST);
                        self.stop();
                    }
                    Err(error) => {
                        let kept = if self.pointing.oriented.is_some() {
                            " (the orientation before is kept)"
                        } else {
                            ""
                        };
                        self.log(LogKind::Warning, format!("orient failed: {error}{kept}"));
                    }
                }
            }
            PointingEvent::Rebased {
                id,
                seq,
                sync,
                sides,
                replaced,
            } => {
                if self.pointing.sync_in_flight == Some(seq) {
                    self.pointing.sync_in_flight = None;
                }
                let text = match sync {
                    Some(sync) => format!(
                        "sync offsets az {:+.3} el {:+.3} °",
                        sync.az_deg, sync.el_deg
                    ),
                    None => "no sync".into(),
                };
                match &replaced.uncertain {
                    None => self.log(LogKind::Info, format!("following with {text}")),
                    Some(error) => self.log(
                        LogKind::Warning,
                        format!("the path may have been replaced ({error}): taken as {text}"),
                    ),
                }
                // Not after a Clear sync, another Sync or a change of orientation meanwhile.
                if seq == self.pointing.sync_seq && self.pointing.oriented.is_some() {
                    self.pointing.sync = sync;
                    self.pointing.sync_sides = sync.and(sides);
                }
                self.path_replaced(id, replaced);
            }
            PointingEvent::RebaseFailed {
                seq,
                what,
                error,
                rejected,
            } => {
                if self.pointing.sync_in_flight == Some(seq) {
                    self.pointing.sync_in_flight = None;
                }
                self.log(
                    LogKind::failure(rejected),
                    format!("{what} not accepted: {error}"),
                );
            }
        }
    }

    /// Orient succeeded: its orientation replaces any before, and the sync is cleared.
    fn oriented(&mut self, oriented: Oriented, limits: PointingLimits) {
        // The procedure has stopped the mount.
        self.manual_moved = false;
        let lost = self
            .telemetry
            .as_ref()
            .is_some_and(|t| epochs(t) != oriented.epochs);
        if lost {
            self.log(
                LogKind::Warning,
                format!("orient: {EPOCH_LOST} (an axis lost its turn count meanwhile)"),
            );
            return;
        }
        let o = oriented.orientation;
        self.log(
            LogKind::Info,
            format!(
                "oriented: heading {:.2}° pitch {:+.2}° roll {:+.2}°, bias fit ±{:.2} µT, \
                 declination {:+.2}°",
                o.base_heading_deg,
                o.base_pitch_deg,
                o.base_roll_deg,
                oriented.fit.residual_ut,
                oriented.declination_deg
            ),
        );
        self.pointing.sync_seq += 1;
        self.pointing.sync_in_flight = None;
        self.pointing.sync_sides = None;
        if self.pointing.sync.take().is_some() {
            self.log(LogKind::Info, "sync cleared by Orient");
        }
        self.pointing.oriented = Some(oriented);
        self.pointing.limits = Some(limits);
        self.pointing.discarded = None;
        self.refresh_targets();
    }

    /// For tests: an orientation without the procedure.
    #[cfg(test)]
    pub(super) fn test_pointing(
        &mut self,
        oriented: Oriented,
        limits: PointingLimits,
        sync: Option<AxisOffset>,
        sync_sides: Option<Sides>,
    ) {
        self.pointing.oriented = Some(oriented);
        self.pointing.limits = Some(limits);
        self.pointing.sync = sync;
        self.pointing.sync_sides = sync_sides;
        self.pointing.discarded = None;
    }
}
