//! Sky paths: a target's apparent place turned into mount axis angles over time, with the sync
//! offset and the user's nudge added, and the azimuth axis angle kept continuous.

use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};

use ephemeris::{Ephemeris, Horizontal, Observer, Target};

use super::model::{Orientation, sky_to_axis};
use crate::tracker::path::{AxisTarget, Path};

/// A correction added to the model's axis angles, in axis degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisOffset {
    pub az_deg: f64,
    pub el_deg: f64,
}

/// The way an axis turns, and so the side its gears are pressed to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    /// Toward lower angles.
    Down,
    /// Toward higher angles.
    Up,
}

impl Turn {
    /// −1 for down, +1 for up.
    pub fn sign(self) -> f64 {
        match self {
            Turn::Down => -1.0,
            Turn::Up => 1.0,
        }
    }

    /// The way from `before` to `after`; up if they are equal.
    fn between(before: f64, after: f64) -> Turn {
        if after < before { Turn::Down } else { Turn::Up }
    }
}

/// The side each axis's gears are pressed to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sides {
    pub az: Turn,
    pub el: Turn,
}

/// The way an axis turns is taken from its angles this long before and after.
const TURN_SPAN: Duration = Duration::from_secs(30);

/// The axis azimuth is followed along a grid of this step anchored at the path's start (the same
/// step as the event search's).
const UNWRAP_STEP: Duration = Duration::from_secs(600);

/// A step along which the axis azimuth turns more than this is halved, so each step's nearest
/// turn is unambiguous even where the azimuth swings fast (a pass near the base's pole).
const UNWRAP_MAX_TURN_DEG: f64 = 30.0;

/// Steps are not halved below this.
const UNWRAP_MIN_STEP: Duration = Duration::from_secs(1);

/// Follows a target across the sky in axis angles.
#[derive(Clone)]
pub struct SkyPath {
    eph: Arc<dyn Ephemeris>,
    target: Target,
    observer: Observer,
    orientation: Orientation,
    sync: AxisOffset,
    nudge: AxisOffset,
    /// The gear play, and the sides at the sync; `None` without a sync.
    gear_play: Option<(AxisOffset, Sides)>,
    start: SystemTime,
    /// The model's azimuth axis angle at `start`, on the turn chosen by `new`.
    az_ref_deg: f64,
    /// The model's azimuth axis angle at each grid point after `start`, as far as it was
    /// asked for: following it from `start` every time would cost more the longer a track
    /// runs. The angles do not depend on the nudge, so every clone shares them.
    grid_az_deg: Arc<Mutex<Vec<f64>>>,
    end: Option<SystemTime>,
}

impl SkyPath {
    /// A path for `target` from `start`. At `start` the azimuth axis angle (sync included) is on
    /// the turn nearest `current_az_axis_deg`, so the slew to it is at most half a turn.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        eph: Arc<dyn Ephemeris>,
        target: Target,
        observer: Observer,
        orientation: Orientation,
        sync: AxisOffset,
        start: SystemTime,
        current_az_axis_deg: f64,
        end: Option<SystemTime>,
    ) -> Self {
        let sky = eph.apparent(target, start, &observer);
        let az_ref_deg = sky_to_axis(&orientation, sky, current_az_axis_deg - sync.az_deg).az_deg;
        Self {
            eph,
            target,
            observer,
            orientation,
            sync,
            nudge: AxisOffset::default(),
            gear_play: None,
            start,
            az_ref_deg,
            grid_az_deg: Arc::default(),
            end,
        }
    }

    /// The same path with `nudge` in place of the current nudge.
    pub fn with_nudge(&self, nudge: AxisOffset) -> Self {
        Self {
            nudge,
            ..self.clone()
        }
    }

    /// The same path for gears with `play` (total, in axis degrees), whose sync offset was
    /// measured with the gears on the `synced` sides.
    ///
    /// Pushed up, an axis trails its gears by half the play; pushed down, it leads them by half.
    /// The sync offset holds the play of its own side, so an axis that turns the other way needs
    /// all of the play on top.
    pub fn with_gear_play(self, play: AxisOffset, synced: Sides) -> Self {
        Self {
            gear_play: Some((play, synced)),
            ..self
        }
    }

    /// The sides given to [`Self::with_gear_play`].
    pub fn synced_sides(&self) -> Option<Sides> {
        self.gear_play.map(|(_, synced)| synced)
    }

    /// The way each axis turns at `utc` to follow the target: tracking keeps the gears on that
    /// side.
    pub fn sides(&self, utc: SystemTime) -> Sides {
        let before = self.model_axes(utc - TURN_SPAN);
        let after = self.model_axes(utc + TURN_SPAN);
        Sides {
            az: Turn::between(before.az_deg, after.az_deg),
            el: Turn::between(before.el_deg, after.el_deg),
        }
    }

    /// What the gear play adds at `utc`; see [`Self::with_gear_play`].
    fn play_offset(&self, utc: SystemTime) -> AxisOffset {
        let Some((play, synced)) = self
            .gear_play
            .filter(|(play, _)| *play != AxisOffset::default())
        else {
            return AxisOffset::default();
        };
        let now = self.sides(utc);
        let extra = |now: Turn, synced: Turn, play_deg: f64| {
            if now == synced {
                0.0
            } else {
                now.sign() * play_deg
            }
        };
        AxisOffset {
            az_deg: extra(now.az, synced.az, play.az_deg),
            el_deg: extra(now.el, synced.el, play.el_deg),
        }
    }

    /// The target's apparent (refracted) place at `utc`.
    pub fn sky(&self, utc: SystemTime) -> Horizontal {
        self.eph.apparent(self.target, utc, &self.observer)
    }

    /// The model's axis angles at `utc`, without sync, nudge or gear play.
    ///
    /// The azimuth axis angle is followed from `az_ref_deg` at `start` along a grid of
    /// [`UNWRAP_STEP`] anchored at `start` (backward for instants before it), then from the last
    /// grid point to `utc`: each step takes the turn nearest the previous step's angle. The
    /// unwrapping is done on the axis angle itself, not the sky azimuth: on a tilted base the two
    /// swing opposite ways for a target passing between the zenith and the base's pole.
    /// Neighbouring instants share every step but the last, so the angle is continuous in `utc`,
    /// and it is a pure function of `utc`.
    pub fn model_axes(&self, utc: SystemTime) -> AxisTarget {
        let (ahead, offset) = match utc.duration_since(self.start) {
            Ok(d) => (true, d),
            Err(e) => (false, e.duration()),
        };
        let at = |d: Duration| {
            if ahead {
                self.start + d
            } else {
                self.start - d
            }
        };
        let mut done = Duration::ZERO;
        let mut az = self.az_ref_deg;
        let mut grid = ahead.then(|| self.grid_az_deg.lock().unwrap());
        let mut steps = 0;
        while offset - done > UNWRAP_STEP {
            let next = done + UNWRAP_STEP;
            az = match grid.as_ref().and_then(|grid| grid.get(steps)) {
                Some(&known) => known,
                None => {
                    let az = self.follow(at(done), at(next), az).az_deg;
                    if let Some(grid) = &mut grid {
                        grid.push(az);
                    }
                    az
                }
            };
            done = next;
            steps += 1;
        }
        drop(grid);
        self.follow_to(at(done), at(done + UNWRAP_STEP), az, utc)
    }

    pub fn sync(&self) -> AxisOffset {
        self.sync
    }

    pub fn nudge(&self) -> AxisOffset {
        self.nudge
    }

    /// Whether the step from `a` (azimuth axis angle `az_a`) to `b` is halved, and the axis
    /// angles at `b` taken on the turn nearest `az_a`.
    fn step(&self, a: SystemTime, b: SystemTime, az_a: f64) -> (bool, AxisTarget) {
        let direct = sky_to_axis(&self.orientation, self.sky(b), az_a);
        let halve =
            (direct.az_deg - az_a).abs() > UNWRAP_MAX_TURN_DEG && span(a, b) > UNWRAP_MIN_STEP;
        (halve, direct)
    }

    /// The model's axis angles at `b`, with the azimuth followed from `az_a` at `a`: the turn
    /// nearest it, halving the step while it turns more than [`UNWRAP_MAX_TURN_DEG`].
    fn follow(&self, a: SystemTime, b: SystemTime, az_a: f64) -> AxisTarget {
        let (halve, direct) = self.step(a, b, az_a);
        if !halve {
            return direct;
        }
        let mid = midpoint(a, b);
        let az_mid = self.follow(a, mid, az_a).az_deg;
        self.follow(mid, b, az_mid)
    }

    /// The model's axis angles at `utc`, which lies between `a` and `b`, followed from `az_a` at
    /// `a` through the same halvings of `a`..`b` as [`Self::follow`]: every instant in `a`..`b`
    /// shares its halving points and their angles, so the result is continuous in `utc`.
    fn follow_to(&self, a: SystemTime, b: SystemTime, az_a: f64, utc: SystemTime) -> AxisTarget {
        let (halve, _) = self.step(a, b, az_a);
        if !halve {
            return sky_to_axis(&self.orientation, self.sky(utc), az_a);
        }
        let mid = midpoint(a, b);
        if span(a, utc) <= span(a, mid) {
            self.follow_to(a, mid, az_a, utc)
        } else {
            let az_mid = self.follow(a, mid, az_a).az_deg;
            self.follow_to(mid, b, az_mid, utc)
        }
    }
}

/// The time between `a` and `b`, either way round.
fn span(a: SystemTime, b: SystemTime) -> Duration {
    match b.duration_since(a) {
        Ok(d) => d,
        Err(e) => e.duration(),
    }
}

/// Halfway from `a` to `b`, either way round.
fn midpoint(a: SystemTime, b: SystemTime) -> SystemTime {
    let half = span(a, b) / 2;
    if b >= a { a + half } else { a - half }
}

impl Path for SkyPath {
    fn at(&self, utc: SystemTime) -> AxisTarget {
        let model = self.model_axes(utc);
        let play = self.play_offset(utc);
        AxisTarget {
            az_deg: model.az_deg + self.sync.az_deg + self.nudge.az_deg + play.az_deg,
            el_deg: model.el_deg + self.sync.el_deg + self.nudge.el_deg + play.el_deg,
        }
    }

    fn end(&self) -> Option<SystemTime> {
        self.end
    }
}

/// The sync offset that makes `path` point where the telescope measured it pointing at `utc`:
/// `measured − model_axes(utc)`.
pub fn sync_offset(path: &SkyPath, utc: SystemTime, measured: AxisTarget) -> AxisOffset {
    let model = path.model_axes(utc);
    AxisOffset {
        az_deg: measured.az_deg - model.az_deg,
        el_deg: measured.el_deg - model.el_deg,
    }
}

/// Fewest samples [`settled_axes`] accepts.
pub const SETTLED_MIN_SAMPLES: usize = 5;

/// The mean measured axis angles of `samples` (measured, setpoint) if there are at least
/// [`SETTLED_MIN_SAMPLES`] and every measured angle is within `band_deg` of its setpoint on both
/// axes; `None` otherwise.
pub fn settled_axes(samples: &[(AxisTarget, AxisTarget)], band_deg: f64) -> Option<AxisTarget> {
    if samples.len() < SETTLED_MIN_SAMPLES {
        return None;
    }
    let within = |(m, s): &(AxisTarget, AxisTarget)| {
        (s.az_deg - m.az_deg).abs() <= band_deg && (s.el_deg - m.el_deg).abs() <= band_deg
    };
    if !samples.iter().all(within) {
        return None;
    }
    let n = samples.len() as f64;
    Some(AxisTarget {
        az_deg: samples.iter().map(|(m, _)| m.az_deg).sum::<f64>() / n,
        el_deg: samples.iter().map(|(m, _)| m.el_deg).sum::<f64>() / n,
    })
}

/// A synthetic ephemeris for tests: the apparent place is a function of seconds since `t0`.
#[cfg(test)]
pub(crate) mod stub {
    use ephemeris::{Ephemeris, Horizontal, Observer, Target};
    use std::time::{Duration, SystemTime};

    pub fn t0() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    pub fn secs(s: f64) -> SystemTime {
        if s >= 0.0 {
            t0() + Duration::from_secs_f64(s)
        } else {
            t0() - Duration::from_secs_f64(-s)
        }
    }

    pub fn observer() -> Observer {
        Observer {
            lat_deg: 40.0,
            lon_deg: -105.0,
            alt_m: 1600.0,
        }
    }

    pub struct FnEphemeris(pub Box<dyn Fn(f64) -> Horizontal + Send + Sync>);

    impl FnEphemeris {
        pub fn new(f: impl Fn(f64) -> Horizontal + Send + Sync + 'static) -> Self {
            Self(Box::new(f))
        }
    }

    impl Ephemeris for FnEphemeris {
        fn topocentric(
            &self,
            _target: Target,
            utc: SystemTime,
            _observer: &Observer,
        ) -> Horizontal {
            let s = match utc.duration_since(t0()) {
                Ok(d) => d.as_secs_f64(),
                Err(e) => -e.duration().as_secs_f64(),
            };
            let h = (self.0)(s);
            Horizontal {
                az_deg: h.az_deg.rem_euclid(360.0),
                el_deg: h.el_deg,
            }
        }

        /// No refraction: the stub's place is the apparent place.
        fn apparent(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal {
            self.topocentric(target, utc, observer)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::stub::{FnEphemeris, observer, secs, t0};
    use super::*;
    use ephemeris::Body;

    fn level(heading_deg: f64) -> Orientation {
        Orientation {
            base_heading_deg: heading_deg,
            base_pitch_deg: 0.0,
            base_roll_deg: 0.0,
            el_offset_deg: 0.0,
        }
    }

    fn tilted() -> Orientation {
        Orientation {
            base_heading_deg: 30.0,
            base_pitch_deg: 1.5,
            base_roll_deg: -1.0,
            el_offset_deg: 0.7,
        }
    }

    /// Sky azimuth 355° → 5° over 10 minutes at 40° elevation.
    fn crossing_north() -> Arc<dyn Ephemeris> {
        Arc::new(FnEphemeris::new(|s| Horizontal {
            az_deg: 355.0 + s / 60.0,
            el_deg: 40.0,
        }))
    }

    fn path(eph: Arc<dyn Ephemeris>, o: Orientation, current_az: f64) -> SkyPath {
        SkyPath::new(
            eph,
            Body::Mars.into(),
            observer(),
            o,
            AxisOffset::default(),
            t0(),
            current_az,
            None,
        )
    }

    #[test]
    fn crossing_north_keeps_azimuth_continuous() {
        for o in [level(30.0), level(-5.0), tilted()] {
            // From either side of the axis's own wrap: the axis turn must not matter.
            for current in [325.0, -35.0, 1045.0] {
                let p = path(crossing_north(), o, current);
                let mut prev = p.at(t0());
                for s in 1..=600 {
                    let next = p.at(secs(f64::from(s)));
                    let step = next.az_deg - prev.az_deg;
                    assert!(
                        (0.0..1.0).contains(&step),
                        "{o:?} current {current}: az step {step} at {s} s"
                    );
                    prev = next;
                }
                // A jump straight to the end lands on the same turn as walking there.
                let jump = p.at(secs(600.0)).az_deg - p.at(t0()).az_deg;
                assert!((jump - 10.0).abs() < 0.5, "{o:?}: jump {jump}");
            }
        }
    }

    #[test]
    fn azimuth_stays_continuous_over_hours() {
        // Several full turns of sky azimuth over 6 h (and 1 h before the start).
        let eph: Arc<dyn Ephemeris> = Arc::new(FnEphemeris::new(|s| Horizontal {
            az_deg: 100.0 + s * 0.2,
            el_deg: 50.0,
        }));
        let p = path(eph, tilted(), 70.0);
        let a0 = p.at(t0()).az_deg;
        for s in [-3600.0, 1800.0, 3600.0, 4000.0, 21_600.0] {
            let got = p.at(secs(s)).az_deg - a0;
            assert!((got - 0.2 * s).abs() < 1.0, "at {s} s: {got}");
        }
    }

    /// A target on a straight (great-circle) line through the midpoint between the zenith and
    /// the pole of a base pitched 3°, at a sidereal-like 0.25°/min, closest at 1800 s: its sky
    /// azimuth and its axis azimuth swing ~180° in opposite directions.
    fn between_the_poles(o: Orientation) -> Arc<dyn Ephemeris> {
        let pole = super::super::model::axis_to_sky(
            &o,
            AxisTarget {
                az_deg: 0.0,
                el_deg: 90.0 - o.el_offset_deg,
            },
        );
        let enu = |h: Horizontal| {
            let (az, el) = (h.az_deg.to_radians(), h.el_deg.to_radians());
            [el.cos() * az.sin(), el.cos() * az.cos(), el.sin()]
        };
        let unit = |v: [f64; 3]| {
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [v[0] / n, v[1] / n, v[2] / n]
        };
        let (z, p) = ([0.0, 0.0, 1.0], enu(pole));
        let m = unit([z[0] + p[0], z[1] + p[1], z[2] + p[2]]);
        // z × p: perpendicular to the zenith-pole plane, so the closest approach is at m.
        let u = unit([
            z[1] * p[2] - z[2] * p[1],
            z[2] * p[0] - z[0] * p[2],
            z[0] * p[1] - z[1] * p[0],
        ]);
        Arc::new(FnEphemeris::new(move |s| {
            let th = ((s - 1800.0) * 0.25 / 60.0).to_radians();
            let d: Vec<f64> = (0..3).map(|i| th.cos() * m[i] + th.sin() * u[i]).collect();
            Horizontal {
                az_deg: d[0].atan2(d[1]).to_degrees(),
                el_deg: d[2].clamp(-1.0, 1.0).asin().to_degrees(),
            }
        }))
    }

    #[test]
    fn tilted_pass_between_zenith_and_base_pole_is_continuous() {
        let o = Orientation {
            base_heading_deg: 30.0,
            base_pitch_deg: 3.0,
            base_roll_deg: 0.0,
            el_offset_deg: 0.0,
        };
        // Started at 1500 s; also asked before its start.
        let p = SkyPath::new(
            between_the_poles(o),
            Body::Mars.into(),
            observer(),
            o,
            AxisOffset::default(),
            secs(1500.0),
            0.0,
            None,
        );
        let mut prev = p.at(t0());
        for s in 1..=3600 {
            let next = p.at(secs(f64::from(s)));
            let step = next.az_deg - prev.az_deg;
            assert!(step.abs() < 1.0, "az step {step} at {s} s");
            prev = next;
        }
        // The axis azimuth swings about half a turn across the pass.
        let swing = p.at(secs(3600.0)).az_deg - p.at(t0()).az_deg;
        assert!((swing.abs() - 180.0).abs() < 30.0, "swing {swing}");

        // The path is sound, but so near the zenith it is above the mount's reach.
        let limits = super::super::plan::FIRMWARE_DEFAULT_LIMITS;
        assert!(matches!(
            super::super::plan::check_plan(
                &p,
                secs(1500.0),
                super::super::plan::PLAN_WINDOW,
                &limits
            ),
            Err(super::super::plan::PlanRefusal::AboveReach { .. })
        ));
    }

    #[test]
    fn real_moon_track_is_continuous() {
        // The Moon from Denver over 8 h on the real ephemeris, minute by minute.
        let p = SkyPath::new(
            Arc::new(ephemeris::Meeus),
            Body::Moon.into(),
            observer(),
            tilted(),
            AxisOffset::default(),
            t0(),
            0.0,
            None,
        );
        let mut prev = p.at(t0());
        for m in 1..=480 {
            let next = p.at(secs(60.0 * f64::from(m)));
            let step = next.az_deg - prev.az_deg;
            assert!(step.abs() < 2.0, "az step {step} at {m} min");
            prev = next;
        }
    }

    #[test]
    fn start_azimuth_is_nearest_turn_of_current() {
        for current in [725.0, -400.0, 10.0] {
            let p = path(crossing_north(), level(30.0), current);
            let az = p.at(t0()).az_deg;
            assert!((az - current).abs() <= 180.0, "current {current}: {az}");
        }
        // With a sync offset the turn is chosen for the synced angle.
        let p = SkyPath::new(
            crossing_north(),
            Body::Mars.into(),
            observer(),
            level(30.0),
            AxisOffset {
                az_deg: 170.0,
                el_deg: 0.0,
            },
            t0(),
            725.0,
            None,
        );
        let az = p.at(t0()).az_deg;
        assert!((az - 725.0).abs() <= 180.0, "synced: {az}");
    }

    #[test]
    fn nudge_and_sync_add_to_the_model() {
        let sync = AxisOffset {
            az_deg: 1.25,
            el_deg: -0.5,
        };
        let nudge = AxisOffset {
            az_deg: -0.3,
            el_deg: 0.2,
        };
        let end = Some(secs(900.0));
        let p = SkyPath::new(
            crossing_north(),
            Body::Mars.into(),
            observer(),
            tilted(),
            sync,
            t0(),
            325.0,
            end,
        )
        .with_nudge(nudge);
        assert_eq!(p.end(), end);
        assert_eq!(p.sync(), sync);
        assert_eq!(p.nudge(), nudge);
        for s in [0.0, 120.0, 600.0] {
            let t = secs(s);
            let (model, at) = (p.model_axes(t), p.at(t));
            assert!((at.az_deg - (model.az_deg + 1.25 - 0.3)).abs() < 1e-9);
            assert!((at.el_deg - (model.el_deg - 0.5 + 0.2)).abs() < 1e-9);
        }
        // The model is the mount model of the sky place.
        let t = secs(300.0);
        let back = super::super::model::axis_to_sky(&tilted(), p.model_axes(t));
        let sky = p.sky(t);
        assert!(ephemeris::separation_deg(back, sky) < 1e-6);
    }

    #[test]
    fn sync_offset_is_measured_minus_model() {
        let p = path(crossing_north(), tilted(), 325.0);
        let t = secs(42.0);
        let model = p.model_axes(t);
        let measured = AxisTarget {
            az_deg: model.az_deg + 0.8,
            el_deg: model.el_deg - 1.1,
        };
        let offset = sync_offset(&p, t, measured);
        assert!((offset.az_deg - 0.8).abs() < 1e-9);
        assert!((offset.el_deg + 1.1).abs() < 1e-9);
        // A path with that sync points where the telescope was measured.
        let synced = SkyPath::new(
            crossing_north(),
            Body::Mars.into(),
            observer(),
            tilted(),
            offset,
            t0(),
            325.0,
            None,
        );
        let at = synced.at(t);
        assert!((at.az_deg - measured.az_deg).abs() < 1e-9);
        assert!((at.el_deg - measured.el_deg).abs() < 1e-9);
    }

    fn pair(measured: (f64, f64), setpoint: (f64, f64)) -> (AxisTarget, AxisTarget) {
        (
            AxisTarget {
                az_deg: measured.0,
                el_deg: measured.1,
            },
            AxisTarget {
                az_deg: setpoint.0,
                el_deg: setpoint.1,
            },
        )
    }

    #[test]
    fn unsettled_axes_give_none() {
        let settled: Vec<_> = (0..5)
            .map(|i| {
                let d = f64::from(i) * 0.1 - 0.2;
                pair((100.0 + d, 40.0 - d), (100.0, 40.0))
            })
            .collect();
        let mean = settled_axes(&settled, 0.5).unwrap();
        assert!((mean.az_deg - 100.0).abs() < 1e-9);
        assert!((mean.el_deg - 40.0).abs() < 1e-9);

        // One sample outside the band on either axis.
        let mut off_az = settled.clone();
        off_az[2] = pair((100.6, 40.0), (100.0, 40.0));
        assert_eq!(settled_axes(&off_az, 0.5), None);
        let mut off_el = settled.clone();
        off_el[4] = pair((100.0, 39.4), (100.0, 40.0));
        assert_eq!(settled_axes(&off_el, 0.5), None);
        // Too few samples.
        assert_eq!(settled_axes(&settled[..4], 0.5), None);
        assert_eq!(settled_axes(&[], 0.5), None);
    }

    #[test]
    fn an_instant_late_in_a_track_costs_no_more_than_an_early_one() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let calls = Arc::new(AtomicUsize::new(0));
        let counter = calls.clone();
        let eph = Arc::new(FnEphemeris::new(move |s| {
            counter.fetch_add(1, Ordering::Relaxed);
            Horizontal {
                az_deg: s / 240.0,
                el_deg: 40.0,
            }
        }));
        let p = path(eph, tilted(), 0.0);
        let cost = |s: f64| {
            let before = calls.load(Ordering::Relaxed);
            p.at(secs(s));
            calls.load(Ordering::Relaxed) - before
        };
        let early = cost(1.0);
        cost(36_100.0);
        assert_eq!(cost(36_200.0), early);
        assert_eq!(cost(35_000.0), early);
        // A clone (the path under a nudge or in the tracker) shares what was worked out.
        let clone = p.clone();
        let before = calls.load(Ordering::Relaxed);
        clone.at(secs(36_300.0));
        assert_eq!(calls.load(Ordering::Relaxed) - before, early);
    }

    /// Azimuth and elevation moving at constant rates from az 100°, el 40°.
    fn moving(az_dps: f64, el_dps: f64) -> SkyPath {
        let eph = FnEphemeris::new(move |s| Horizontal {
            az_deg: 100.0 + az_dps * s,
            el_deg: 40.0 + el_dps * s,
        });
        path(Arc::new(eph), level(0.0), 100.0)
    }

    const PLAY: AxisOffset = AxisOffset {
        az_deg: 0.3,
        el_deg: 0.2,
    };
    const BOTH_UP: Sides = Sides {
        az: Turn::Up,
        el: Turn::Up,
    };

    #[test]
    fn sides_follow_the_target() {
        let sides = moving(0.004, -0.003).sides(t0());
        assert_eq!((sides.az, sides.el), (Turn::Up, Turn::Down));
        assert_eq!(moving(0.0, 0.0).sides(t0()), BOTH_UP);
    }

    #[test]
    fn gear_play_is_added_only_on_the_other_side() {
        let plain = moving(0.004, -0.003);
        let p = plain.clone().with_gear_play(PLAY, BOTH_UP);
        let (with, without) = (p.at(secs(10.0)), plain.at(secs(10.0)));
        assert!((with.az_deg - without.az_deg).abs() < 1e-9);
        assert!((with.el_deg - without.el_deg + 0.2).abs() < 1e-9);
        // The other way round: synced while turning down, now turning up.
        let synced = Sides {
            az: Turn::Down,
            el: Turn::Down,
        };
        let p = plain.clone().with_gear_play(PLAY, synced);
        let with = p.at(secs(10.0));
        assert!((with.az_deg - without.az_deg - 0.3).abs() < 1e-9);
        assert!((with.el_deg - without.el_deg).abs() < 1e-9);
        // A sync made on this path must not take the correction into its offset twice.
        assert_eq!(p.model_axes(secs(10.0)), plain.model_axes(secs(10.0)));
    }

    #[test]
    fn gear_play_flips_once_at_culmination() {
        let eph = FnEphemeris::new(|s| Horizontal {
            az_deg: 100.0 + 0.004 * s,
            el_deg: 50.0 - 1e-6 * (s - 300.0) * (s - 300.0),
        });
        let plain = path(Arc::new(eph), level(0.0), 100.0);
        let p = plain.clone().with_gear_play(PLAY, BOTH_UP);
        let extra = |s: f64| p.at(secs(s)).el_deg - plain.at(secs(s)).el_deg;
        assert!(extra(299.0).abs() < 1e-9);
        assert!((extra(301.0) + 0.2).abs() < 1e-9);
        let steps: Vec<f64> = (0..600)
            .map(|s| p.at(secs(f64::from(s + 1))).el_deg - p.at(secs(f64::from(s))).el_deg)
            .collect();
        assert!(steps.iter().all(|d| d.abs() < 0.21), "{steps:?}");
        assert_eq!(steps.iter().filter(|d| d.abs() > 0.1).count(), 1);
    }

    #[test]
    fn without_gear_play_the_path_is_unchanged() {
        let plain = moving(-0.004, -0.003);
        let p = plain.clone().with_gear_play(AxisOffset::default(), BOTH_UP);
        assert_eq!(p.at(secs(77.0)), plain.at(secs(77.0)));
        assert_eq!(plain.synced_sides(), None);
        assert_eq!(p.synced_sides(), Some(BOTH_UP));
    }
}
