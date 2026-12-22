//! Sky paths: a body's apparent place turned into mount axis angles over time, with the sync
//! offset and the user's nudge added, and the azimuth axis angle kept continuous.

use std::sync::Arc;
use std::time::{Duration, SystemTime};

use ephemeris::{Body, Ephemeris, Horizontal, Observer};

use super::model::{Orientation, sky_to_axis};
use crate::tracker::path::{AxisTarget, Path};

/// A correction added to the model's axis angles, in axis degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisOffset {
    pub az_deg: f64,
    pub el_deg: f64,
}

/// The sky azimuth is unwrapped on a grid of this step from the path's start: short enough that
/// the azimuth turns less than 180° per step unless the body passes very near the zenith (the
/// same step as the event search's).
const UNWRAP_STEP_S: f64 = 600.0;

/// Follows a body across the sky in axis angles.
#[derive(Clone)]
pub struct SkyPath {
    eph: Arc<dyn Ephemeris>,
    body: Body,
    observer: Observer,
    orientation: Orientation,
    sync: AxisOffset,
    nudge: AxisOffset,
    start: SystemTime,
    /// The body's sky azimuth at `start`, in [0, 360).
    sky_az_start_deg: f64,
    /// The model's azimuth axis angle at `start`, on the turn chosen by `new`.
    az_ref_deg: f64,
    end: Option<SystemTime>,
}

impl SkyPath {
    /// A path for `body` from `start`. At `start` the azimuth axis angle (sync included) is on
    /// the turn nearest `current_az_axis_deg`, so the slew to it is at most half a turn.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        eph: Arc<dyn Ephemeris>,
        body: Body,
        observer: Observer,
        orientation: Orientation,
        sync: AxisOffset,
        start: SystemTime,
        current_az_axis_deg: f64,
        end: Option<SystemTime>,
    ) -> Self {
        let sky = eph.apparent(body, start, &observer);
        let az_ref_deg = sky_to_axis(&orientation, sky, current_az_axis_deg - sync.az_deg).az_deg;
        Self {
            eph,
            body,
            observer,
            orientation,
            sync,
            nudge: AxisOffset::default(),
            start,
            sky_az_start_deg: sky.az_deg,
            az_ref_deg,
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

    /// The body's apparent (refracted) place at `utc`.
    pub fn sky(&self, utc: SystemTime) -> Horizontal {
        self.eph.apparent(self.body, utc, &self.observer)
    }

    /// The model's axis angles at `utc`, without sync or nudge.
    pub fn model_axes(&self, utc: SystemTime) -> AxisTarget {
        let (sky, sky_az_change_deg) = self.unwrapped_sky(utc);
        sky_to_axis(&self.orientation, sky, self.az_ref_deg + sky_az_change_deg)
    }

    pub fn sync(&self) -> AxisOffset {
        self.sync
    }

    pub fn nudge(&self) -> AxisOffset {
        self.nudge
    }

    /// The sky place at `utc` and how far its azimuth has turned since `start`, unwrapped: the
    /// sum of the wrapped changes along a grid of [`UNWRAP_STEP_S`] anchored at `start`, then from
    /// the last grid point to `utc`. Neighbouring instants share every step but the last, so the
    /// result is continuous in `utc`.
    fn unwrapped_sky(&self, utc: SystemTime) -> (Horizontal, f64) {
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
        let step = Duration::from_secs_f64(UNWRAP_STEP_S);
        let mut change = 0.0;
        let mut prev_az = self.sky_az_start_deg;
        let mut done = Duration::ZERO;
        while offset - done > step {
            done += step;
            let az = self.sky(at(done)).az_deg;
            change += wrap_180(az - prev_az);
            prev_az = az;
        }
        let sky = self.sky(utc);
        change += wrap_180(sky.az_deg - prev_az);
        (sky, change)
    }
}

impl Path for SkyPath {
    fn at(&self, utc: SystemTime) -> AxisTarget {
        let model = self.model_axes(utc);
        AxisTarget {
            az_deg: model.az_deg + self.sync.az_deg + self.nudge.az_deg,
            el_deg: model.el_deg + self.sync.el_deg + self.nudge.el_deg,
        }
    }

    fn end(&self) -> Option<SystemTime> {
        self.end
    }
}

/// `deg` in [-180, 180).
fn wrap_180(deg: f64) -> f64 {
    (deg + 180.0).rem_euclid(360.0) - 180.0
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
    use ephemeris::{Body, Ephemeris, Horizontal, Observer};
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
        fn topocentric(&self, _body: Body, utc: SystemTime, _observer: &Observer) -> Horizontal {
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
        fn apparent(&self, body: Body, utc: SystemTime, observer: &Observer) -> Horizontal {
            self.topocentric(body, utc, observer)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::stub::{FnEphemeris, observer, secs, t0};
    use super::*;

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
            Body::Mars,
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

    #[test]
    fn real_moon_track_is_continuous() {
        // The Moon from Denver over 8 h on the real ephemeris, minute by minute.
        let p = SkyPath::new(
            Arc::new(ephemeris::Meeus),
            Body::Moon,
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
            Body::Mars,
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
            Body::Mars,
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
            Body::Mars,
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
}
