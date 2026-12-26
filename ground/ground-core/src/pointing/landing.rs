//! Landings: a move that ends with each axis turning the way its target moves, so that the gears
//! rest on the side tracking keeps them on.

use std::sync::Arc;
use std::time::{Duration, SystemTime};

use super::plan::{AxisCaps, MAX_ELEVATION_DEG, PointingLimits};
use super::sky_path::{AxisOffset, SkyPath, Turn};
use crate::tracker::path::{AxisTarget, Path};

/// Most gear play a landing and a correction allow for, in axis degrees.
pub const MAX_GEAR_PLAY_DEG: f64 = 0.6;

/// How much further than the hold band and the gear play an axis overshoots, in degrees: the
/// return must be long enough to leave the band, take up the play and push the axis.
pub const OVERSHOOT_SPARE_DEG: f64 = 0.5;

/// How far above the horizon limit an overshoot must stay, in degrees.
const HORIZON_SPARE_DEG: f64 = 0.5;

/// From the plan to the first points taking effect: the upload, and up to one 1 s step of the
/// tracker's grid with the ramp to its next point.
const START_ALLOWANCE: Duration = Duration::from_secs(3);

/// From the turn to the axes resting on the path: the ramp between two points, and the servo.
const RETURN_ALLOWANCE: Duration = Duration::from_millis(2500);

/// A path entered through a landing: until `turn` it is off by `out`, then it is `base`.
///
/// A track that is started afresh after the turn (the link dropped) follows `base` at once.
#[derive(Clone)]
pub struct Landing {
    base: Arc<dyn Path>,
    out: AxisOffset,
    turn: SystemTime,
    landed: SystemTime,
}

impl Landing {
    /// A landing on `base` from the `measured` axis angles, planned at `now`. `sky` tells the
    /// way the target moves and its elevation; `base` may differ from it by a nudge. `axes`
    /// says whether azimuth and elevation land; an axis left out follows `base`.
    ///
    /// An axis goes straight to the path if it already travels far enough the way the target
    /// moves. So does elevation where the overshoot would leave the telescope's reach.
    pub fn plan(
        base: Arc<dyn Path>,
        sky: &SkyPath,
        axes: [bool; 2],
        now: SystemTime,
        measured: AxisTarget,
        play: AxisOffset,
        limits: &PointingLimits,
    ) -> Landing {
        let goal = base.at(now);
        let sides = sky.sides(now);
        let out = |lands: bool, side: Turn, travel_deg: f64, caps: AxisCaps, play_deg: f64| {
            let overshoot_deg = caps.hold_band_deg + play_deg + OVERSHOOT_SPARE_DEG;
            if !lands || travel_deg * side.sign() >= overshoot_deg {
                0.0
            } else {
                -side.sign() * overshoot_deg
            }
        };
        let az_travel_deg = goal.az_deg - measured.az_deg;
        let el_travel_deg = goal.el_deg - measured.el_deg;
        let az_out_deg = out(axes[0], sides.az, az_travel_deg, limits.az, play.az_deg);
        let mut el_out_deg = out(axes[1], sides.el, el_travel_deg, limits.el, play.el_deg);
        let reach_deg = limits.horizon_limit_deg + HORIZON_SPARE_DEG..=MAX_ELEVATION_DEG;
        if !reach_deg.contains(&(sky.sky(now).el_deg + el_out_deg)) {
            el_out_deg = 0.0;
        }
        let slew = slew_time(az_travel_deg + az_out_deg, limits.az)
            .max(slew_time(el_travel_deg + el_out_deg, limits.el));
        let turn = now + START_ALLOWANCE + slew;
        Landing {
            base,
            out: AxisOffset {
                az_deg: az_out_deg,
                el_deg: el_out_deg,
            },
            turn,
            landed: turn + RETURN_ALLOWANCE,
        }
    }

    /// When the axes should rest on the path.
    pub fn landed(&self) -> SystemTime {
        self.landed
    }
}

/// How long an axis takes over `distance_deg` from rest to rest within `caps`. Caps that are not
/// positive give the longest time that is waited for.
fn slew_time(distance_deg: f64, caps: AxisCaps) -> Duration {
    const LONGEST: Duration = Duration::from_secs(120);
    let distance_deg = distance_deg.abs();
    let (rate, accel) = (caps.max_rate_dps, caps.max_accel_dps2);
    let secs = if distance_deg * accel < rate * rate {
        2.0 * (distance_deg / accel).sqrt()
    } else {
        distance_deg / rate + rate / accel
    };
    Duration::try_from_secs_f64(secs).map_or(LONGEST, |slew| slew.min(LONGEST))
}

impl Path for Landing {
    fn at(&self, utc: SystemTime) -> AxisTarget {
        let base = self.base.at(utc);
        if utc >= self.turn {
            return base;
        }
        AxisTarget {
            az_deg: base.az_deg + self.out.az_deg,
            el_deg: base.el_deg + self.out.el_deg,
        }
    }

    fn end(&self) -> Option<SystemTime> {
        self.base.end()
    }
}

#[cfg(test)]
mod tests {
    use super::super::model::Orientation;
    use super::super::plan::FIRMWARE_DEFAULT_LIMITS;
    use super::super::sky_path::stub::{FnEphemeris, observer, secs, t0};
    use super::*;
    use ephemeris::{Body, Horizontal};

    /// A target at az 100° and `el_deg` that moves at constant rates, on a level base.
    fn sky(el_deg: f64, az_dps: f64, el_dps: f64) -> SkyPath {
        let eph = FnEphemeris::new(move |s| Horizontal {
            az_deg: 100.0 + az_dps * s,
            el_deg: el_deg + el_dps * s,
        });
        let level = Orientation {
            base_heading_deg: 0.0,
            base_pitch_deg: 0.0,
            base_roll_deg: 0.0,
            el_offset_deg: 0.0,
        };
        SkyPath::new(
            Arc::new(eph),
            Body::Mars.into(),
            observer(),
            level,
            AxisOffset::default(),
            t0(),
            100.0,
            Some(secs(900.0)),
        )
    }

    fn at(az_deg: f64, el_deg: f64) -> AxisTarget {
        AxisTarget { az_deg, el_deg }
    }

    fn land(sky: &SkyPath, axes: [bool; 2], measured: AxisTarget, play: AxisOffset) -> Landing {
        let base = Arc::new(sky.clone());
        let limits = FIRMWARE_DEFAULT_LIMITS;
        Landing::plan(base, sky, axes, t0(), measured, play, &limits)
    }

    /// How far the landing is from its path at `s`.
    fn out(landing: &Landing, sky: &SkyPath, s: f64) -> (f64, f64) {
        let (l, p) = (landing.at(secs(s)), sky.at(secs(s)));
        (l.az_deg - p.az_deg, l.el_deg - p.el_deg)
    }

    fn assert_out(got: (f64, f64), want: (f64, f64)) {
        let off = (got.0 - want.0).abs().max((got.1 - want.1).abs());
        assert!(off < 1e-9, "{got:?}, not {want:?}");
    }

    const NO_PLAY: AxisOffset = AxisOffset {
        az_deg: 0.0,
        el_deg: 0.0,
    };

    #[test]
    fn overshoots_against_the_side_then_returns() {
        // Az turns up, el down; the mount is on the target.
        let sky = sky(40.0, 0.004, -0.003);
        let landing = land(&sky, [true, true], at(100.0, 40.0), NO_PLAY);
        assert_out(out(&landing, &sky, 0.0), (-0.9, 0.9));
        assert_out(out(&landing, &sky, 60.0), (0.0, 0.0));
        assert!(landing.landed() > t0() && landing.landed() < secs(8.0));
        assert_eq!(landing.end(), Some(secs(900.0)));
    }

    #[test]
    fn goes_straight_when_already_travelling_that_way() {
        let sky = sky(40.0, 0.004, -0.003);
        // From below in az and from above in el: both already travel the finishing way.
        let landing = land(&sky, [true, true], at(50.0, 60.0), NO_PLAY);
        assert_out(out(&landing, &sky, 0.0), (0.0, 0.0));
        // From the other sides.
        let landing = land(&sky, [true, true], at(150.0, 20.0), NO_PLAY);
        assert_out(out(&landing, &sky, 0.0), (-0.9, 0.9));
        // The right way, but by less than the overshoot.
        let landing = land(&sky, [true, true], at(99.5, 40.5), NO_PLAY);
        assert_out(out(&landing, &sky, 0.0), (-0.9, 0.9));
    }

    #[test]
    fn overshoot_covers_band_and_play() {
        let sky = sky(40.0, 0.004, -0.003);
        let play = AxisOffset {
            az_deg: 0.3,
            el_deg: 0.1,
        };
        let landing = land(&sky, [true, true], at(100.0, 40.0), play);
        assert_out(out(&landing, &sky, 0.0), (-1.2, 1.0));
    }

    #[test]
    fn elevation_goes_straight_near_its_limits() {
        let setting = sky(79.5, 0.004, -0.003);
        let landing = land(&setting, [true, true], at(100.0, 79.5), NO_PLAY);
        assert_out(out(&landing, &setting, 0.0), (-0.9, 0.0));
        let rising = sky(11.0, 0.004, 0.003);
        let landing = land(&rising, [true, true], at(100.0, 11.0), NO_PLAY);
        assert_out(out(&landing, &rising, 0.0), (-0.9, 0.0));
        // The lowest target that is not refused has room.
        let rising = sky(12.0, 0.004, 0.003);
        let landing = land(&rising, [true, true], at(100.0, 12.0), NO_PLAY);
        assert_out(out(&landing, &rising, 0.0), (-0.9, -0.9));
    }

    #[test]
    fn an_axis_left_out_stays_on_the_path() {
        let sky = sky(40.0, 0.004, -0.003);
        let landing = land(&sky, [false, true], at(100.0, 40.0), NO_PLAY);
        assert_out(out(&landing, &sky, 0.0), (0.0, 0.9));
    }

    #[test]
    fn turns_only_after_the_slew() {
        // Az turns up, so from 280.9° it goes down by 180.0 + 0.9 + 0.9: at 90°/s and 180°/s²
        // that takes 181.8 / 90 + 0.5 s.
        let sky = sky(40.0, 0.004, -0.003);
        let landing = land(&sky, [true, true], at(280.9, 40.0), NO_PLAY);
        assert_out(out(&landing, &sky, 5.4), (-0.9, 0.9));
        assert_out(out(&landing, &sky, 5.7), (0.0, 0.0));
        let after = landing.landed().duration_since(t0()).unwrap();
        assert!((after.as_secs_f64() - 8.02).abs() < 0.1, "{after:?}");
    }
}
