//! Plan checks: whether the telescope can follow a sky path (reachable elevation, axis rates and
//! accelerations within the firmware's caps), and when a target stops being reachable.

use std::time::{Duration, SystemTime};

use ephemeris::{Ephemeris, Observer, Target};

use ephemeris::events::{next_above, next_below};
use starfinder_proto::{AxisConfig, Config, ConfigGet, ConfigGetReply, request, response};

use super::PointingError;
use super::sky_path::SkyPath;
use crate::session::{Session, SessionError};
use crate::tracker::path::Path;

/// One axis's supervisor caps (`AxisConfig.max_rate_dps`, `max_accel_dps2`), and its hold
/// band.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisCaps {
    pub max_rate_dps: f64,
    pub max_accel_dps2: f64,
    /// `AxisConfig.hold_band_deg`: how far from a slow setpoint the axis may rest, in degrees.
    pub hold_band_deg: f64,
}

/// The telescope's limits that a pointing plan must respect.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointingLimits {
    pub az: AxisCaps,
    pub el: AxisCaps,
    /// `SupervisorConfig.horizon_limit_deg`: the lowest tube elevation for downward motion.
    pub horizon_limit_deg: f64,
}

/// Margin above the horizon limit that a target must keep to be reachable, in degrees.
pub const ELEVATION_MARGIN_DEG: f64 = 2.0;

/// Highest elevation a target may have, in degrees. The mount's high limit switch closes at 82° of
/// the elevation axis; 2° are left for a tilted base.
pub const MAX_ELEVATION_DEG: f64 = 80.0;

/// How far ahead [`check_plan`] looks by default.
pub const PLAN_WINDOW: Duration = Duration::from_secs(600);

/// Why a plan is refused. The `Display` text is shown to the user as is.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum PlanRefusal {
    #[error("the target is {el_deg:.1}° above the horizon, below the telescope's reach")]
    BelowHorizon { el_deg: f64 },
    #[error("the target is {el_deg:.1}° above the horizon, higher than the telescope can reach")]
    AboveReach { el_deg: f64 },
    #[error(
        "following the target needs the {axis} axis to turn at {rate_dps:.2}°/s, faster than it may"
    )]
    TooFast {
        axis: &'static str,
        rate_dps: f64,
        at: SystemTime,
    },
    #[error(
        "following the target needs the {axis} axis to accelerate at {accel_dps2:.2}°/s², more than it may"
    )]
    TooAccelerating {
        axis: &'static str,
        accel_dps2: f64,
        at: SystemTime,
    },
}

/// The firmware's and the simulator's defaults (`DEFAULT_CONFIG` in
/// `telescope/components/core/include/core/config/default_config.hpp`): used for a field the
/// ConfigGet reply leaves out.
/// `proto/config.proto` does not state values; ConfigGet carries every field, so these apply
/// only to a firmware that predates one of them.
pub const FIRMWARE_DEFAULT_LIMITS: PointingLimits = PointingLimits {
    az: AxisCaps {
        max_rate_dps: 90.0,
        max_accel_dps2: 180.0,
        hold_band_deg: 0.4,
    },
    el: AxisCaps {
        max_rate_dps: 30.0,
        max_accel_dps2: 60.0,
        hold_band_deg: 0.4,
    },
    horizon_limit_deg: 10.0,
};

impl PointingLimits {
    /// The limits in `config`; a field it leaves out takes its [`FIRMWARE_DEFAULT_LIMITS`] value.
    pub fn from_config(config: &Config) -> PointingLimits {
        let caps = |axis: &Option<AxisConfig>, default: AxisCaps| {
            let axis = (*axis).unwrap_or_default();
            AxisCaps {
                max_rate_dps: axis.max_rate_dps.unwrap_or(default.max_rate_dps),
                max_accel_dps2: axis.max_accel_dps2.unwrap_or(default.max_accel_dps2),
                hold_band_deg: axis.hold_band_deg.unwrap_or(default.hold_band_deg),
            }
        };
        let d = FIRMWARE_DEFAULT_LIMITS;
        PointingLimits {
            az: caps(&config.az, d.az),
            el: caps(&config.el, d.el),
            horizon_limit_deg: config
                .supervisor
                .as_ref()
                .and_then(|s| s.horizon_limit_deg)
                .unwrap_or(d.horizon_limit_deg),
        }
    }
}

/// Reads the limits with ConfigGet (see [`PointingLimits::from_config`]); a field the reply leaves out takes its
/// [`FIRMWARE_DEFAULT_LIMITS`] value. A reply that is not a ConfigGetReply with a config is
/// `SessionError::UnexpectedReply`.
pub async fn fetch_limits(session: &Session) -> Result<PointingLimits, PointingError> {
    let response = session
        .request(request::Command::ConfigGet(ConfigGet {}))
        .await?;
    let Some(response::Result::ConfigGet(ConfigGetReply {
        config: Some(config),
    })) = response.result
    else {
        return Err(SessionError::UnexpectedReply.into());
    };
    Ok(PointingLimits::from_config(&config))
}

/// When `target`'s apparent elevation first leaves the telescope's reach within 24 h of `from`:
/// below `horizon_limit_deg + ELEVATION_MARGIN_DEG` or above [`MAX_ELEVATION_DEG`], whichever
/// comes first. `Some(from)` if it already has, `None` if it stays reachable for 24 h.
pub fn plan_end(
    eph: &dyn Ephemeris,
    target: Target,
    observer: &Observer,
    from: SystemTime,
    limits: &PointingLimits,
) -> Option<SystemTime> {
    let day = Duration::from_secs(24 * 3600);
    let lowest_deg = limits.horizon_limit_deg + ELEVATION_MARGIN_DEG;
    let below = next_below(eph, target, observer, from, day, lowest_deg);
    let above = next_above(eph, target, observer, from, day, MAX_ELEVATION_DEG);
    below.into_iter().chain(above).min()
}

/// The start of the window the telescope's shaper owns: the slew to the path.
const SLEW_ALLOWANCE: Duration = Duration::from_secs(60);

/// Refuses `path` from `from` if its target's apparent elevation at `from` is below the reachable
/// elevation or above [`MAX_ELEVATION_DEG`], or if following it over `window` (to the path's end, if sooner) needs an axis rate
/// or acceleration above the caps. Rates and accelerations are central differences of the
/// path's axis angles at 1 s, from `from` + 60 s on (the slew is shaped by the telescope).
///
/// Takes a [`SkyPath`] rather than any `Path`: the elevation check needs the target's sky
/// elevation, which a `Path`'s axis angles do not give.
pub fn check_plan(
    path: &SkyPath,
    from: SystemTime,
    window: Duration,
    limits: &PointingLimits,
) -> Result<(), PlanRefusal> {
    let el_deg = path.sky(from).el_deg;
    if el_deg < limits.horizon_limit_deg + ELEVATION_MARGIN_DEG {
        return Err(PlanRefusal::BelowHorizon { el_deg });
    }
    if el_deg > MAX_ELEVATION_DEG {
        return Err(PlanRefusal::AboveReach { el_deg });
    }
    check_rates(path, from, window, limits)
}

fn check_rates(
    path: &dyn Path,
    from: SystemTime,
    window: Duration,
    limits: &PointingLimits,
) -> Result<(), PlanRefusal> {
    let mut last = from + window;
    if let Some(end) = path.end() {
        last = last.min(end);
    }
    let second = Duration::from_secs(1);
    let mut t = from + SLEW_ALLOWANCE;
    if t > last {
        return Ok(());
    }
    let (mut before, mut here) = (path.at(t - second), path.at(t));
    while t <= last {
        let after = path.at(t + second);
        for (axis, caps, b, h, a) in [
            (
                "azimuth",
                limits.az,
                before.az_deg,
                here.az_deg,
                after.az_deg,
            ),
            (
                "elevation",
                limits.el,
                before.el_deg,
                here.el_deg,
                after.el_deg,
            ),
        ] {
            let rate_dps = ((a - b) / 2.0).abs();
            if rate_dps > caps.max_rate_dps {
                return Err(PlanRefusal::TooFast {
                    axis,
                    rate_dps,
                    at: t,
                });
            }
            let accel_dps2 = (a - 2.0 * h + b).abs();
            if accel_dps2 > caps.max_accel_dps2 {
                return Err(PlanRefusal::TooAccelerating {
                    axis,
                    accel_dps2,
                    at: t,
                });
            }
        }
        (before, here) = (here, after);
        t += second;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::super::model::Orientation;
    use super::super::sky_path::AxisOffset;
    use super::super::sky_path::stub::{FnEphemeris, observer, secs, t0};
    use super::*;
    use crate::config_fields::{Value, partial_config};
    use crate::test_support::connected;
    use ephemeris::Body;
    use ephemeris::Horizontal;
    use starfinder_proto::SupervisorConfig;
    use std::collections::BTreeMap;
    use std::sync::Arc;

    fn limits() -> PointingLimits {
        PointingLimits {
            az: AxisCaps {
                max_rate_dps: 30.0,
                max_accel_dps2: 60.0,
                hold_band_deg: 0.4,
            },
            el: AxisCaps {
                max_rate_dps: 5.0,
                max_accel_dps2: 1.0,
                hold_band_deg: 0.4,
            },
            horizon_limit_deg: 10.0,
        }
    }

    fn level() -> Orientation {
        Orientation {
            base_heading_deg: 20.0,
            base_pitch_deg: 0.0,
            base_roll_deg: 0.0,
            el_offset_deg: 0.0,
        }
    }

    fn sky_path(f: impl Fn(f64) -> Horizontal + Send + Sync + 'static) -> SkyPath {
        SkyPath::new(
            Arc::new(FnEphemeris::new(f)),
            Body::Jupiter.into(),
            observer(),
            level(),
            AxisOffset::default(),
            t0(),
            0.0,
            None,
        )
    }

    #[test]
    fn below_horizon_is_refused() {
        let low = sky_path(|_| Horizontal {
            az_deg: 120.0,
            el_deg: 11.5,
        });
        match check_plan(&low, t0(), PLAN_WINDOW, &limits()) {
            Err(PlanRefusal::BelowHorizon { el_deg }) => assert!((el_deg - 11.5).abs() < 1e-9),
            other => panic!("{other:?}"),
        }
        let up = sky_path(|_| Horizontal {
            az_deg: 120.0,
            el_deg: 12.5,
        });
        assert_eq!(check_plan(&up, t0(), PLAN_WINDOW, &limits()), Ok(()));
        // The sky elevation counts, not the axis angle: a 3° elevation offset would put the
        // axis angle above 12° for a target at 11.5°.
        let offset = SkyPath::new(
            Arc::new(FnEphemeris::new(|_| Horizontal {
                az_deg: 120.0,
                el_deg: 11.5,
            })),
            Body::Jupiter.into(),
            observer(),
            Orientation {
                el_offset_deg: -3.0,
                ..level()
            },
            AxisOffset::default(),
            t0(),
            0.0,
            None,
        );
        assert!(matches!(
            check_plan(&offset, t0(), PLAN_WINDOW, &limits()),
            Err(PlanRefusal::BelowHorizon { .. })
        ));
    }

    #[test]
    fn above_reach_is_refused() {
        let at = |el_deg: f64| {
            let path = sky_path(move |_| Horizontal {
                az_deg: 120.0,
                el_deg,
            });
            check_plan(&path, t0(), PLAN_WINDOW, &limits())
        };
        match at(80.5) {
            Err(PlanRefusal::AboveReach { el_deg }) => assert!((el_deg - 80.5).abs() < 1e-9),
            other => panic!("{other:?}"),
        }
        assert_eq!(at(79.5), Ok(()));
    }

    #[test]
    fn too_fast_is_refused_after_the_first_minute() {
        // 50°/s in azimuth for the first 55 s, then still: the slew's business, not refused.
        let early = sky_path(|s| Horizontal {
            az_deg: 100.0 + 50.0 * s.clamp(0.0, 55.0),
            el_deg: 45.0,
        });
        assert_eq!(check_plan(&early, t0(), PLAN_WINDOW, &limits()), Ok(()));

        // Still until 120 s, then 50°/s: refused, at or after the first minute.
        let late = sky_path(|s| Horizontal {
            az_deg: 100.0 + 50.0 * (s - 120.0).max(0.0),
            el_deg: 45.0,
        });
        match check_plan(&late, t0(), PLAN_WINDOW, &limits()) {
            Err(PlanRefusal::TooFast { axis, rate_dps, at }) => {
                assert_eq!(axis, "azimuth");
                assert!((rate_dps - 50.0).abs() < 1.0, "{rate_dps}");
                assert!(at >= secs(120.0) && at <= secs(122.0), "{at:?}");
            }
            other => panic!("{other:?}"),
        }
        // Outside the window: not checked.
        assert_eq!(
            check_plan(&late, t0(), Duration::from_secs(100), &limits()),
            Ok(())
        );

        // Elevation wobbling 1° at 1.5 rad/s: slow (≈1°/s) but accelerating ≈2°/s² > 1°/s².
        let wobble = sky_path(|s| Horizontal {
            az_deg: 100.0,
            el_deg: 45.0 + (1.5 * s).sin(),
        });
        match check_plan(&wobble, t0(), PLAN_WINDOW, &limits()) {
            Err(PlanRefusal::TooAccelerating {
                axis, accel_dps2, ..
            }) => {
                assert_eq!(axis, "elevation");
                assert!(accel_dps2 > 1.0 && accel_dps2 < 2.0, "{accel_dps2}");
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn refusals_read_well() {
        let below = PlanRefusal::BelowHorizon { el_deg: 8.04 };
        assert_eq!(
            below.to_string(),
            "the target is 8.0° above the horizon, below the telescope's reach"
        );
        let above = PlanRefusal::AboveReach { el_deg: 84.26 };
        assert_eq!(
            above.to_string(),
            "the target is 84.3° above the horizon, higher than the telescope can reach"
        );
        let fast = PlanRefusal::TooFast {
            axis: "azimuth",
            rate_dps: 41.256,
            at: t0(),
        };
        assert_eq!(
            fast.to_string(),
            "following the target needs the azimuth axis to turn at 41.26°/s, faster than it may"
        );
    }

    #[test]
    fn plan_end_is_when_target_climbs_out_of_reach() {
        // Rising 0.01°/s from 70°: passes 80° at 1000 s.
        let eph = FnEphemeris::new(|s| Horizontal {
            az_deg: 180.0,
            el_deg: 70.0 + 0.01 * s,
        });
        let end = |from| plan_end(&eph, Body::Saturn.into(), &observer(), from, &limits());
        let s = end(t0()).unwrap().duration_since(t0()).unwrap();
        assert!((s.as_secs_f64() - 1000.0).abs() <= 1.0, "{s:?}");
        // Already at 85°: now.
        assert_eq!(end(secs(1500.0)), Some(secs(1500.0)));
    }

    #[test]
    fn plan_end_is_the_sooner_of_the_two_ends() {
        // Up to 85° at 1500 s and down again at 0.01°/s: out of reach from 1000 s.
        let eph = FnEphemeris::new(|s| Horizontal {
            az_deg: 180.0,
            el_deg: 85.0 - 0.01 * (s - 1500.0).abs(),
        });
        let end = |from| plan_end(&eph, Body::Saturn.into(), &observer(), from, &limits());
        let s = end(t0()).unwrap().duration_since(t0()).unwrap();
        assert!((s.as_secs_f64() - 1000.0).abs() <= 1.0, "{s:?}");
        // On the way down it leaves at the low end, 12°, at 8800 s.
        let s = end(secs(2500.0)).unwrap().duration_since(t0()).unwrap();
        assert!((s.as_secs_f64() - 8800.0).abs() <= 1.0, "{s:?}");
    }

    #[test]
    fn plan_end_is_when_target_reaches_the_limit() {
        // Setting 0.01°/s from 30°: reaches 12° (10° limit + 2° margin) at 1800 s.
        let eph = FnEphemeris::new(|s| Horizontal {
            az_deg: 250.0,
            el_deg: 30.0 - 0.01 * s,
        });
        let end = plan_end(&eph, Body::Saturn.into(), &observer(), t0(), &limits()).unwrap();
        let s = end.duration_since(t0()).unwrap().as_secs_f64();
        assert!((s - 1800.0).abs() <= 1.0, "{s}");
        // Already below: now.
        assert_eq!(
            plan_end(
                &eph,
                Body::Saturn.into(),
                &observer(),
                secs(2000.0),
                &limits()
            ),
            Some(secs(2000.0))
        );
        // Never sets within 24 h.
        let up = FnEphemeris::new(|_| Horizontal {
            az_deg: 0.0,
            el_deg: 60.0,
        });
        assert_eq!(
            plan_end(&up, Body::Saturn.into(), &observer(), t0(), &limits()),
            None
        );
    }

    #[tokio::test]
    async fn fetch_limits_reads_config_get() {
        let (session, mut fake) = connected().await;
        let telescope = async {
            let command = fake.next_command().await;
            assert!(
                matches!(command, request::Command::ConfigGet(_)),
                "{command:?}"
            );
            fake.reply(response::Result::ConfigGet(ConfigGetReply {
                config: Some(Config {
                    az: Some(AxisConfig {
                        max_rate_dps: Some(12.0),
                        max_accel_dps2: Some(24.0),
                        hold_band_deg: Some(0.4),
                        ..Default::default()
                    }),
                    // No caps for elevation: the firmware defaults.
                    el: Some(AxisConfig::default()),
                    supervisor: Some(SupervisorConfig {
                        horizon_limit_deg: Some(15.0),
                        ..Default::default()
                    }),
                    ..Default::default()
                }),
            }))
            .await;
        };
        let (limits, ()) = tokio::join!(fetch_limits(&session), telescope);
        assert_eq!(
            limits.unwrap(),
            PointingLimits {
                az: AxisCaps {
                    max_rate_dps: 12.0,
                    max_accel_dps2: 24.0,
                    hold_band_deg: 0.4,
                },
                el: AxisCaps {
                    max_rate_dps: 30.0,
                    max_accel_dps2: 60.0,
                    hold_band_deg: 0.4,
                },
                horizon_limit_deg: 15.0,
            }
        );

        // A reply that is not a ConfigGetReply is an error.
        let telescope = async {
            fake.next_command().await;
            fake.accept().await;
        };
        let (limits, ()) = tokio::join!(fetch_limits(&session), telescope);
        assert!(
            matches!(limits, Err(PointingError::Session(_))),
            "{limits:?}"
        );
    }

    #[test]
    fn limits_from_config_fill_absent_fields_with_firmware_defaults() {
        let c = partial_config(&BTreeMap::from([
            ("el.max_rate_dps", Value::F64(3.0)),
            ("supervisor.horizon_limit_deg", Value::F64(15.0)),
        ]));
        let l = PointingLimits::from_config(&c);
        assert_eq!(l.el.max_rate_dps, 3.0);
        assert_eq!(l.horizon_limit_deg, 15.0);
        assert_eq!(l.az, FIRMWARE_DEFAULT_LIMITS.az);
    }
}
