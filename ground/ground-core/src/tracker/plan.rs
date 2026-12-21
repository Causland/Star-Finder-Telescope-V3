//! Pure planning for the tracker: config checks, the point grid and path sampling.

use std::time::Duration;

use starfinder_proto::{Mode, TrajectoryPoint};

use super::path::Path;
use super::{TrackEnd, TrackError};
use crate::time_sync::TimeSyncEstimate;

/// Most points one upload carries.
pub const MAX_BATCH_POINTS: usize = 32;
/// Points the telescope's trajectory buffer holds.
pub const BUFFER_CAPACITY: usize = 256;

#[derive(Clone, Debug, PartialEq)]
pub struct TrackerConfig {
    /// Spacing of trajectory points.
    pub step: Duration,
    /// How far ahead of the telescope clock the buffer is filled.
    pub lead: Duration,
    /// Refill when the buffered time ahead falls below this.
    pub refill_below: Duration,
    /// Least slack between an upload's arrival and its first point.
    pub min_margin: Duration,
}

impl Default for TrackerConfig {
    fn default() -> Self {
        TrackerConfig {
            step: Duration::from_secs(1),
            lead: Duration::from_secs(60),
            refill_below: Duration::from_secs(30),
            min_margin: Duration::from_millis(200),
        }
    }
}

pub fn validate(config: &TrackerConfig) -> Result<(), TrackError> {
    // Points sit on a grid of whole microseconds.
    if config.step < Duration::from_micros(1) {
        return Err(TrackError::Config("step must be at least 1 µs".into()));
    }
    if config.refill_below >= config.lead {
        return Err(TrackError::Config(
            "refill_below must be less than lead".into(),
        ));
    }
    // The first point sits at least `min_margin` ahead, and the first upload must hold one.
    if config.lead <= config.min_margin {
        return Err(TrackError::Config(
            "lead must be more than min_margin".into(),
        ));
    }
    // A top-up is checked every `step` and lands `min_margin` ahead at the earliest, so a
    // lower refill mark can let the buffer run out between checks.
    if config.refill_below < config.step + config.min_margin {
        return Err(TrackError::Config(
            "refill_below must be at least step plus min_margin".into(),
        ));
    }
    let lead_points = config.lead.as_nanos().div_ceil(config.step.as_nanos()) + 1;
    if lead_points + MAX_BATCH_POINTS as u128 > BUFFER_CAPACITY as u128 {
        return Err(TrackError::Config(format!(
            "lead of {lead_points} points plus a batch of {MAX_BATCH_POINTS} \
             overflows the {BUFFER_CAPACITY}-point buffer"
        )));
    }
    Ok(())
}

/// How far ahead of now the first uploaded point must be: twice the round trip,
/// but never less than `min_margin`.
pub fn margin(config: &TrackerConfig, estimate: &TimeSyncEstimate) -> Duration {
    config.min_margin.max(estimate.rtt * 2)
}

/// The telescope times at which points may sit: `origin_us + k * step_us`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid {
    pub origin_us: u64,
    pub step_us: u64,
}

impl Grid {
    /// The first grid time at or after `t_us`.
    pub fn at_or_after(&self, t_us: u64) -> u64 {
        if t_us <= self.origin_us {
            return self.origin_us;
        }
        let step = self.step_us.max(1);
        let steps = (t_us - self.origin_us).div_ceil(step);
        self.origin_us.saturating_add(steps.saturating_mul(step))
    }
}

/// Points on `grid` from `from_us` to `until_us` (inclusive), cut off at the path's end.
/// A path that ends inside the range, off the grid, gets a last point at its end.
pub fn sample(
    path: &dyn Path,
    estimate: &TimeSyncEstimate,
    grid: Grid,
    from_us: u64,
    until_us: u64,
) -> Result<Vec<TrajectoryPoint>, TrackError> {
    let end_us = path.end().map(|end| estimate.to_telescope_us(end));
    let last_us = end_us.map_or(until_us, |end| end.min(until_us));
    let step = grid.step_us.max(1);

    let mut points = Vec::new();
    let mut t_us = grid.at_or_after(from_us);
    while t_us <= last_us {
        points.push(point_at(path, estimate, t_us)?);
        match t_us.checked_add(step) {
            Some(next) => t_us = next,
            None => break,
        }
    }
    if let Some(end) = end_us {
        let off_grid = points.last().is_none_or(|last| last.t_us < end);
        if end >= from_us && end <= until_us && off_grid {
            points.push(point_at(path, estimate, end)?);
        }
    }
    Ok(points)
}

fn point_at(
    path: &dyn Path,
    estimate: &TimeSyncEstimate,
    t_us: u64,
) -> Result<TrajectoryPoint, TrackError> {
    let target = path.at(estimate.to_utc(t_us));
    let (az_deg, el_deg) = (target.az_deg as f32, target.el_deg as f32);
    if !az_deg.is_finite() || !el_deg.is_finite() {
        return Err(TrackError::InvalidPath(format!(
            "non-finite angles at t_us {t_us}: az {}, el {}",
            target.az_deg, target.el_deg
        )));
    }
    Ok(TrajectoryPoint {
        t_us,
        az_deg,
        el_deg,
    })
}

/// Explains why the telescope left trajectory mode: after the path's end it played
/// the trajectory out; otherwise it stopped on its own.
pub fn classify_end(mode: Mode, path_end_us: Option<u64>, telescope_now_us: u64) -> TrackEnd {
    match path_end_us {
        Some(end) if mode == Mode::Hold && telescope_now_us >= end => TrackEnd::Completed,
        _ => TrackEnd::TelescopeEnded { mode },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tracker::path::{AxisTarget, Point, Sweep};
    use std::time::SystemTime;

    fn t0() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    fn estimate(rtt: Duration) -> TimeSyncEstimate {
        TimeSyncEstimate {
            telescope_us: 10_000_000,
            utc: t0(),
            rtt,
        }
    }

    fn fast() -> TimeSyncEstimate {
        estimate(Duration::from_millis(2))
    }

    fn sweep(end: Option<SystemTime>) -> Sweep {
        Sweep {
            start_utc: t0(),
            start: AxisTarget {
                az_deg: 10.0,
                el_deg: 5.0,
            },
            az_rate_dps: 2.0,
            el_rate_dps: 0.0,
            end,
        }
    }

    fn config_with_lead(secs: u64) -> TrackerConfig {
        TrackerConfig {
            lead: Duration::from_secs(secs),
            ..TrackerConfig::default()
        }
    }

    #[test]
    fn default_config_is_valid() {
        assert!(validate(&TrackerConfig::default()).is_ok());
    }

    #[test]
    fn config_rejects_zero_step() {
        let config = TrackerConfig {
            step: Duration::ZERO,
            ..TrackerConfig::default()
        };
        assert!(matches!(validate(&config), Err(TrackError::Config(_))));
    }

    #[test]
    fn config_rejects_a_step_under_a_microsecond() {
        let config = TrackerConfig {
            step: Duration::from_nanos(999),
            lead: Duration::from_micros(100),
            refill_below: Duration::from_micros(50),
            ..TrackerConfig::default()
        };
        assert!(matches!(validate(&config), Err(TrackError::Config(_))));
    }

    #[test]
    fn config_rejects_refill_not_below_lead() {
        let config = TrackerConfig {
            refill_below: Duration::from_secs(60),
            ..TrackerConfig::default()
        };
        assert!(matches!(validate(&config), Err(TrackError::Config(_))));
    }

    #[test]
    fn config_rejects_lead_not_past_the_margin() {
        let config = TrackerConfig {
            step: Duration::from_millis(10),
            lead: Duration::from_millis(200),
            refill_below: Duration::from_millis(100),
            min_margin: Duration::from_millis(200),
        };
        assert!(matches!(validate(&config), Err(TrackError::Config(_))));
    }

    #[test]
    fn config_rejects_refill_under_a_step_plus_the_margin() {
        let config = TrackerConfig {
            step: Duration::from_millis(500),
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(699),
            min_margin: Duration::from_millis(200),
        };
        assert!(matches!(validate(&config), Err(TrackError::Config(_))));
        let config = TrackerConfig {
            refill_below: Duration::from_millis(700),
            ..config
        };
        assert!(validate(&config).is_ok());
    }

    #[test]
    fn test_configs_are_valid() {
        let unit = TrackerConfig {
            step: Duration::from_millis(100),
            lead: Duration::from_secs(6),
            refill_below: Duration::from_secs(3),
            min_margin: Duration::from_millis(200),
        };
        let sim = TrackerConfig {
            step: Duration::from_millis(500),
            ..unit.clone()
        };
        let short = TrackerConfig {
            lead: Duration::from_secs(1),
            refill_below: Duration::from_millis(500),
            ..unit.clone()
        };
        for config in [unit, sim, short] {
            assert!(validate(&config).is_ok(), "{config:?}");
        }
    }

    #[test]
    fn config_rejects_lead_that_overflows_the_buffer() {
        assert!(matches!(
            validate(&config_with_lead(224)),
            Err(TrackError::Config(_))
        ));
        assert!(validate(&config_with_lead(222)).is_ok());
    }

    #[test]
    fn margin_is_the_floor_for_a_fast_link() {
        assert_eq!(
            margin(&TrackerConfig::default(), &fast()),
            Duration::from_millis(200)
        );
    }

    #[test]
    fn margin_is_twice_rtt_for_a_slow_link() {
        assert_eq!(
            margin(
                &TrackerConfig::default(),
                &estimate(Duration::from_millis(150))
            ),
            Duration::from_millis(300)
        );
    }

    #[test]
    fn grid_rounds_up_to_the_next_step() {
        let grid = Grid {
            origin_us: 1_000_000,
            step_us: 500_000,
        };
        assert_eq!(grid.at_or_after(1_000_000), 1_000_000);
        assert_eq!(grid.at_or_after(1_000_001), 1_500_000);
        assert_eq!(grid.at_or_after(0), 1_000_000);
    }

    #[test]
    fn sample_puts_points_on_the_grid() {
        let grid = Grid {
            origin_us: 10_000_000,
            step_us: 500_000,
        };
        let points = sample(&sweep(None), &fast(), grid, 10_000_000, 12_000_000).unwrap();
        let times: Vec<u64> = points.iter().map(|p| p.t_us).collect();
        assert_eq!(
            times,
            [10_000_000, 10_500_000, 11_000_000, 11_500_000, 12_000_000]
        );
        for (point, az) in points.iter().zip([10.0, 11.0, 12.0, 13.0, 14.0]) {
            assert!((point.az_deg - az).abs() < 1e-4, "{point:?}");
        }
        assert!(times.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn sample_ends_exactly_at_a_finite_end() {
        let grid = Grid {
            origin_us: 10_000_000,
            step_us: 1_000_000,
        };
        let path = sweep(Some(t0() + Duration::from_millis(1200)));
        let points = sample(&path, &fast(), grid, 10_000_000, 20_000_000).unwrap();
        let times: Vec<u64> = points.iter().map(|p| p.t_us).collect();
        assert_eq!(times, [10_000_000, 11_000_000, 11_200_000]);
    }

    #[test]
    fn point_path_holds_its_target_until_its_time() {
        let target = AxisTarget {
            az_deg: 90.0,
            el_deg: 45.0,
        };
        let path = Point {
            target,
            at: t0() + Duration::from_secs(3),
        };
        let grid = Grid {
            origin_us: 10_000_000,
            step_us: 1_000_000,
        };
        let points = sample(&path, &fast(), grid, 10_000_000, 20_000_000).unwrap();
        let times: Vec<u64> = points.iter().map(|p| p.t_us).collect();
        assert_eq!(times, [10_000_000, 11_000_000, 12_000_000, 13_000_000]);
        assert!(points.iter().all(|p| p.az_deg == 90.0 && p.el_deg == 45.0));
    }

    #[test]
    fn non_finite_angles_are_rejected() {
        let path = Point {
            target: AxisTarget {
                az_deg: f64::NAN,
                el_deg: 0.0,
            },
            at: t0() + Duration::from_secs(3),
        };
        let grid = Grid {
            origin_us: 10_000_000,
            step_us: 1_000_000,
        };
        let result = sample(&path, &fast(), grid, 10_000_000, 20_000_000);
        assert!(matches!(result, Err(TrackError::InvalidPath(_))));
    }

    #[test]
    fn classify_end_after_the_path_end_is_completed() {
        assert_eq!(
            classify_end(Mode::Hold, Some(5_000_000), 6_000_000),
            TrackEnd::Completed
        );
    }

    #[test]
    fn classify_end_before_the_path_end_is_the_telescope_ending() {
        assert_eq!(
            classify_end(Mode::Hold, Some(5_000_000), 4_000_000),
            TrackEnd::TelescopeEnded { mode: Mode::Hold }
        );
    }

    #[test]
    fn classify_end_on_a_fault_after_the_path_end_is_the_telescope_ending() {
        assert_eq!(
            classify_end(Mode::Fault, Some(5_000_000), 6_000_000),
            TrackEnd::TelescopeEnded { mode: Mode::Fault }
        );
    }

    #[test]
    fn classify_end_without_a_path_end_is_the_telescope_ending() {
        assert_eq!(
            classify_end(Mode::Fault, None, 6_000_000),
            TrackEnd::TelescopeEnded { mode: Mode::Fault }
        );
    }
}
