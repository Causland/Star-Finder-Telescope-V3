//! The plot series: the path, the setpoint and the measured angle of each axis over the
//! telemetry history, and the error between measured and path.

use ground_core::telemetry_store::TelemetryStore;
use ground_core::time_sync::TimeSyncEstimate;
use ground_core::tracker::path::Path;
use starfinder_proto::AxisState;
use std::sync::Arc;

/// Both axes' series.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlotSeries {
    pub az: AxisSeries,
    pub el: AxisSeries,
}

/// One axis's series: points `[x, y]`, x in seconds relative to the newest sample (≤ 0),
/// y in degrees. A gap is a point `[x, NaN]`, which `egui_plot` draws as a break.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AxisSeries {
    pub path: Vec<[f64; 2]>,
    pub setpoint: Vec<[f64; 2]>,
    pub measured: Vec<[f64; 2]>,
    /// Measured minus path, where both exist.
    pub error: Vec<[f64; 2]>,
}

impl AxisSeries {
    fn with_capacity(n: usize) -> Self {
        AxisSeries {
            path: Vec::with_capacity(n),
            setpoint: Vec::with_capacity(n),
            measured: Vec::with_capacity(n),
            error: Vec::with_capacity(n),
        }
    }

    /// Adds one sample's values; `None` breaks the line.
    fn push(&mut self, x: f64, path: Option<f64>, setpoint: Option<f64>, measured: Option<f64>) {
        push(&mut self.path, x, path);
        push(&mut self.setpoint, x, setpoint);
        push(&mut self.measured, x, measured);
        push(&mut self.error, x, measured.zip(path).map(|(m, p)| m - p));
    }
}

/// Adds `[x, y]`, or for no value a break, once, after a point.
fn push(series: &mut Vec<[f64; 2]>, x: f64, y: Option<f64>) {
    match y {
        Some(y) => series.push([x, y]),
        None => {
            if series.last().is_some_and(|last| !last[1].is_nan()) {
                series.push([x, f64::NAN]);
            }
        }
    }
}

/// Samples further apart than this (1 s) are not joined by a line.
const GAP_US: u64 = 1_000_000;

/// A stretch of telemetry time during which a path was followed: `since_us` up to, not
/// including, `until_us` (telescope time); open while `until_us` is `None`.
#[derive(Clone)]
pub(crate) struct PathSegment {
    pub path: Arc<dyn Path>,
    pub since_us: u64,
    pub until_us: Option<u64>,
}

impl PathSegment {
    fn covers(&self, t_us: u64) -> bool {
        t_us >= self.since_us && self.until_us.is_none_or(|until| t_us < until)
    }
}

impl std::fmt::Debug for PathSegment {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PathSegment")
            .field("since_us", &self.since_us)
            .field("until_us", &self.until_us)
            .finish_non_exhaustive()
    }
}

/// Drops the segments that ended at or before `oldest_us`, the oldest sample kept: they
/// have left the window.
pub(crate) fn trim_segments(segments: &mut Vec<PathSegment>, oldest_us: u64) {
    segments.retain(|segment| segment.until_us.is_none_or(|until| until > oldest_us));
}

/// Builds the series from the telemetry history. Each sample's path value comes from the
/// segment that covers it (oldest first), within the path's end; none between segments.
/// The path is plotted only with a time sync `estimate`, to map telescope time to UTC.
pub(crate) fn build_series(
    store: &TelemetryStore,
    estimate: Option<&TimeSyncEstimate>,
    segments: &[PathSegment],
) -> PlotSeries {
    let Some(newest_us) = store.latest().map(|t| t.telescope_time_us) else {
        return PlotSeries::default();
    };
    let n = store.len();
    let mut series = PlotSeries {
        az: AxisSeries::with_capacity(n),
        el: AxisSeries::with_capacity(n),
    };
    let mut previous_us = None;
    for sample in store.samples() {
        let t_us = sample.telescope_time_us;
        let x = -((newest_us - t_us) as f64) / 1e6;
        // A longer silence than that is a gap (a reconnect): the lines do not join over it.
        if previous_us.is_some_and(|previous| t_us - previous > GAP_US) {
            series.az.push(x, None, None, None);
            series.el.push(x, None, None, None);
        }
        previous_us = Some(t_us);
        let target = estimate.and_then(|estimate| {
            let segment = segments.iter().find(|segment| segment.covers(t_us))?;
            let utc = estimate.to_utc(t_us);
            let ended = segment.path.end().is_some_and(|end| utc > end);
            (!ended).then(|| segment.path.at(utc))
        });
        let axis = |series: &mut AxisSeries, state: Option<&AxisState>, path: Option<f64>| {
            series.push(
                x,
                path,
                state.and_then(|s| s.setpoint_deg).map(f64::from),
                state.map(|s| f64::from(s.angle_deg)),
            );
        };
        axis(&mut series.az, sample.az.as_ref(), target.map(|t| t.az_deg));
        axis(&mut series.el, sample.el.as_ref(), target.map(|t| t.el_deg));
    }
    series
}

#[cfg(test)]
mod tests {
    use super::*;
    use ground_core::tracker::path::{AxisTarget, Sweep};
    use starfinder_proto::Telemetry;
    use std::time::{Duration, SystemTime};

    fn t0() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    /// Maps telescope time 0 to `t0()`.
    fn estimate() -> TimeSyncEstimate {
        TimeSyncEstimate {
            telescope_us: 0,
            utc: t0(),
            rtt: Duration::from_millis(1),
        }
    }

    fn sample(time_us: u64, angle: (f32, f32), setpoint: Option<(f32, f32)>) -> Telemetry {
        let axis = |angle: f32, setpoint: Option<f32>| AxisState {
            angle_deg: angle,
            setpoint_deg: setpoint,
            ..Default::default()
        };
        Telemetry {
            telescope_time_us: time_us,
            az: Some(axis(angle.0, setpoint.map(|s| s.0))),
            el: Some(axis(angle.1, setpoint.map(|s| s.1))),
            ..Default::default()
        }
    }

    /// 10 Hz samples at 0.0, 0.1, … s, az = el / 2 = the index.
    fn store(n: u64, setpoint: impl Fn(u64) -> Option<(f32, f32)>) -> TelemetryStore {
        let mut store = TelemetryStore::new(Duration::from_secs(120));
        for i in 0..n {
            let angle = (i as f32, 2.0 * i as f32);
            store.push(sample(i * 100_000, angle, setpoint(i)));
        }
        store
    }

    fn xs(series: &[[f64; 2]]) -> Vec<f64> {
        series.iter().map(|p| p[0]).collect()
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn empty_store_gives_empty_series() {
        let store = TelemetryStore::new(Duration::from_secs(1));
        assert_eq!(build_series(&store, None, &[]), PlotSeries::default());
    }

    #[test]
    fn x_ends_at_zero_and_steps_a_tenth_at_10_hz() {
        let store = store(5, |i| Some((i as f32 + 0.5, 0.0)));
        let series = build_series(&store, None, &[]);
        let x = xs(&series.az.setpoint);
        assert_eq!(x.len(), 5);
        assert!(close(*x.last().unwrap(), 0.0));
        for pair in x.windows(2) {
            assert!(close(pair[1] - pair[0], 0.1), "{x:?}");
        }
        assert!(close(series.az.setpoint[4][1], 4.5));
        assert!(close(series.el.measured[4][1], 8.0));
        assert_eq!(xs(&series.az.measured), x);
        // No path without a path.
        assert!(series.az.path.is_empty() && series.az.error.is_empty());
    }

    #[test]
    fn gap_over_one_second_breaks_the_line() {
        let mut store = TelemetryStore::new(Duration::from_secs(120));
        // 10 Hz, then nothing for 2 s (a reconnect), then 10 Hz again.
        for t_ms in [0, 100, 200, 2_300, 2_400] {
            store.push(sample(t_ms * 1000, (t_ms as f32, 0.0), None));
        }
        let series = build_series(&store, None, &[]);
        for line in [&series.az.measured, &series.el.measured] {
            let breaks: Vec<usize> = line
                .iter()
                .enumerate()
                .filter(|(_, p)| p[1].is_nan())
                .map(|(i, _)| i)
                .collect();
            assert_eq!(breaks, vec![3], "{line:?}");
        }
        // Gaps of exactly one second and less stay joined.
        let mut store = TelemetryStore::new(Duration::from_secs(120));
        for t_ms in [0, 1_000, 1_900] {
            store.push(sample(t_ms * 1000, (0.0, 0.0), None));
        }
        let series = build_series(&store, None, &[]);
        assert!(series.az.measured.iter().all(|p| !p[1].is_nan()));
    }

    #[test]
    fn a_sample_without_setpoint_breaks_the_setpoint_line() {
        let store = store(5, |i| (i != 2).then_some((1.0, 2.0)));
        let series = build_series(&store, None, &[]);
        let setpoint = &series.az.setpoint;
        let gap_x = -0.2;
        // No setpoint value at the gap, but a break there.
        assert!(
            !setpoint
                .iter()
                .any(|p| close(p[0], gap_x) && !p[1].is_nan())
        );
        assert_eq!(setpoint.iter().filter(|p| p[1].is_nan()).count(), 1);
        assert!(setpoint[2][1].is_nan() && close(setpoint[2][0], gap_x));
        assert_eq!(setpoint.len(), 5);
        // Measured keeps going.
        assert!(series.az.measured.iter().all(|p| !p[1].is_nan()));
    }

    fn sweep() -> Sweep {
        // At telescope time 0 the path is at az 100, el 50; +1 °/s on az.
        Sweep {
            start_utc: t0(),
            start: AxisTarget {
                az_deg: 100.0,
                el_deg: 50.0,
            },
            az_rate_dps: 1.0,
            el_rate_dps: 0.0,
            end: None,
        }
    }

    fn segment(path: impl Path, since_us: u64, until_us: Option<u64>) -> PathSegment {
        PathSegment {
            path: Arc::new(path),
            since_us,
            until_us,
        }
    }

    fn open(path: impl Path, since_us: u64) -> PathSegment {
        segment(path, since_us, None)
    }

    #[test]
    fn each_sample_follows_the_segment_that_covers_it() {
        let store = store(10, |_| None);
        let estimate = estimate();
        let nudged = Sweep {
            start: AxisTarget {
                az_deg: 100.5,
                el_deg: 50.0,
            },
            ..sweep()
        };
        let segments = [
            segment(sweep(), 200_000, Some(500_000)),
            open(nudged, 500_000),
        ];
        let series = build_series(&store, Some(&estimate), &segments);
        let path = &series.az.path;
        // Samples 2–4 on the first segment, 5–9 on the second: no break at the seam.
        assert_eq!(path.len(), 8);
        assert!(path.iter().all(|p| !p[1].is_nan()));
        assert!(close(path[2][1], 100.4));
        assert!(close(path[3][1], 101.0));
        assert!(close(path[7][1], 101.4));
        assert!(close(series.az.error[3][1], 5.0 - 101.0));
    }

    #[test]
    fn segments_that_left_the_window_are_dropped() {
        let mut segments = vec![
            segment(sweep(), 0, Some(100)),
            segment(sweep(), 100, Some(250)),
            segment(sweep(), 300, None),
        ];
        trim_segments(&mut segments, 100);
        assert_eq!(segments.len(), 2);
        trim_segments(&mut segments, 250);
        assert_eq!(segments.len(), 1);
        assert_eq!(segments[0].since_us, 300);
        trim_segments(&mut segments, u64::MAX);
        assert_eq!(segments.len(), 1, "an open segment stays");
    }

    #[test]
    fn no_path_between_segments() {
        let store = store(10, |_| None);
        let estimate = estimate();
        let segments = [
            segment(sweep(), 0, Some(300_000)),
            segment(sweep(), 600_000, Some(800_000)),
        ];
        let series = build_series(&store, Some(&estimate), &segments);
        let path = &series.az.path;
        // 0–2, a break at 3, 6–7, a break at 8.
        let ys: Vec<bool> = path.iter().map(|p| p[1].is_nan()).collect();
        assert_eq!(ys, [false, false, false, true, false, false, true]);
        assert!(close(path[3][0], 0.3 - 0.9));
        assert!(close(path[4][1], 100.6));
        assert_eq!(series.az.error.len(), 7);
    }

    #[test]
    fn path_points_only_from_path_since() {
        let store = store(10, |_| None);
        let estimate = estimate();
        let sweep = sweep();
        let series = build_series(&store, Some(&estimate), &[open(sweep, 500_000)]);
        let path = &series.az.path;
        assert_eq!(path.len(), 5);
        // Sample 5 (0.5 s) is the first: x = 0.5 − 0.9.
        assert!(close(path[0][0], -0.4));
        assert!(close(path[0][1], 100.5));
        assert!(close(series.el.path[0][1], 50.0));
        // Without a time sync estimate there is no path.
        let series = build_series(&store, None, &[open(sweep, 0)]);
        assert!(series.az.path.is_empty());
    }

    #[test]
    fn path_stops_at_its_end() {
        let store = store(10, |_| None);
        let estimate = estimate();
        let sweep = Sweep {
            end: Some(t0() + Duration::from_millis(300)),
            ..sweep()
        };
        let series = build_series(&store, Some(&estimate), &[open(sweep, 0)]);
        // 0.0 to 0.3 s, then one break.
        assert_eq!(series.az.path.len(), 5);
        assert!(series.az.path[4][1].is_nan());
    }

    #[test]
    fn error_is_measured_minus_path_where_both_exist() {
        let store = store(10, |_| None);
        let estimate = estimate();
        let sweep = sweep();
        let series = build_series(&store, Some(&estimate), &[open(sweep, 500_000)]);
        let error = &series.az.error;
        assert_eq!(error.len(), 5);
        // Sample 7: measured az 7, path 100.7.
        assert!(close(error[2][0], -0.2));
        assert!(close(error[2][1], 7.0 - 100.7));
        assert!(close(series.el.error[2][1], 14.0 - 50.0));
    }
}
