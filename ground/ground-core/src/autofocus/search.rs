//! Which focus angles to measure, and where between them the sharpest is.

use crate::focus::FocusLimit;
use std::collections::VecDeque;
use std::ops::RangeInclusive;

/// What to do next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Measure at `deg`; with `run_up`, go to `RUN_UP_DEG` below it first.
    Measure { deg: f64, run_up: bool },
    /// The sharpest focus, and the highest sharpness measured.
    Done { deg: f64, sharpness: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum SearchError {
    #[error("nothing bright enough in the picture")]
    NoTarget,
    #[error("no focus angle was clearly sharper than the others")]
    NoPeak,
    #[error("the picture is sharpest at the {} end of the focus travel", end_name(*.0))]
    AtLimit(FocusLimit),
}

fn end_name(end: FocusLimit) -> &'static str {
    match end {
        FocusLimit::Low => "inner",
        FocusLimit::High => "outer",
    }
}

/// Every pass starts this far below its first angle, so play in the knob is taken up the same
/// way for every measurement.
pub const RUN_UP_DEG: f64 = 15.0;
/// Between the angles of the first passes.
const COARSE_STEP_DEG: f64 = 12.0;
/// How many coarse steps the first pass covers either side of the start, and a later pass adds.
const COARSE_STEPS: i32 = 5;
/// How far from the start to look at most, either side.
const MAX_REACH_DEG: f64 = 240.0;
/// Between the angles of the last pass, around the sharpest coarse one.
const FINE_STEP_DEG: f64 = 5.0;
const FINE_STEPS: i32 = 2;
/// A reading below this part of the highest is on a flank of the peak.
const FLANK_PART: f64 = 0.75;
/// Readings needed on each flank, so that one bad reading does not make a peak.
const FLANK_READINGS: usize = 2;
/// The peak is in the middle between its flanks at these parts of its height.
const MIDDLE_PARTS: [f64; 4] = [0.5, 0.6, 0.7, 0.8];
/// Readings that must show the target before a peak is believed.
const MIN_LIT_READINGS: usize = 3;

#[derive(Clone, Copy, Debug)]
struct Reading {
    deg: f64,
    /// 0 when the target did not show.
    sharpness: f64,
}

/// Looks for the peak around the start, further out while it is not between two flanks, and
/// then closely around the sharpest reading. It knows nothing of the shape of the peak but that
/// both flanks fall alike.
pub struct Search {
    start_deg: f64,
    /// The angles still to measure in this pass, going up.
    pass: VecDeque<Step>,
    /// The angles covered so far.
    covered: (f64, f64),
    /// Where the travel was found to end.
    low_end: Option<f64>,
    high_end: Option<f64>,
    fine: bool,
    readings: Vec<Reading>,
}

impl Search {
    pub fn new(start_deg: f64) -> Search {
        let half = f64::from(COARSE_STEPS) * COARSE_STEP_DEG;
        let covered = (start_deg - half, start_deg + half);
        let mut search = Search {
            start_deg,
            pass: VecDeque::new(),
            covered,
            low_end: None,
            high_end: None,
            fine: false,
            readings: Vec::new(),
        };
        search.plan(
            start_deg,
            COARSE_STEP_DEG,
            -COARSE_STEPS..=COARSE_STEPS,
            true,
        );
        search
    }

    /// The next step. After `Measure` at least one `record` or `limit` must follow.
    pub fn next_step(&mut self) -> Result<Step, SearchError> {
        if self.pass.is_empty() {
            if self.fine {
                return self.finish();
            }
            self.plan_next_pass()?;
        }
        self.pass.pop_front().ok_or(SearchError::NoPeak)
    }

    /// Takes the sharpness measured at the focus angle `angle_deg`; `None` when nothing stood
    /// out in the picture.
    pub fn record(&mut self, angle_deg: f64, sharpness: Option<f64>) {
        self.readings.push(Reading {
            deg: angle_deg,
            sharpness: sharpness.unwrap_or(0.0),
        });
    }

    /// Takes that the last move ended at a limit switch: what lies behind it is left out.
    pub fn limit(&mut self, end: FocusLimit, angle_deg: f64) {
        match end {
            FocusLimit::Low => self.low_end = Some(angle_deg),
            FocusLimit::High => self.high_end = Some(angle_deg),
        }
        self.pass.retain(|step| match (step, end) {
            (Step::Measure { deg, .. }, FocusLimit::Low) => *deg > angle_deg,
            (Step::Measure { deg, .. }, FocusLimit::High) => *deg < angle_deg,
            (Step::Done { .. }, _) => true,
        });
    }

    /// The angle of the sharpest reading so far.
    pub fn best_deg(&self) -> Option<f64> {
        self.sharpest().map(|reading| reading.deg)
    }

    fn sharpest(&self) -> Option<Reading> {
        self.readings
            .iter()
            .copied()
            .filter(|reading| reading.sharpness > 0.0)
            .max_by(|a, b| a.sharpness.total_cmp(&b.sharpness))
    }

    /// Adds a pass over `centre + step × steps`, going up.
    fn plan(&mut self, centre: f64, step: f64, steps: RangeInclusive<i32>, run_up: bool) {
        let first = *steps.start();
        self.pass.extend(steps.map(|i| Step::Measure {
            deg: centre + step * f64::from(i),
            run_up: run_up && i == first,
        }));
    }

    /// Whether the readings on each side of `peak` have fallen off, below and above.
    fn flanks(&self, peak: Reading) -> (bool, bool) {
        let fallen = |on_side: &dyn Fn(f64) -> bool, end: Option<f64>| {
            let count = self
                .readings
                .iter()
                .filter(|r| on_side(r.deg) && r.sharpness < FLANK_PART * peak.sharpness)
                .count();
            // At the end of the travel there may be room for no more than one.
            count >= if end.is_some() { 1 } else { FLANK_READINGS }
        };
        (
            fallen(&|deg| deg < peak.deg, self.low_end),
            fallen(&|deg| deg > peak.deg, self.high_end),
        )
    }

    /// The close look once the peak is between two flanks, else further out on a side without.
    fn plan_next_pass(&mut self) -> Result<(), SearchError> {
        let peak = self.sharpest();
        let (below, above) = peak.map_or((false, false), |peak| self.flanks(peak));
        if let Some(peak) = peak
            && below
            && above
        {
            self.fine = true;
            self.plan(peak.deg, FINE_STEP_DEG, -FINE_STEPS..=FINE_STEPS, true);
            return Ok(());
        }
        let (low, high) = self.covered;
        let more = f64::from(COARSE_STEPS) * COARSE_STEP_DEG;
        if !above && self.high_end.is_none() && high + more <= self.start_deg + MAX_REACH_DEG {
            self.covered.1 = high + more;
            // The knob may have moved back since: the last pass can have been a low one.
            self.plan(high, COARSE_STEP_DEG, 1..=COARSE_STEPS, true);
            return Ok(());
        }
        if !below && self.low_end.is_none() && low - more >= self.start_deg - MAX_REACH_DEG {
            self.covered.0 = low - more;
            self.plan(low, COARSE_STEP_DEG, -COARSE_STEPS..=-1, true);
            return Ok(());
        }
        Err(match (peak, below, above) {
            (None, ..) => SearchError::NoTarget,
            (Some(_), true, false) if self.high_end.is_some() => {
                SearchError::AtLimit(FocusLimit::High)
            }
            (Some(_), false, true) if self.low_end.is_some() => {
                SearchError::AtLimit(FocusLimit::Low)
            }
            _ => SearchError::NoPeak,
        })
    }

    fn finish(&mut self) -> Result<Step, SearchError> {
        let lit = self.readings.iter().filter(|r| r.sharpness > 0.0).count();
        let peak = self
            .sharpest()
            .filter(|_| lit >= MIN_LIT_READINGS)
            .ok_or(SearchError::NoTarget)?;
        self.readings.sort_by(|a, b| a.deg.total_cmp(&b.deg));
        let top = self
            .readings
            .iter()
            .position(|r| r.deg == peak.deg)
            .ok_or(SearchError::NoPeak)?;
        let (below, above) = self.readings.split_at(top);
        let middles: Vec<f64> = MIDDLE_PARTS
            .iter()
            .filter_map(|part| {
                let height = part * peak.sharpness;
                let low = crossing(peak, below.iter().rev(), height)?;
                let high = crossing(peak, above.iter().skip(1), height)?;
                Some((low + high) / 2.0)
            })
            .collect();
        let deg = if middles.is_empty() {
            peak.deg
        } else {
            middles.iter().sum::<f64>() / middles.len() as f64
        };
        Ok(Step::Done {
            deg,
            sharpness: peak.sharpness,
        })
    }
}

/// Where the flank `readings`, going away from `peak`, first falls to `height`.
fn crossing<'a>(
    peak: Reading,
    readings: impl Iterator<Item = &'a Reading>,
    height: f64,
) -> Option<f64> {
    let mut last = peak;
    for reading in readings {
        if reading.sharpness <= height {
            let part = (last.sharpness - height) / (last.sharpness - reading.sharpness);
            return Some(last.deg + part * (reading.deg - last.deg));
        }
        last = *reading;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Focus travel with switches at its ends, and a sharpness for every angle.
    struct Bench<F> {
        curve: F,
        travel: (f64, f64),
        angle: f64,
        measured: Vec<f64>,
        /// Every angle was measured turning up.
        upward: bool,
    }

    impl<F: Fn(f64) -> Option<f64>> Bench<F> {
        fn new(curve: F) -> Self {
            Bench {
                curve,
                travel: (-190.0, 190.0),
                angle: 0.0,
                measured: Vec::new(),
                upward: true,
            }
        }

        /// Moves as the firmware does: ends up to 2° off, or at a switch.
        fn go_to(&mut self, deg: f64, search: &mut Search) {
            let error = 2.0 * (self.measured.len() as f64 * 2.4).sin();
            let to = deg + error;
            self.angle = to.clamp(self.travel.0, self.travel.1);
            if to < self.travel.0 {
                search.limit(FocusLimit::Low, self.angle);
            } else if to > self.travel.1 {
                search.limit(FocusLimit::High, self.angle);
            }
        }

        fn run(&mut self, start: f64) -> Result<f64, SearchError> {
            self.angle = start;
            let mut search = Search::new(start);
            for _ in 0..100 {
                match search.next_step()? {
                    Step::Done { deg, .. } => return Ok(deg),
                    Step::Measure { deg, run_up } => {
                        if run_up {
                            self.go_to(deg - RUN_UP_DEG, &mut search);
                        }
                        let from = self.angle;
                        self.go_to(deg, &mut search);
                        self.upward &= self.angle >= from - 4.0;
                        self.measured.push(self.angle);
                        search.record(self.angle, (self.curve)(self.angle));
                    }
                }
            }
            panic!("the search never ended: {:?}", self.measured);
        }
    }

    /// The sharpness of a disk (`power` 1) or a star (`power` 3) whose blur grows with the
    /// distance from `best`; half as sharp at about `half` degrees.
    fn peak(best: f64, half: f64, power: i32) -> impl Fn(f64) -> Option<f64> {
        move |deg| Some(1e-3 / (1.0 + ((deg - best) / half).powi(2)).sqrt().powi(power))
    }

    #[test]
    fn finds_the_peak_wherever_it_is() {
        for best in [0.0, 6.0, 40.0, -40.0, 58.0, -61.0, 150.0, -150.0] {
            for (half, power) in [(5.0, 1), (15.0, 1), (4.0, 3), (12.0, 3)] {
                let mut bench = Bench::new(peak(best, half, power));
                let found = bench.run(0.0).unwrap_or_else(|error| {
                    panic!("best {best}, half {half}: {error}: {:?}", bench.measured)
                });
                assert!(
                    (found - best).abs() < 2.0,
                    "best {best}, half {half}, power {power}: found {found}"
                );
                assert!(bench.upward, "measured turning down: {:?}", bench.measured);
            }
        }
    }

    #[test]
    fn a_target_lost_far_from_focus_is_still_found() {
        let curve = peak(100.0, 8.0, 3);
        let mut bench =
            Bench::new(move |deg: f64| curve(deg).filter(|_| (deg - 100.0).abs() < 45.0));
        assert!((bench.run(0.0).unwrap() - 100.0).abs() < 2.0);
    }

    #[test]
    fn small_changes_are_not_a_peak() {
        let mut bench = Bench::new(|deg: f64| Some(1e-3 * (1.0 + 0.1 * (deg * 1.7).sin())));
        assert_eq!(bench.run(0.0), Err(SearchError::NoPeak));
        assert!(bench.measured.iter().all(|deg| deg.abs() <= 190.0));
    }

    #[test]
    fn nothing_in_the_picture_is_no_target() {
        assert_eq!(Bench::new(|_| None).run(0.0), Err(SearchError::NoTarget));
        // Something that crosses the picture once, a satellite say, is not one either.
        let calls = std::cell::Cell::new(0);
        let mut bench = Bench::new(|_| {
            calls.set(calls.get() + 1);
            (calls.get() == 7).then_some(1e-3)
        });
        assert_eq!(bench.run(0.0), Err(SearchError::NoTarget));
    }

    #[test]
    fn a_peak_beyond_the_travel_is_reported_at_its_end() {
        for (best, end) in [(230.0, FocusLimit::High), (-230.0, FocusLimit::Low)] {
            let mut bench = Bench::new(peak(best, 40.0, 1));
            assert_eq!(bench.run(0.0), Err(SearchError::AtLimit(end)));
        }
    }

    #[test]
    fn starting_at_a_limit_works() {
        for start in [-190.0, 190.0] {
            let mut bench = Bench::new(peak(start * 0.8, 10.0, 1));
            let found = bench.run(start).unwrap();
            assert!((found - start * 0.8).abs() < 2.0, "{start}: {found}");
        }
    }

    #[test]
    fn without_switches_the_search_still_ends() {
        let mut bench = Bench::new(|_| Some(1e-3));
        bench.travel = (-1e6, 1e6);
        assert_eq!(bench.run(500.0), Err(SearchError::NoPeak));
        assert!(
            bench
                .measured
                .iter()
                .all(|deg| (deg - 500.0).abs() <= MAX_REACH_DEG + 3.0)
        );
    }

    #[test]
    fn the_best_so_far_is_the_sharpest_measured() {
        let mut search = Search::new(0.0);
        assert_eq!(search.best_deg(), None);
        search.record(1.0, None);
        assert_eq!(search.best_deg(), None);
        search.record(2.0, Some(1.0));
        search.record(3.0, Some(3.0));
        search.record(4.0, Some(2.0));
        assert_eq!(search.best_deg(), Some(3.0));
    }
}
