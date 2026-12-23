//! Maps the telescope clock (microseconds since boot) to UTC from request/response
//! exchanges, using the sample with the smallest round-trip time.

use std::collections::VecDeque;
use std::time::{Duration, Instant, SystemTime};

/// Number of recent samples the estimator chooses from.
pub const DEFAULT_WINDOW: usize = 16;

/// One request/response exchange: the telescope stamped its response at about the
/// midpoint, so `telescope_us` corresponds to `utc_mid` within ±RTT/2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub sent: Instant,
    pub received: Instant,
    pub utc_mid: SystemTime,
    pub telescope_us: u64,
}

impl Sample {
    pub fn rtt(&self) -> Duration {
        self.received.saturating_duration_since(self.sent)
    }
}

/// The mapping in use: `telescope_us` corresponds to `utc`, with uncertainty ±`rtt`/2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimeSyncEstimate {
    pub telescope_us: u64,
    pub utc: SystemTime,
    pub rtt: Duration,
}

impl TimeSyncEstimate {
    /// UTC of a telescope clock reading.
    pub fn to_utc(&self, telescope_us: u64) -> SystemTime {
        if telescope_us >= self.telescope_us {
            self.utc + Duration::from_micros(telescope_us - self.telescope_us)
        } else {
            self.utc - Duration::from_micros(self.telescope_us - telescope_us)
        }
    }

    /// Telescope clock reading at a UTC time; times before the telescope booted give 0.
    pub fn to_telescope_us(&self, utc: SystemTime) -> u64 {
        match utc.duration_since(self.utc) {
            Ok(ahead) => self.telescope_us.saturating_add(micros(ahead)),
            Err(behind) => self.telescope_us.saturating_sub(micros(behind.duration())),
        }
    }
}

/// Whole microseconds, saturating.
pub(crate) fn micros(duration: Duration) -> u64 {
    u64::try_from(duration.as_micros()).unwrap_or(u64::MAX)
}

/// A telescope clock this far short of the laptop's advance is a reboot, not drift.
pub const REBOOT_TOLERANCE: Duration = Duration::from_secs(2);

/// Whether the telescope rebooted between two samples (the last before a link drop and the
/// first after): its clock advanced less than the laptop's by more than `REBOOT_TOLERANCE`.
/// A boot clock that is already higher than before the drop is caught this way too.
///
/// The laptop's advance is measured on its monotonic clock (the samples' round-trip
/// midpoints), not on UTC: a laptop clock stepped during the drop is no reboot.
pub fn rebooted_across(before: &Sample, after: &Sample) -> bool {
    let telescope = i128::from(after.telescope_us) - i128::from(before.telescope_us);
    let before_mid = before.sent + before.rtt() / 2;
    let after_mid = after.sent + after.rtt() / 2;
    let laptop = match after_mid.checked_duration_since(before_mid) {
        Some(ahead) => i128::from(micros(ahead)),
        None => -i128::from(micros(before_mid.duration_since(after_mid))),
    };
    telescope < laptop - i128::from(micros(REBOOT_TOLERANCE))
}

/// Keeps the last `window` samples and estimates from the one with the smallest RTT.
#[derive(Clone, Debug)]
pub struct TimeSync {
    window: usize,
    samples: VecDeque<Sample>,
    resets: u32,
}

impl TimeSync {
    pub fn new(window: usize) -> Self {
        let window = window.max(1);
        TimeSync {
            window,
            samples: VecDeque::with_capacity(window),
            resets: 0,
        }
    }

    /// Adds a sample. A telescope clock lower than the last sample's means the telescope
    /// rebooted: the window is cleared first and this returns true.
    pub fn record(&mut self, sample: Sample) -> bool {
        let reset = self
            .samples
            .back()
            .is_some_and(|last| sample.telescope_us < last.telescope_us);
        if reset {
            self.samples.clear();
            self.resets = self.resets.saturating_add(1);
        }
        if self.samples.len() == self.window {
            self.samples.pop_front();
        }
        self.samples.push_back(sample);
        reset
    }

    /// The telescope rebooted but its clock did not go backwards, so `record` did not see
    /// it: forgets every sample before `sample` and counts a reset.
    pub fn restart(&mut self, sample: Sample) {
        self.samples.clear();
        self.samples.push_back(sample);
        self.resets = self.resets.saturating_add(1);
    }

    pub fn estimate(&self) -> Option<TimeSyncEstimate> {
        self.samples
            .iter()
            .min_by_key(|sample| sample.rtt())
            .map(|best| TimeSyncEstimate {
                telescope_us: best.telescope_us,
                utc: best.utc_mid,
                rtt: best.rtt(),
            })
    }

    /// How many times a backwards telescope clock cleared the window.
    pub fn resets(&self) -> u32 {
        self.resets
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Clock {
        instant: Instant,
        utc: SystemTime,
    }

    impl Clock {
        fn new() -> Self {
            Clock {
                instant: Instant::now(),
                utc: SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000),
            }
        }

        /// A sample sent `at_ms` after the base, answered `rtt_ms` later, stamped
        /// `telescope_us` by the telescope.
        fn sample(&self, at_ms: u64, rtt_ms: u64, telescope_us: u64) -> Sample {
            let sent = self.instant + Duration::from_millis(at_ms);
            let rtt = Duration::from_millis(rtt_ms);
            Sample {
                sent,
                received: sent + rtt,
                utc_mid: self.utc + Duration::from_millis(at_ms) + rtt / 2,
                telescope_us,
            }
        }
    }

    #[test]
    fn no_samples_no_estimate() {
        assert_eq!(TimeSync::new(DEFAULT_WINDOW).estimate(), None);
    }

    #[test]
    fn uses_the_sample_with_the_smallest_rtt() {
        let clock = Clock::new();
        let mut sync = TimeSync::new(DEFAULT_WINDOW);
        sync.record(clock.sample(0, 10, 1_000));
        sync.record(clock.sample(100, 2, 101_000));
        sync.record(clock.sample(200, 6, 201_000));
        let estimate = sync.estimate().unwrap();
        assert_eq!(estimate.rtt, Duration::from_millis(2));
        assert_eq!(estimate.telescope_us, 101_000);
        assert_eq!(estimate.utc, clock.utc + Duration::from_millis(101));
    }

    #[test]
    fn converts_both_ways() {
        let t = SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000);
        let estimate = TimeSyncEstimate {
            telescope_us: 1_000_000,
            utc: t,
            rtt: Duration::from_millis(1),
        };
        assert_eq!(estimate.to_utc(1_500_000), t + Duration::from_millis(500));
        assert_eq!(estimate.to_utc(800_000), t - Duration::from_millis(200));
        assert_eq!(
            estimate.to_telescope_us(t - Duration::from_millis(200)),
            800_000
        );
        assert_eq!(
            estimate.to_telescope_us(t + Duration::from_secs(2)),
            3_000_000
        );
        assert_eq!(estimate.to_telescope_us(t - Duration::from_secs(5)), 0);
    }

    #[test]
    fn window_drops_oldest() {
        let clock = Clock::new();
        let mut sync = TimeSync::new(2);
        sync.record(clock.sample(0, 1, 1_000));
        sync.record(clock.sample(100, 8, 101_000));
        sync.record(clock.sample(200, 5, 201_000));
        let estimate = sync.estimate().unwrap();
        assert_eq!(estimate.rtt, Duration::from_millis(5));
        assert_eq!(estimate.telescope_us, 201_000);
    }

    #[test]
    fn backwards_clock_resets_the_window() {
        let clock = Clock::new();
        let mut sync = TimeSync::new(DEFAULT_WINDOW);
        assert!(!sync.record(clock.sample(0, 1, 5_000_000)));
        assert!(sync.record(clock.sample(100, 9, 1_000)));
        assert_eq!(sync.resets(), 1);
        let estimate = sync.estimate().unwrap();
        assert_eq!(estimate.telescope_us, 1_000);
        assert_eq!(estimate.rtt, Duration::from_millis(9));
    }

    #[test]
    fn reboot_rule() {
        let clock = Clock::new();
        // The laptop advances 30 s between the samples.
        let before = clock.sample(0, 0, 10_000_000);
        let after = |t1_us: u64| clock.sample(30_000, 0, t1_us);
        // Clock higher than before the drop, yet far short of the laptop's advance.
        assert!(rebooted_across(&before, &after(25_000_000)));
        assert!(!rebooted_across(&before, &after(40_000_000)));
        assert!(!rebooted_across(&before, &after(38_500_000)));
        assert!(rebooted_across(&before, &after(37_900_000)));
        assert!(rebooted_across(&before, &after(1_000)));
    }

    #[test]
    fn laptop_clock_step_during_a_drop_is_no_reboot() {
        let clock = Clock::new();
        let before = clock.sample(0, 0, 10_000_000);
        // 30 s pass and the telescope clock advances with them, but the laptop's UTC is
        // stepped 10 s forward meanwhile (a time sync on another network, say).
        let mut after = clock.sample(30_000, 0, 40_000_000);
        after.utc_mid += Duration::from_secs(10);
        assert!(!rebooted_across(&before, &after));
    }

    #[test]
    fn sample_rtt_is_received_minus_sent() {
        let clock = Clock::new();
        assert_eq!(clock.sample(0, 7, 0).rtt(), Duration::from_millis(7));
    }
}
