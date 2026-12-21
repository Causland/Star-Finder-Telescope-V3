//! Rolling history of telemetry samples, trimmed to a time window.

use starfinder_proto::Telemetry;
use std::collections::VecDeque;
use std::time::Duration;

/// A sample this far behind the newest one (or more) means the telescope rebooted.
const REBOOT_GAP_US: u64 = 1_000_000;

/// Telemetry samples ordered by telescope time, covering at most `window` up to the newest sample.
#[derive(Debug)]
pub struct TelemetryStore {
    window_us: u64,
    samples: VecDeque<Telemetry>,
}

impl TelemetryStore {
    pub fn new(window: Duration) -> Self {
        Self {
            window_us: u64::try_from(window.as_micros()).unwrap_or(u64::MAX),
            samples: VecDeque::new(),
        }
    }

    /// Adds a sample. Duplicates and slightly reordered samples are ignored; a sample more than
    /// 1 s older than the newest means the telescope rebooted, so the history restarts from it.
    pub fn push(&mut self, sample: Telemetry) {
        let now = sample.telescope_time_us;
        if let Some(latest) = self.samples.back().map(|s| s.telescope_time_us)
            && now <= latest
        {
            if latest - now <= REBOOT_GAP_US {
                return;
            }
            self.samples.clear();
        }
        self.samples.push_back(sample);
        while self
            .samples
            .front()
            .is_some_and(|s| now - s.telescope_time_us > self.window_us)
        {
            self.samples.pop_front();
        }
    }

    /// Samples, oldest first.
    pub fn samples(&self) -> impl Iterator<Item = &Telemetry> {
        self.samples.iter()
    }

    pub fn latest(&self) -> Option<&Telemetry> {
        self.samples.back()
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    pub fn clear(&mut self) {
        self.samples.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use starfinder_proto::Telemetry;
    use std::time::Duration;

    fn at(seconds: f64) -> Telemetry {
        Telemetry {
            telescope_time_us: (seconds * 1e6) as u64,
            ..Default::default()
        }
    }

    fn times(store: &TelemetryStore) -> Vec<u64> {
        store.samples().map(|s| s.telescope_time_us).collect()
    }

    #[test]
    fn keeps_samples_in_order() {
        let mut store = TelemetryStore::new(Duration::from_secs(60));
        for t in [1.0, 2.0, 3.0] {
            store.push(at(t));
        }
        assert_eq!(times(&store), [1_000_000, 2_000_000, 3_000_000]);
        assert_eq!(store.latest().unwrap().telescope_time_us, 3_000_000);
    }

    #[test]
    fn drops_samples_older_than_the_window() {
        let mut store = TelemetryStore::new(Duration::from_secs(10));
        for t in [0.0, 5.0, 15.0] {
            store.push(at(t));
        }
        assert_eq!(times(&store), [5_000_000, 15_000_000]);
    }

    #[test]
    fn duplicate_or_older_sample_is_ignored() {
        let mut store = TelemetryStore::new(Duration::from_secs(60));
        store.push(at(2.0));
        store.push(at(2.0));
        store.push(at(1.5));
        assert_eq!(store.len(), 1);
    }

    #[test]
    fn time_going_backwards_clears_the_store() {
        let mut store = TelemetryStore::new(Duration::from_secs(600));
        store.push(at(100.0));
        store.push(at(101.0));
        store.push(at(3.0));
        assert_eq!(times(&store), [3_000_000]);
    }
}
