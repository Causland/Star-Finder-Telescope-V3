//! Paths the tracker can follow: where the telescope should point at a UTC time.

use std::time::SystemTime;

/// Axis angles in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisTarget {
    pub az_deg: f64,
    pub el_deg: f64,
}

pub trait Path: Send + Sync + 'static {
    /// Where to point at `utc`.
    fn at(&self, utc: SystemTime) -> AxisTarget;
    /// When the path ends; `None` for a path that never does.
    fn end(&self) -> Option<SystemTime>;
}

/// Constant rates from a start position, linear in time (also before `start_utc`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sweep {
    pub start_utc: SystemTime,
    pub start: AxisTarget,
    pub az_rate_dps: f64,
    pub el_rate_dps: f64,
    pub end: Option<SystemTime>,
}

impl Path for Sweep {
    fn at(&self, utc: SystemTime) -> AxisTarget {
        let dt = match utc.duration_since(self.start_utc) {
            Ok(ahead) => ahead.as_secs_f64(),
            Err(behind) => -behind.duration().as_secs_f64(),
        };
        AxisTarget {
            az_deg: self.start.az_deg + self.az_rate_dps * dt,
            el_deg: self.start.el_deg + self.el_rate_dps * dt,
        }
    }

    fn end(&self) -> Option<SystemTime> {
        self.end
    }
}

/// Holds one target and ends at `at`; the shaper's caps shape the slew to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub target: AxisTarget,
    pub at: SystemTime,
}

impl Path for Point {
    fn at(&self, _utc: SystemTime) -> AxisTarget {
        self.target
    }

    fn end(&self) -> Option<SystemTime> {
        Some(self.at)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn t0() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    #[test]
    fn sweep_is_linear_in_time() {
        let sweep = Sweep {
            start_utc: t0(),
            start: AxisTarget {
                az_deg: 10.0,
                el_deg: 20.0,
            },
            az_rate_dps: 2.0,
            el_rate_dps: -1.0,
            end: None,
        };
        let later = sweep.at(t0() + Duration::from_secs(5));
        assert!((later.az_deg - 20.0).abs() < 1e-9);
        assert!((later.el_deg - 15.0).abs() < 1e-9);
        let earlier = sweep.at(t0() - Duration::from_secs(2));
        assert!((earlier.az_deg - 6.0).abs() < 1e-9);
        assert!((earlier.el_deg - 22.0).abs() < 1e-9);
        assert_eq!(sweep.end(), None);
    }

    #[test]
    fn point_holds_its_target() {
        let target = AxisTarget {
            az_deg: 45.0,
            el_deg: 30.0,
        };
        let point = Point {
            target,
            at: t0() + Duration::from_secs(3),
        };
        assert_eq!(point.at(t0()), target);
        assert_eq!(point.at(t0() + Duration::from_secs(100)), target);
        assert_eq!(point.end(), Some(t0() + Duration::from_secs(3)));
    }
}
