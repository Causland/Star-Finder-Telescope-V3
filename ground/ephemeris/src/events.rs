//! Event search: when a target sinks below an elevation.

use crate::{Ephemeris, Observer, Target};
use std::time::{Duration, SystemTime};

/// Coarse search step; a dip below `el_deg` shorter than this can be missed.
const STEP: Duration = Duration::from_secs(600);
/// Bisection stops when the bracket is this narrow.
const RESOLUTION: Duration = Duration::from_millis(500);

/// First instant ≥ `from` at which the **apparent** (refracted) elevation of
/// `target` is below `el_deg`, to within a second (the result is never earlier
/// than the true crossing). `Some(from)` if it is already below; `None` if it
/// stays at or above `el_deg` until `from + within`.
///
/// Steps 10 minutes at a time and bisects the first step that ends below.
/// Only the sign of `el − el_deg` is used, so the refraction step at −1° true
/// elevation does not upset the search.
///
/// # Panics
/// If `from + within` overflows [`SystemTime`].
pub fn next_below(
    eph: &dyn Ephemeris,
    target: Target,
    observer: &Observer,
    from: SystemTime,
    within: Duration,
    el_deg: f64,
) -> Option<SystemTime> {
    let below = |t: SystemTime| eph.apparent(target, t, observer).el_deg < el_deg;
    if below(from) {
        return Some(from);
    }
    let end = from + within;
    let mut lo = from;
    while lo < end {
        let hi = (lo + STEP).min(end);
        if below(hi) {
            return Some(bisect(&below, lo, hi));
        }
        lo = hi;
    }
    None
}

/// Narrows `(lo, hi]` with `!below(lo)` and `below(hi)`; returns the final `hi`.
fn bisect(
    below: &dyn Fn(SystemTime) -> bool,
    mut lo: SystemTime,
    mut hi: SystemTime,
) -> SystemTime {
    while hi.duration_since(lo).unwrap_or_default() > RESOLUTION {
        let mid = lo + hi.duration_since(lo).unwrap_or_default() / 2;
        if below(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}
