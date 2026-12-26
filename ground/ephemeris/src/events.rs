//! Event search: when a target sinks below or climbs above an elevation.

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
    first(from, within, &|t| {
        eph.apparent(target, t, observer).el_deg < el_deg
    })
}

/// First instant ≥ `from` at which the **apparent** (refracted) elevation of
/// `target` is above `el_deg`, to within a second (the result is never earlier
/// than the true crossing). `Some(from)` if it is already above; `None` if it
/// stays at or below `el_deg` until `from + within`. Searches as [`next_below`]
/// does; a stay above `el_deg` shorter than a step can be missed.
///
/// # Panics
/// If `from + within` overflows [`SystemTime`].
pub fn next_above(
    eph: &dyn Ephemeris,
    target: Target,
    observer: &Observer,
    from: SystemTime,
    within: Duration,
    el_deg: f64,
) -> Option<SystemTime> {
    first(from, within, &|t| {
        eph.apparent(target, t, observer).el_deg > el_deg
    })
}

/// First instant in `[from, from + within]` at which `holds`, by coarse steps and bisection.
fn first(
    from: SystemTime,
    within: Duration,
    holds: &dyn Fn(SystemTime) -> bool,
) -> Option<SystemTime> {
    if holds(from) {
        return Some(from);
    }
    let end = from + within;
    let mut lo = from;
    while lo < end {
        let hi = (lo + STEP).min(end);
        if holds(hi) {
            return Some(bisect(holds, lo, hi));
        }
        lo = hi;
    }
    None
}

/// Narrows `(lo, hi]` with `!holds(lo)` and `holds(hi)`; returns the final `hi`.
fn bisect(
    holds: &dyn Fn(SystemTime) -> bool,
    mut lo: SystemTime,
    mut hi: SystemTime,
) -> SystemTime {
    while hi.duration_since(lo).unwrap_or_default() > RESOLUTION {
        let mid = lo + hi.duration_since(lo).unwrap_or_default() / 2;
        if holds(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}
