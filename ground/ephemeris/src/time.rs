//! Time scales: Julian day, ΔT (TT − UT) and Greenwich mean sidereal time.
//!
//! UTC is treated as UT1 (error < 0.9 s, about 0.4 arcmin of Earth rotation
//! at worst, which the pointing slice tolerates); TT = UT + ΔT.

use std::time::{SystemTime, UNIX_EPOCH};

/// Julian day of J2000.0 (TT).
pub const J2000: f64 = 2_451_545.0;

/// Julian day (UT) of a wall-clock instant.
pub fn julian_day(utc: SystemTime) -> f64 {
    let secs = match utc.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs_f64(),
        Err(e) => -e.duration().as_secs_f64(),
    };
    2_440_587.5 + secs / 86_400.0
}

/// Decimal year for a Julian day (used only to evaluate ΔT).
pub fn decimal_year(jd: f64) -> f64 {
    2000.0 + (jd - J2000) / 365.25
}

/// ΔT = TT − UT in seconds for a decimal year.
///
/// Espenak & Meeus polynomial expressions (NASA "Five Millennium Canon"):
/// 1961–1986, 1986–2005, 2005–2050 and 2050–2150 use their own segments;
/// outside 1961–2150 the long-term parabola `-20 + 32 u²`, `u = (y − 1820)/100`
/// is used. Accurate to about a second over 2000–2100 once measured values
/// are folded in, far inside the pointing error budget.
pub fn delta_t_s(year: f64) -> f64 {
    if (1961.0..1986.0).contains(&year) {
        let t = year - 1975.0;
        45.45 + 1.067 * t - t * t / 260.0 - t * t * t / 718.0
    } else if (1986.0..2005.0).contains(&year) {
        let t = year - 2000.0;
        63.86
            + 0.3345 * t
            + t.powi(2) * -0.060374
            + t.powi(3) * 0.0017275
            + t.powi(4) * 0.000651814
            + t.powi(5) * 0.00002373599
    } else if (2005.0..2050.0).contains(&year) {
        let t = year - 2000.0;
        62.92 + 0.32217 * t + 0.005589 * t * t
    } else if (2050.0..2150.0).contains(&year) {
        let u = (year - 1820.0) / 100.0;
        -20.0 + 32.0 * u * u - 0.5628 * (2150.0 - year)
    } else {
        let u = (year - 1820.0) / 100.0;
        -20.0 + 32.0 * u * u
    }
}

/// Julian ephemeris day (TT) for a UT Julian day.
pub fn jde_from_jd_ut(jd_ut: f64) -> f64 {
    jd_ut + delta_t_s(decimal_year(jd_ut)) / 86_400.0
}

/// Greenwich mean sidereal time in degrees [0, 360) (Meeus eq. 12.4).
pub fn gmst_deg(jd_ut: f64) -> f64 {
    let t = (jd_ut - J2000) / 36_525.0;
    let g = 280.460_618_37 + 360.985_647_366_29 * (jd_ut - J2000) + 0.000_387_933 * t * t
        - t * t * t / 38_710_000.0;
    g.rem_euclid(360.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn gmst_meeus_example_12a() {
        assert!((gmst_deg(2446895.5) - 197.693195).abs() < 1e-5);
    }
    #[test]
    fn delta_t_2020_is_close() {
        assert!((delta_t_s(2020.0) - 69.4).abs() < 5.0);
    }
    #[test]
    fn julian_day_of_unix_epoch_and_j2000() {
        assert_eq!(julian_day(UNIX_EPOCH), 2_440_587.5);
        // 2000-01-01 12:00:00 UTC
        let j2000 = UNIX_EPOCH + Duration::from_secs(946_728_000);
        assert!((julian_day(j2000) - J2000).abs() < 1e-9);
    }
    #[test]
    fn delta_t_is_continuous_across_segments() {
        for y in [1986.0, 2005.0, 2050.0] {
            let jump = (delta_t_s(y + 1e-9) - delta_t_s(y - 1e-9)).abs();
            assert!(jump < 1.0, "ΔT jumps {jump} s at {y}");
        }
    }
}
