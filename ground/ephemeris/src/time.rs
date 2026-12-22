//! Time scales: Julian day, ΔT (TT − UT) and Greenwich mean sidereal time.
//!
//! UTC is treated as UT1 (error < 0.9 s while leap seconds last, about
//! 0.2 arcmin (13″) of Earth rotation at worst, which the pointing slice
//! tolerates); TT = UT + ΔT.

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
/// Before 2005: Espenak & Meeus polynomials (NASA "Five Millennium Canon").
/// 2005–2025: a cubic fitted to the IERS values; 2025–2150: a quadratic
/// fitted to the Stephenson, Morrison & Hohenkerk (2016) prediction that
/// Skyfield uses (both fits within 0.3 s of Skyfield's ΔT). After 2150 a
/// linear bridge joins the long-term parabola `-20 + 32 u²`,
/// `u = (y − 1820)/100`, at 2250. Future values are predictions, good to a
/// few seconds over the coming decades and worse later; a second of ΔT moves
/// the Moon about 0.5″, far inside the pointing error budget.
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
    } else if (2005.0..2025.0).contains(&year) {
        let t = year - 2015.0;
        67.8299 + 0.369_958 * t - 0.009_271_9 * t * t - 0.001_640_7 * t * t * t
    } else if (2025.0..2150.0).contains(&year) {
        let t = year - 2025.0;
        69.0476 - 0.032_889 * t + 0.005_211_8 * t * t
    } else if (2150.0..2250.0).contains(&year) {
        let u = (year - 1820.0) / 100.0;
        -20.0 + 32.0 * u * u - 1.8211 * (2250.0 - year)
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
    fn delta_t_tracks_skyfield() {
        // Skyfield 1.55 (IERS, then Stephenson et al. 2016) ΔT on 1 January.
        for (y, want) in [
            (2000.0, 63.83),
            (2010.0, 66.07),
            (2025.0, 69.14),
            (2050.0, 71.44),
            (2075.0, 80.40),
            (2100.0, 95.93),
        ] {
            let got = delta_t_s(y);
            assert!((got - want).abs() < 0.5, "ΔT({y}) = {got}, want {want}");
        }
    }
    #[test]
    fn delta_t_is_continuous_across_segments() {
        for y in [1986.0, 2005.0, 2025.0, 2150.0, 2250.0] {
            let jump = (delta_t_s(y + 1e-9) - delta_t_s(y - 1e-9)).abs();
            assert!(jump < 1.0, "ΔT jumps {jump} s at {y}");
        }
    }
}
