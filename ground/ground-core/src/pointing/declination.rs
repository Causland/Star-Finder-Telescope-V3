//! Magnetic declination from the World Magnetic Model 2025 (degree 12).

use std::sync::OnceLock;
use std::time::{SystemTime, UNIX_EPOCH};

/// Magnetic declination in degrees, east positive, from WMM2025.
///
/// `lat_deg` and `lon_deg` are geodetic (WGS84) and `alt_m` is the height above the
/// ellipsoid. The model is valid from 2025.0 to 2030.0; a time outside that range uses
/// the nearest end of it, and nothing is logged.
pub fn declination_deg(lat_deg: f64, lon_deg: f64, alt_m: f64, utc: SystemTime) -> f64 {
    declination_at_decimal_year(lat_deg, lon_deg, alt_m, decimal_year(utc))
}

const EPOCH: f64 = 2025.0;
const VALID_END: f64 = 2030.0;
const MAX_DEGREE: usize = 12;
/// WMM geomagnetic reference radius, km.
const REF_RADIUS_KM: f64 = 6371.2;
const WGS84_A_KM: f64 = 6378.137;
const WGS84_F: f64 = 1.0 / 298.257_223_563;

type Table = [[f64; MAX_DEGREE + 1]; MAX_DEGREE + 1];

/// Gauss coefficients and their secular variation, indexed `[n][m]`, in nT and nT/yr.
struct Coefficients {
    g: Table,
    h: Table,
    g_dot: Table,
    h_dot: Table,
}

fn coefficients() -> &'static Coefficients {
    static CELL: OnceLock<Coefficients> = OnceLock::new();
    CELL.get_or_init(|| parse_cof(include_str!("../../data/WMM2025.COF")))
}

fn parse_cof(text: &str) -> Coefficients {
    let mut c = Coefficients {
        g: Default::default(),
        h: Default::default(),
        g_dot: Default::default(),
        h_dot: Default::default(),
    };
    // The first line is the header; the file ends with a line of nines.
    for line in text.lines().skip(1) {
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() != 6 {
            continue;
        }
        let n: usize = f[0].parse().expect("WMM2025.COF degree");
        let m: usize = f[1].parse().expect("WMM2025.COF order");
        let v = |i: usize| f[i].parse::<f64>().expect("WMM2025.COF coefficient");
        c.g[n][m] = v(2);
        c.h[n][m] = v(3);
        c.g_dot[n][m] = v(4);
        c.h_dot[n][m] = v(5);
    }
    c
}

/// UTC to a decimal year: the calendar year plus the fraction of it elapsed.
fn decimal_year(utc: SystemTime) -> f64 {
    let secs = match utc.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs_f64(),
        Err(e) => -e.duration().as_secs_f64(),
    };
    let year = civil_year((secs / 86_400.0).floor() as i64);
    let start = days_to_new_year(year) as f64 * 86_400.0;
    let end = days_to_new_year(year + 1) as f64 * 86_400.0;
    year as f64 + (secs - start) / (end - start)
}

/// Gregorian year containing the day count since 1970-01-01.
fn civil_year(days: i64) -> i64 {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let month_from_march = (5 * doy + 2) / 153;
    let year = yoe + era * 400;
    // January and February belong to the year after the March-based one.
    if month_from_march >= 10 {
        year + 1
    } else {
        year
    }
}

/// Days from 1970-01-01 to January 1st of `year`.
fn days_to_new_year(year: i64) -> i64 {
    // March-based calendar: January 1st is day 306 of the previous year.
    let y = year - 1;
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400);
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + 306;
    era * 146_097 + doe - 719_468
}

/// Declination for a decimal year; years outside 2025.0..=2030.0 are clamped to it.
fn declination_at_decimal_year(lat_deg: f64, lon_deg: f64, alt_m: f64, year: f64) -> f64 {
    let c = coefficients();
    let dt = year.clamp(EPOCH, VALID_END) - EPOCH;

    // Geodetic to geocentric spherical coordinates (WGS84), distances in km.
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let h_km = alt_m / 1000.0;
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let (sin_lat, cos_lat) = lat.sin_cos();
    let rc = WGS84_A_KM / (1.0 - e2 * sin_lat * sin_lat).sqrt();
    let p = (rc + h_km) * cos_lat;
    let z = (rc * (1.0 - e2) + h_km) * sin_lat;
    let r = p.hypot(z);
    let lat_gc = (z / r).asin();

    // Colatitude; keep sin(theta) off zero so the east component stays finite at the poles.
    let theta = std::f64::consts::FRAC_PI_2 - lat_gc;
    let (sin_t, cos_t) = theta.sin_cos();
    let sin_t = sin_t.max(1e-12);

    // Legendre functions (Gauss-normalised) and their theta derivatives.
    let mut pnm: Table = Default::default();
    let mut dpnm: Table = Default::default();
    pnm[0][0] = 1.0;
    for n in 1..=MAX_DEGREE {
        for m in 0..=n {
            if n == m {
                pnm[n][n] = sin_t * pnm[n - 1][n - 1];
                dpnm[n][n] = sin_t * dpnm[n - 1][n - 1] + cos_t * pnm[n - 1][n - 1];
            } else if n == 1 {
                pnm[n][m] = cos_t * pnm[n - 1][m];
                dpnm[n][m] = cos_t * dpnm[n - 1][m] - sin_t * pnm[n - 1][m];
            } else {
                let (nf, mf) = (n as f64, m as f64);
                let k = ((nf - 1.0) * (nf - 1.0) - mf * mf) / ((2.0 * nf - 1.0) * (2.0 * nf - 3.0));
                let (p2, d2) = if n >= m + 2 {
                    (pnm[n - 2][m], dpnm[n - 2][m])
                } else {
                    (0.0, 0.0)
                };
                pnm[n][m] = cos_t * pnm[n - 1][m] - k * p2;
                dpnm[n][m] = cos_t * dpnm[n - 1][m] - sin_t * pnm[n - 1][m] - k * d2;
            }
        }
    }

    // Schmidt semi-normalisation factors for the functions above.
    let mut snorm: Table = Default::default();
    snorm[0][0] = 1.0;
    for n in 1..=MAX_DEGREE {
        snorm[n][0] = snorm[n - 1][0] * (2 * n - 1) as f64 / n as f64;
        for m in 1..=n {
            let two = if m == 1 { 2.0 } else { 1.0 };
            snorm[n][m] = snorm[n][m - 1] * ((n - m + 1) as f64 * two / (n + m) as f64).sqrt();
        }
    }

    // Field in the geocentric frame: north x, east y, down z.
    let (mut x, mut y, mut zc) = (0.0, 0.0, 0.0);
    let ratio = REF_RADIUS_KM / r;
    let mut rpow = ratio; // (a/r)^(n+1); the field needs (a/r)^(n+2)
    for n in 1..=MAX_DEGREE {
        rpow *= ratio;
        let rn = rpow * ratio;
        for m in 0..=n {
            let g = c.g[n][m] + dt * c.g_dot[n][m];
            let h = c.h[n][m] + dt * c.h_dot[n][m];
            let (sm, cm) = (m as f64 * lon).sin_cos();
            let gc = g * cm + h * sm;
            let gs = g * sm - h * cm;
            let (pv, dv) = (snorm[n][m] * pnm[n][m], snorm[n][m] * dpnm[n][m]);
            x += rn * gc * dv;
            y += rn * m as f64 * gs * pv / sin_t;
            zc -= rn * (n as f64 + 1.0) * gc * pv;
        }
    }

    // Rotate from geocentric to geodetic.
    let psi = lat_gc - lat;
    let x_geodetic = x * psi.cos() - zc * psi.sin();
    y.atan2(x_geodetic).to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    /// Official WMM2025 test values (NOAA NCEI, WMM2025_TEST_VALUES.txt):
    /// (decimal year, height km, geodetic lat deg, lon deg, declination deg).
    const OFFICIAL: [(f64, f64, f64, f64, f64); 12] = [
        (2025.0, 0.0, 80.0, 0.0, 1.28),
        (2025.0, 0.0, 0.0, 120.0, -0.16),
        (2025.0, 0.0, -80.0, 240.0, 68.78),
        (2025.0, 100.0, 80.0, 0.0, 0.85),
        (2025.0, 100.0, 0.0, 120.0, -0.15),
        (2025.0, 100.0, -80.0, 240.0, 68.21),
        (2027.5, 0.0, 80.0, 0.0, 2.59),
        (2027.5, 0.0, 0.0, 120.0, -0.24),
        (2027.5, 0.0, -80.0, 240.0, 68.49),
        (2027.5, 100.0, 80.0, 0.0, 2.16),
        (2027.5, 100.0, 0.0, 120.0, -0.23),
        (2027.5, 100.0, -80.0, 240.0, 67.93),
    ];

    #[test]
    fn wmm2025_official_test_values() {
        for (year, km, lat, lon, want) in OFFICIAL {
            let got = declination_at_decimal_year(lat, lon, km * 1000.0, year);
            assert!(
                (got - want).abs() <= 0.01,
                "{year} {km} km {lat} {lon}: got {got}, want {want}"
            );
        }
    }

    #[test]
    fn system_time_maps_to_decimal_year() {
        // 2025-01-01T00:00:00Z and 2026-01-01T00:00:00Z (365-day year).
        let y2025 = UNIX_EPOCH + Duration::from_secs(1_735_689_600);
        assert!((decimal_year(y2025) - 2025.0).abs() < 1e-9);
        let mid = UNIX_EPOCH + Duration::from_secs(1_735_689_600 + 365 * 86_400 / 2);
        assert!((decimal_year(mid) - 2025.5).abs() < 1e-9);
        // 2028 is a leap year: 2028-07-01T12:00Z is exactly half way (183 of 366 days).
        let leap = UNIX_EPOCH + Duration::from_secs(1_830_297_600 + 183 * 86_400);
        assert!((decimal_year(leap) - 2028.5).abs() < 1e-9);
    }

    #[test]
    fn outside_validity_clamps_to_nearest_end() {
        let early = UNIX_EPOCH + Duration::from_secs(1_500_000_000); // 2017
        let start = UNIX_EPOCH + Duration::from_secs(1_735_689_600); // 2025.0
        let late = UNIX_EPOCH + Duration::from_secs(2_500_000_000); // 2049
        let end = UNIX_EPOCH + Duration::from_secs(1_893_456_000); // 2030.0
        let d = |t| declination_deg(48.0, 11.0, 500.0, t);
        assert_eq!(d(early), d(start));
        assert_eq!(d(late), d(end));
    }
}
