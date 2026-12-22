//! Shared coordinate machinery: nutation, obliquity, aberration, precession,
//! ecliptic → equatorial → horizontal and topocentric parallax.
//! Formulas from Meeus, *Astronomical Algorithms* 2nd ed.; angles in degrees
//! unless the name says otherwise.

use crate::time::J2000;

/// Equatorial radius of the Earth (IAU 1976), metres.
pub const EARTH_RADIUS_M: f64 = 6_378_140.0;

/// Julian centuries of 36525 days since J2000.0.
pub fn centuries(jde: f64) -> f64 {
    (jde - J2000) / 36_525.0
}

/// Angle reduced to [0, 360).
pub(crate) fn wrap360(x: f64) -> f64 {
    x.rem_euclid(360.0)
}

/// Nutation `(Δψ, Δε)` in degrees. Meeus ch. 22 "low accuracy" form (four
/// terms, 0.5″ in Δψ, 0.1″ in Δε).
pub fn nutation(jde: f64) -> (f64, f64) {
    let t = centuries(jde);
    let omega = (125.04452 - 1934.136261 * t).to_radians();
    let l = (280.4665 + 36000.7698 * t).to_radians(); // Sun mean longitude
    let lm = (218.3165 + 481267.8813 * t).to_radians(); // Moon mean longitude
    let dpsi = -17.20 * omega.sin() - 1.32 * (2.0 * l).sin() - 0.23 * (2.0 * lm).sin()
        + 0.21 * (2.0 * omega).sin();
    let deps = 9.20 * omega.cos() + 0.57 * (2.0 * l).cos() + 0.10 * (2.0 * lm).cos()
        - 0.09 * (2.0 * omega).cos();
    (dpsi / 3600.0, deps / 3600.0)
}

/// Mean obliquity of the ecliptic (Meeus eq. 22.2), degrees.
pub fn mean_obliquity(jde: f64) -> f64 {
    let t = centuries(jde);
    23.0 + 26.0 / 60.0 + 21.448 / 3600.0
        - (46.8150 * t + 0.00059 * t * t - 0.001813 * t * t * t) / 3600.0
}

/// True obliquity `ε0 + Δε`, degrees.
pub fn true_obliquity(jde: f64) -> f64 {
    mean_obliquity(jde) + nutation(jde).1
}

/// Geometric true longitude of the Sun, degrees (Meeus ch. 25, low accuracy,
/// about 0.01°) — only used to apply aberration.
pub fn sun_true_longitude(jde: f64) -> f64 {
    let t = centuries(jde);
    let l0 = 280.46646 + 36000.76983 * t + 0.0003032 * t * t;
    let m = (357.52911 + 35999.05029 * t - 0.0001537 * t * t).to_radians();
    let c = (1.914602 - 0.004817 * t - 0.000014 * t * t) * m.sin()
        + (0.019993 - 0.000101 * t) * (2.0 * m).sin()
        + 0.000289 * (3.0 * m).sin();
    wrap360(l0 + c)
}

/// Annual aberration in ecliptic coordinates (Meeus eq. 23.2): returns
/// `(Δλ, Δβ)` in degrees for a body at ecliptic `lon`, `lat` (of date).
pub fn aberration_ecliptic(jde: f64, lon_deg: f64, lat_deg: f64) -> (f64, f64) {
    let t = centuries(jde);
    let kappa = 20.49552; // arcsec
    let e = 0.016708634 - 0.000042037 * t - 0.0000001267 * t * t;
    let pi = (102.93735 + 1.71946 * t + 0.00046 * t * t).to_radians();
    let sun = sun_true_longitude(jde).to_radians();
    let (l, b) = (lon_deg.to_radians(), lat_deg.to_radians());
    let dl = (-kappa * (sun - l).cos() + e * kappa * (pi - l).cos()) / b.cos();
    let db = -kappa * b.sin() * ((sun - l).sin() - e * (pi - l).sin());
    (dl / 3600.0, db / 3600.0)
}

/// Ecliptic → equatorial `(ra, dec)` in degrees, `ra` in [0, 360) (Meeus 13.3/13.4).
pub fn ecliptic_to_equatorial(lon_deg: f64, lat_deg: f64, obliquity_deg: f64) -> (f64, f64) {
    let (l, b, e) = (
        lon_deg.to_radians(),
        lat_deg.to_radians(),
        obliquity_deg.to_radians(),
    );
    let ra = (l.sin() * e.cos() - b.tan() * e.sin()).atan2(l.cos());
    let dec = (b.sin() * e.cos() + b.cos() * e.sin() * l.sin()).asin();
    (wrap360(ra.to_degrees()), dec.to_degrees())
}

/// Equatorial → ecliptic `(lon, lat)` in degrees, `lon` in [0, 360) (Meeus 13.1/13.2).
pub fn equatorial_to_ecliptic(ra_deg: f64, dec_deg: f64, obliquity_deg: f64) -> (f64, f64) {
    let (a, d, e) = (
        ra_deg.to_radians(),
        dec_deg.to_radians(),
        obliquity_deg.to_radians(),
    );
    let lon = (a.sin() * e.cos() + d.tan() * e.sin()).atan2(a.cos());
    let lat = (d.sin() * e.cos() - d.cos() * e.sin() * a.sin()).asin();
    (wrap360(lon.to_degrees()), lat.to_degrees())
}

/// Precess equatorial coordinates from J2000.0 to the mean equinox of date
/// (rigorous, Meeus ch. 21). Returns `(ra, dec)` in degrees.
pub fn precess_from_j2000(ra_deg: f64, dec_deg: f64, jde: f64) -> (f64, f64) {
    let t = centuries(jde);
    let zeta = ((2306.2181 + 0.30188 * t + 0.017998 * t * t) * t) / 3600.0;
    let z = ((2306.2181 + 1.09468 * t + 0.018203 * t * t) * t) / 3600.0;
    let theta = ((2004.3109 - 0.42665 * t - 0.041833 * t * t) * t) / 3600.0;
    let (zeta, z, theta) = (zeta.to_radians(), z.to_radians(), theta.to_radians());
    let (a, d) = (ra_deg.to_radians(), dec_deg.to_radians());
    let big_a = d.cos() * (a + zeta).sin();
    let big_b = theta.cos() * d.cos() * (a + zeta).cos() - theta.sin() * d.sin();
    let big_c = theta.sin() * d.cos() * (a + zeta).cos() + theta.cos() * d.sin();
    let ra = big_a.atan2(big_b) + z;
    let dec = big_c.asin();
    (wrap360(ra.to_degrees()), dec.to_degrees())
}

/// Apparent sidereal time at Greenwich, degrees: GMST plus the equation of the
/// equinoxes `Δψ cos ε`.
pub fn apparent_sidereal_deg(jd_ut: f64, jde: f64) -> f64 {
    let (dpsi, _) = nutation(jde);
    wrap360(crate::time::gmst_deg(jd_ut) + dpsi * true_obliquity(jde).to_radians().cos())
}

/// Geocentric → topocentric equatorial correction for parallax (Meeus ch. 40).
///
/// `ra`/`dec` geocentric apparent, `dist_au` distance in AU, observer at
/// geodetic `lat_deg`, height `alt_m`, `lst_deg` local apparent sidereal time
/// (east longitude positive). Returns topocentric `(ra, dec)` in degrees.
pub fn topocentric_equatorial(
    ra_deg: f64,
    dec_deg: f64,
    dist_au: f64,
    lat_deg: f64,
    alt_m: f64,
    lst_deg: f64,
) -> (f64, f64) {
    let phi = lat_deg.to_radians();
    let u = (0.996_647_19 * phi.tan()).atan();
    let h = alt_m / EARTH_RADIUS_M;
    let rho_sin = 0.996_647_19 * u.sin() + h * phi.sin();
    let rho_cos = u.cos() + h * phi.cos();
    let sin_pi = (8.794_f64 / 3600.0).to_radians().sin() / dist_au;
    let dec = dec_deg.to_radians();
    let hour = (lst_deg - ra_deg).to_radians();
    let d_ra = (-rho_cos * sin_pi * hour.sin()).atan2(dec.cos() - rho_cos * sin_pi * hour.cos());
    let dec_t = ((dec.sin() - rho_sin * sin_pi) * d_ra.cos())
        .atan2(dec.cos() - rho_cos * sin_pi * hour.cos());
    (wrap360(ra_deg + d_ra.to_degrees()), dec_t.to_degrees())
}

/// Equatorial → horizontal `(az, el)` in degrees. Azimuth is from true north,
/// clockwise, in [0, 360); `lst_deg` is local sidereal time.
pub fn equatorial_to_horizontal(
    ra_deg: f64,
    dec_deg: f64,
    lat_deg: f64,
    lst_deg: f64,
) -> (f64, f64) {
    let h = (lst_deg - ra_deg).to_radians();
    let (d, phi) = (dec_deg.to_radians(), lat_deg.to_radians());
    let el = (phi.sin() * d.sin() + phi.cos() * d.cos() * h.cos()).asin();
    let az = (-d.cos() * h.sin()).atan2(d.sin() * phi.cos() - d.cos() * phi.sin() * h.cos());
    (wrap360(az.to_degrees()), el.to_degrees())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equatorial_to_ecliptic_round_trips() {
        let eps = 23.4392911;
        for (lon, lat) in [
            (0.0, 0.0),
            (113.2, 6.7),
            (250.0, -45.0),
            (359.9, 80.0),
            (10.0, -89.0),
        ] {
            let (ra, dec) = ecliptic_to_equatorial(lon, lat, eps);
            let (l2, b2) = equatorial_to_ecliptic(ra, dec, eps);
            assert!(
                (l2 - lon).abs() < 1e-9 || (l2 - lon).abs() > 360.0 - 1e-9,
                "{lon} {l2}"
            );
            assert!((b2 - lat).abs() < 1e-9, "{lat} {b2}");
        }
    }

    #[test]
    fn equatorial_to_ecliptic_meeus_example_13a() {
        // Pollux: α 116.328942°, δ 28.026183°, ε 23.4392911° → λ 113.215630°, β 6.684170°.
        let (lon, lat) = equatorial_to_ecliptic(116.328942, 28.026183, 23.4392911);
        assert!((lon - 113.215630).abs() < 1e-6, "{lon}");
        assert!((lat - 6.684170).abs() < 1e-6, "{lat}");
    }

    #[test]
    fn nutation_meeus_example_22a() {
        // 1987-04-10 0h TD: Δψ = −3.788″, Δε = +9.443″, ε0 = 23°26′27.407″
        let jde = 2446895.5;
        let (dpsi, deps) = nutation(jde);
        assert!((dpsi * 3600.0 + 3.788).abs() < 0.6, "{}", dpsi * 3600.0);
        assert!((deps * 3600.0 - 9.443).abs() < 0.2, "{}", deps * 3600.0);
        let e0 = mean_obliquity(jde);
        assert!((e0 - (23.0 + 26.0 / 60.0 + 27.407 / 3600.0)).abs() < 1e-6);
    }

    #[test]
    fn precession_meeus_example_21b() {
        // θ Persei, J2000 α=41.054063°, δ=+49.227750°, proper motion ignored,
        // to 2028 Nov 13.19 TD (JDE 2462088.69): α=41.547214°, δ=+49.348483°.
        let (ra, dec) = precess_from_j2000(41.054063, 49.227750, 2462088.69);
        assert!((ra - 41.547214).abs() < 2e-3, "{ra}");
        assert!((dec - 49.348483).abs() < 2e-3, "{dec}");
    }

    #[test]
    fn ecliptic_to_equatorial_meeus_example_13a() {
        // Pollux: λ=113.215630, β=6.684170, ε=23.4392911 → α=116.328942, δ=28.026183
        let (ra, dec) = ecliptic_to_equatorial(113.215630, 6.684170, 23.4392911);
        assert!((ra - 116.328942).abs() < 1e-5 && (dec - 28.026183).abs() < 1e-5);
    }

    #[test]
    fn horizontal_special_cases() {
        // On the meridian south of zenith: az 180, el = 90 − (φ − δ).
        let (az, el) = equatorial_to_horizontal(100.0, 10.0, 40.0, 100.0);
        assert!((az - 180.0).abs() < 1e-9 && (el - 60.0).abs() < 1e-9);
        // Rising due east (H = −90°, δ = 0) at the equator: az 90, el 0.
        let (az, el) = equatorial_to_horizontal(90.0, 0.0, 0.0, 0.0);
        assert!((az - 90.0).abs() < 1e-9 && el.abs() < 1e-9);
        // North of zenith on the meridian: az 0.
        let (az, el) = equatorial_to_horizontal(0.0, 80.0, 40.0, 0.0);
        assert!(az < 1e-9 || az > 360.0 - 1e-9);
        assert!((el - 50.0).abs() < 1e-9);
    }

    #[test]
    fn parallax_special_cases() {
        let dist = 0.00257; // about the Moon's distance
        let pi = (8.794_f64 / 3600.0 / dist)
            .to_radians()
            .sin()
            .asin()
            .to_degrees();
        // Zenith: no shift.
        let (ra, dec) = topocentric_equatorial(10.0, 0.0, dist, 0.0, 0.0, 10.0);
        assert!((ra - 10.0).abs() < 1e-9 && dec.abs() < 1e-9);
        // Rising on the equator (H = −90°): shifted east in RA by ≈ π, dec unchanged.
        let (ra, dec) = topocentric_equatorial(90.0, 0.0, dist, 0.0, 0.0, 0.0);
        assert!((ra - 90.0 - pi).abs() < 0.01, "{ra}");
        assert!(dec.abs() < 1e-9);
        // On the meridian 45° north of the zenith, parallax pushes the body further
        // from the zenith, i.e. dec rises by ≈ π sin 45°.
        let (_, dec) = topocentric_equatorial(0.0, 45.0, dist, 0.0, 0.0, 0.0);
        assert!((dec - 45.0 - pi * 0.5_f64.sqrt()).abs() < 0.01, "{dec}");
    }

    #[test]
    fn aberration_is_at_most_about_20_arcsec() {
        let (dl, db) = aberration_ecliptic(2451545.0, 100.0, 5.0);
        assert!(dl.abs() * 3600.0 < 21.0 && db.abs() * 3600.0 < 21.0);
    }

    #[test]
    fn aberration_shifts_toward_the_apex() {
        // The apex of the Earth's motion lies 90° west of the Sun in longitude:
        // a body in conjunction with the Sun appears ≈ κ = 20.5″ west (Δλ < 0),
        // one at opposition ≈ κ east, and one at the apex is not shifted.
        let jde = 2451545.0;
        let sun = sun_true_longitude(jde);
        let at = |lon: f64| aberration_ecliptic(jde, lon, 0.0).0 * 3600.0;
        assert!((at(sun) + 20.5).abs() < 0.5, "{}", at(sun));
        assert!((at(sun + 180.0) - 20.5).abs() < 0.5, "{}", at(sun + 180.0));
        assert!(at(sun - 90.0).abs() < 0.5, "{}", at(sun - 90.0));
    }
}
