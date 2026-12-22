//! The Moon: Meeus ch. 47 (ELP-2000/82 truncated to 60 + 60 periodic terms),
//! accurate to about 10″ in longitude and 4″ in latitude.

use crate::coords::{centuries, ecliptic_to_equatorial, nutation, true_obliquity};

/// Equatorial radius of the Earth, km.
const EARTH_RADIUS_KM: f64 = 6378.14;

/// `(D, M, M', F, Σl [1e-6 °], Σr [1e-3 km])` — Meeus table 47.A.
#[rustfmt::skip]
const LON_DIST: [(i8, i8, i8, i8, i32, i32); 60] = [
    (0, 0, 1, 0, 6288774, -20905355),
    (2, 0, -1, 0, 1274027, -3699111),
    (2, 0, 0, 0, 658314, -2955968),
    (0, 0, 2, 0, 213618, -569925),
    (0, 1, 0, 0, -185116, 48888),
    (0, 0, 0, 2, -114332, -3149),
    (2, 0, -2, 0, 58793, 246158),
    (2, -1, -1, 0, 57066, -152138),
    (2, 0, 1, 0, 53322, -170733),
    (2, -1, 0, 0, 45758, -204586),
    (0, 1, -1, 0, -40923, -129620),
    (1, 0, 0, 0, -34720, 108743),
    (0, 1, 1, 0, -30383, 104755),
    (2, 0, 0, -2, 15327, 10321),
    (0, 0, 1, 2, -12528, 0),
    (0, 0, 1, -2, 10980, 79661),
    (4, 0, -1, 0, 10675, -34782),
    (0, 0, 3, 0, 10034, -23210),
    (4, 0, -2, 0, 8548, -21636),
    (2, 1, -1, 0, -7888, 24208),
    (2, 1, 0, 0, -6766, 30824),
    (1, 0, -1, 0, -5163, -8379),
    (1, 1, 0, 0, 4987, -16675),
    (2, -1, 1, 0, 4036, -12831),
    (2, 0, 2, 0, 3994, -10445),
    (4, 0, 0, 0, 3861, -11650),
    (2, 0, -3, 0, 3665, 14403),
    (0, 1, -2, 0, -2689, -7003),
    (2, 0, -1, 2, -2602, 0),
    (2, -1, -2, 0, 2390, 10056),
    (1, 0, 1, 0, -2348, 6322),
    (2, -2, 0, 0, 2236, -9884),
    (0, 1, 2, 0, -2120, 5751),
    (0, 2, 0, 0, -2069, 0),
    (2, -2, -1, 0, 2048, -4950),
    (2, 0, 1, -2, -1773, 4130),
    (2, 0, 0, 2, -1595, 0),
    (4, -1, -1, 0, 1215, -3958),
    (0, 0, 2, 2, -1110, 0),
    (3, 0, -1, 0, -892, 3258),
    (2, 1, 1, 0, -810, 2616),
    (4, -1, -2, 0, 759, -1897),
    (0, 2, -1, 0, -713, -2117),
    (2, 2, -1, 0, -700, 2354),
    (2, 1, -2, 0, 691, 0),
    (2, -1, 0, -2, 596, 0),
    (4, 0, 1, 0, 549, -1423),
    (0, 0, 4, 0, 537, -1117),
    (4, -1, 0, 0, 520, -1571),
    (1, 0, -2, 0, -487, -1739),
    (2, 1, 0, -2, -399, 0),
    (0, 0, 2, -2, -381, -4421),
    (1, 1, 1, 0, 351, 0),
    (3, 0, -2, 0, -340, 0),
    (4, 0, -3, 0, 330, 0),
    (2, -1, 2, 0, 327, 0),
    (0, 2, 1, 0, -323, 1165),
    (1, 1, -1, 0, 299, 0),
    (2, 0, 3, 0, 294, 0),
    (2, 0, -1, -2, 0, 8752),
];

/// `(D, M, M', F, Σb [1e-6 °])` — Meeus table 47.B.
#[rustfmt::skip]
const LAT: [(i8, i8, i8, i8, i32); 60] = [
    (0, 0, 0, 1, 5128122),
    (0, 0, 1, 1, 280602),
    (0, 0, 1, -1, 277693),
    (2, 0, 0, -1, 173237),
    (2, 0, -1, 1, 55413),
    (2, 0, -1, -1, 46271),
    (2, 0, 0, 1, 32573),
    (0, 0, 2, 1, 17198),
    (2, 0, 1, -1, 9266),
    (0, 0, 2, -1, 8822),
    (2, -1, 0, -1, 8216),
    (2, 0, -2, -1, 4324),
    (2, 0, 1, 1, 4200),
    (2, 1, 0, -1, -3359),
    (2, -1, -1, 1, 2463),
    (2, -1, 0, 1, 2211),
    (2, -1, -1, -1, 2065),
    (0, 1, -1, -1, -1870),
    (4, 0, -1, -1, 1828),
    (0, 1, 0, 1, -1794),
    (0, 0, 0, 3, -1749),
    (0, 1, -1, 1, -1565),
    (1, 0, 0, 1, -1491),
    (0, 1, 1, 1, -1475),
    (0, 1, 1, -1, -1410),
    (0, 1, 0, -1, -1344),
    (1, 0, 0, -1, -1335),
    (0, 0, 3, 1, 1107),
    (4, 0, 0, -1, 1021),
    (4, 0, -1, 1, 833),
    (0, 0, 1, -3, 777),
    (4, 0, -2, 1, 671),
    (2, 0, 0, -3, 607),
    (2, 0, 2, -1, 596),
    (2, -1, 1, -1, 491),
    (2, 0, -2, 1, -451),
    (0, 0, 3, -1, 439),
    (2, 0, 2, 1, 422),
    (2, 0, -3, -1, 421),
    (2, 1, -1, 1, -366),
    (2, 1, 0, 1, -351),
    (4, 0, 0, 1, 331),
    (2, -1, 1, 1, 315),
    (2, -2, 0, -1, 302),
    (0, 0, 1, 3, -283),
    (2, 1, 1, -1, -229),
    (1, 1, 0, -1, 223),
    (1, 1, 0, 1, 223),
    (0, 1, -2, -1, -220),
    (2, 1, -1, -1, -220),
    (1, 0, 1, 1, -185),
    (2, -1, -2, -1, 181),
    (0, 1, 2, 1, -177),
    (4, 0, -2, -1, 176),
    (4, -1, -1, -1, 166),
    (1, 0, 1, -1, -164),
    (4, 0, 1, -1, 132),
    (1, 0, -1, -1, -119),
    (4, -1, 0, -1, 115),
    (2, -2, 0, 1, 107),
];

/// Geocentric ecliptic position of the Moon, mean equinox of date, no nutation.
struct Ecliptic {
    lon_deg: f64,
    lat_deg: f64,
    dist_km: f64,
}

fn wrap360(x: f64) -> f64 {
    x.rem_euclid(360.0)
}

fn ecliptic(jde: f64) -> Ecliptic {
    let t = centuries(jde);
    let (t2, t3, t4) = (t * t, t * t * t, t * t * t * t);
    let lp = wrap360(
        218.316_447_7 + 481_267.881_234_21 * t - 0.001_578_6 * t2 + t3 / 538_841.0
            - t4 / 65_194_000.0,
    );
    let d = wrap360(
        297.850_192_1 + 445_267.111_403_4 * t - 0.001_881_9 * t2 + t3 / 545_868.0
            - t4 / 113_065_000.0,
    );
    let m = wrap360(357.529_109_2 + 35_999.050_290_9 * t - 0.000_153_6 * t2 + t3 / 24_490_000.0);
    let mp = wrap360(
        134.963_396_4 + 477_198.867_505_5 * t + 0.008_741_4 * t2 + t3 / 69_699.0
            - t4 / 14_712_000.0,
    );
    let f = wrap360(
        93.272_095_0 + 483_202.017_523_3 * t - 0.003_653_9 * t2 - t3 / 3_526_000.0
            + t4 / 863_310_000.0,
    );
    let a1 = wrap360(119.75 + 131.849 * t).to_radians();
    let a2 = wrap360(53.09 + 479_264.290 * t).to_radians();
    let a3 = wrap360(313.45 + 481_266.484 * t).to_radians();
    let e = 1.0 - 0.002_516 * t - 0.000_007_4 * t2;

    let (dr, mr, mpr, fr, lpr) = (
        d.to_radians(),
        m.to_radians(),
        mp.to_radians(),
        f.to_radians(),
        lp.to_radians(),
    );
    let efac = |mm: i8| match mm.abs() {
        1 => e,
        2 => e * e,
        _ => 1.0,
    };
    let arg = |cd: i8, cm: i8, cmp: i8, cf: i8| {
        f64::from(cd) * dr + f64::from(cm) * mr + f64::from(cmp) * mpr + f64::from(cf) * fr
    };

    let mut sl = 0.0;
    let mut sr = 0.0;
    for &(cd, cm, cmp, cf, l, r) in &LON_DIST {
        let a = arg(cd, cm, cmp, cf);
        let w = efac(cm);
        sl += f64::from(l) * w * a.sin();
        sr += f64::from(r) * w * a.cos();
    }
    let mut sb = 0.0;
    for &(cd, cm, cmp, cf, b) in &LAT {
        sb += f64::from(b) * efac(cm) * arg(cd, cm, cmp, cf).sin();
    }
    // Additive terms: Venus, Jupiter and the flattening of the Earth.
    sl += 3958.0 * a1.sin() + 1962.0 * (lpr - fr).sin() + 318.0 * a2.sin();
    sb += -2235.0 * lpr.sin()
        + 382.0 * a3.sin()
        + 175.0 * (a1 - fr).sin()
        + 175.0 * (a1 + fr).sin()
        + 127.0 * (lpr - mpr).sin()
        - 115.0 * (lpr + mpr).sin();

    Ecliptic {
        lon_deg: wrap360(lp + sl / 1e6),
        lat_deg: sb / 1e6,
        dist_km: 385_000.56 + sr / 1e3,
    }
}

/// Geocentric apparent `(ra, dec, distance_km)` of the Moon at a Julian
/// ephemeris day (TT): the series position corrected for nutation. Light time
/// and aberration are already absorbed by the lunar theory's constants.
pub fn apparent_ra_dec_dist(jde: f64) -> (f64, f64, f64) {
    let ecl = ecliptic(jde);
    let (dpsi, _) = nutation(jde);
    let (ra, dec) = ecliptic_to_equatorial(ecl.lon_deg + dpsi, ecl.lat_deg, true_obliquity(jde));
    (ra, dec, ecl.dist_km)
}

/// Geocentric apparent `(ra_deg, dec_deg)` of the Moon at a Julian ephemeris day.
pub fn apparent_ra_dec(jde: f64) -> (f64, f64) {
    let (ra, dec, _) = apparent_ra_dec_dist(jde);
    (ra, dec)
}

/// Distance in AU from kilometres.
pub fn km_to_au(km: f64) -> f64 {
    km / 149_597_870.7
}

/// Horizontal parallax of the Moon in degrees for a distance in km.
pub fn horizontal_parallax_deg(dist_km: f64) -> f64 {
    (EARTH_RADIUS_KM / dist_km).asin().to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn moon_meeus_example_47a() {
        // 1992-04-12 0h TD
        let (ra, dec) = apparent_ra_dec(2448724.5);
        assert!((ra - 134.688470).abs() < 5.0 / 3600.0 && (dec - 13.768368).abs() < 5.0 / 3600.0);
    }

    #[test]
    fn moon_meeus_example_47a_ecliptic() {
        // λ = 133.162655°, β = −3.229126°, Δ = 368409.7 km
        let e = ecliptic(2448724.5);
        assert!(
            (e.lon_deg - 133.162655).abs() < 2.0 / 3600.0,
            "{}",
            e.lon_deg
        );
        assert!((e.lat_deg + 3.229126).abs() < 2.0 / 3600.0, "{}", e.lat_deg);
        assert!((e.dist_km - 368_409.7).abs() < 1.0, "{}", e.dist_km);
    }

    #[test]
    fn parallax_matches_distance() {
        let p = horizontal_parallax_deg(368_409.7);
        assert!((p - 0.9924).abs() < 0.001, "{p}");
    }
}
