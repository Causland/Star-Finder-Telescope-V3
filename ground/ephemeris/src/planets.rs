//! The planets: truncated VSOP87D (see [`crate::vsop87_data`]) reduced to an
//! apparent geocentric place as in Meeus ch. 32–33: light-time iteration,
//! FK5 correction, annual aberration and nutation.

use crate::Body;
use crate::coords::{
    aberration_ecliptic, centuries, ecliptic_to_equatorial, nutation, true_obliquity, wrap360,
};
use crate::moon;
use crate::vsop87_data::{self as data, Series};

/// Light travel time for one AU, days.
const LIGHT_DAYS_PER_AU: f64 = 0.005_775_518_3;

fn series(body: Body) -> &'static Series {
    match body {
        Body::Mercury => &data::MERCURY,
        Body::Venus => &data::VENUS,
        Body::Mars => &data::MARS,
        Body::Jupiter => &data::JUPITER,
        Body::Saturn => &data::SATURN,
        Body::Moon => unreachable!("the Moon has its own theory"),
    }
}

/// Sums one VSOP87 variable: `Σ_k τ^k Σ A cos(B + C τ)`.
fn sum(var: &[&[(f64, f64, f64)]], tau: f64) -> f64 {
    var.iter().rev().fold(0.0, |acc, terms| {
        acc * tau
            + terms
                .iter()
                .map(|&(a, b, c)| a * (b + c * tau).cos())
                .sum::<f64>()
    })
}

/// Heliocentric `(L, B, R)` (degrees, degrees, AU) on the dynamical ecliptic
/// and equinox of date, straight from VSOP87D.
fn heliocentric(s: &Series, jde: f64) -> (f64, f64, f64) {
    let tau = centuries(jde) / 10.0;
    (
        wrap360(sum(s[0], tau).to_degrees()),
        sum(s[1], tau).to_degrees(),
        sum(s[2], tau),
    )
}

/// Heliocentric `(L, B, R)` of the Earth (degrees, degrees, AU), equinox of date.
pub fn earth_heliocentric(jde: f64) -> (f64, f64, f64) {
    heliocentric(&data::EARTH, jde)
}

/// Geometric geocentric ecliptic `(λ, β, Δ)` of date for a planet, corrected
/// for light time (planet at `t − τ`, Earth at `t`), on the FK5 system
/// (Meeus eq. 32.3). Degrees, degrees, AU.
///
/// # Panics
/// For [`Body::Moon`], which has its own theory in [`crate::moon`].
pub fn geocentric_ecliptic(body: Body, jde: f64) -> (f64, f64, f64) {
    let s = series(body);
    let (l0, b0, r0) = earth_heliocentric(jde);
    let (l0, b0) = (l0.to_radians(), b0.to_radians());
    let earth = [
        r0 * b0.cos() * l0.cos(),
        r0 * b0.cos() * l0.sin(),
        r0 * b0.sin(),
    ];
    let mut light_days = 0.0;
    let mut xyz = [0.0; 3];
    // Converges to well under a millisecond of light time in three passes.
    for _ in 0..4 {
        let (l, b, r) = heliocentric(s, jde - light_days);
        let (l, b) = (l.to_radians(), b.to_radians());
        xyz = [
            r * b.cos() * l.cos() - earth[0],
            r * b.cos() * l.sin() - earth[1],
            r * b.sin() - earth[2],
        ];
        let delta = (xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2]).sqrt();
        light_days = LIGHT_DAYS_PER_AU * delta;
    }
    let delta = light_days / LIGHT_DAYS_PER_AU;
    let lon = wrap360(xyz[1].atan2(xyz[0]).to_degrees());
    let lat = (xyz[2] / delta).asin().to_degrees();
    // VSOP87 dynamical ecliptic → FK5 (Meeus eq. 32.3).
    let t = centuries(jde);
    let lp = (lon - 1.397 * t - 0.000_31 * t * t).to_radians();
    let d_lon = -0.090_33 + 0.039_16 * (lp.cos() + lp.sin()) * lat.to_radians().tan();
    let d_lat = 0.039_16 * (lp.cos() - lp.sin());
    (wrap360(lon + d_lon / 3600.0), lat + d_lat / 3600.0, delta)
}

/// Apparent geocentric `(ra, dec, distance)` (degrees, degrees, AU), true
/// equator and equinox of date. The Moon is delegated to [`crate::moon`].
pub fn apparent_ra_dec_dist(body: Body, jde: f64) -> (f64, f64, f64) {
    if body == Body::Moon {
        let (ra, dec, km) = moon::apparent_ra_dec_dist(jde);
        return (ra, dec, moon::km_to_au(km));
    }
    let (lon, lat, delta) = geocentric_ecliptic(body, jde);
    let (d_lon_ab, d_lat_ab) = aberration_ecliptic(jde, lon, lat);
    let (dpsi, _) = nutation(jde);
    let (ra, dec) = ecliptic_to_equatorial(
        wrap360(lon + d_lon_ab + dpsi),
        lat + d_lat_ab,
        true_obliquity(jde),
    );
    (ra, dec, delta)
}

/// Apparent geocentric `(ra, dec)` in degrees; see [`apparent_ra_dec_dist`].
pub fn apparent_ra_dec(body: Body, jde: f64) -> (f64, f64) {
    let (ra, dec, _) = apparent_ra_dec_dist(body, jde);
    (ra, dec)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn earth_meeus_example_32a() {
        // Venus example's Earth, 1992-12-20 0h TD: L0 = 88.35704°,
        // B0 = 0.00014° (Meeus sums his own truncated tables, so allow 1″);
        // R0 = 0.983824 AU from DE440s (Skyfield), Sun to Earth centre.
        let (l, b, r) = earth_heliocentric(2448976.5);
        assert!((l - 88.35704).abs() < 1.0 / 3600.0, "{l}");
        assert!((b - 0.00014).abs() < 1.0 / 3600.0, "{b}");
        assert!((r - 0.983824).abs() < 2e-6, "{r}");
    }

    #[test]
    fn venus_meeus_example_32a_heliocentric() {
        // 1992-12-20 0h TD: L = 26.11428°, B = −2.62070°, R = 0.724603 AU
        // (Meeus' truncated tables; ours differ by about 0.6″ in L).
        let (l, b, r) = heliocentric(&data::VENUS, 2448976.5);
        assert!((l - 26.11428).abs() < 1.0 / 3600.0, "{l}");
        assert!((b + 2.62070).abs() < 1.0 / 3600.0, "{b}");
        assert!((r - 0.724603).abs() < 2e-6, "{r}");
    }

    #[test]
    fn venus_meeus_example_33a_geometric() {
        // λ = 313.08102°, β = −2.08474°, Δ = 0.910947 AU (light-time corrected,
        // before aberration and nutation; FK5 correction ≈ −0.09″).
        let (lon, lat, delta) = geocentric_ecliptic(Body::Venus, 2448976.5);
        assert!((lon - 313.08102).abs() < 1.0 / 3600.0, "{lon}");
        assert!((lat + 2.08474).abs() < 1.0 / 3600.0, "{lat}");
        assert!((delta - 0.910947).abs() < 2e-6, "{delta}");
    }

    #[test]
    fn moon_delegates_to_lunar_theory() {
        let jde = 2448724.5;
        assert_eq!(
            apparent_ra_dec_dist(Body::Moon, jde).0,
            moon::apparent_ra_dec_dist(jde).0
        );
    }
}
