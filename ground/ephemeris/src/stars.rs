//! Named bright stars: catalog (generated, [`STARS`]) and apparent places.

use crate::coords::{
    aberration_ecliptic, ecliptic_to_equatorial, equatorial_to_ecliptic, mean_obliquity, nutation,
    precess_from_j2000, true_obliquity,
};

pub use crate::stars_data::STARS;

/// A catalog star: ICRS position at J2000.0 and proper motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Star {
    pub name: &'static str,
    pub hip: u32,
    pub ra_deg: f64,
    pub dec_deg: f64,
    /// μα·cos δ, milliarcseconds per year.
    pub pm_ra_mas_yr: f64,
    pub pm_dec_mas_yr: f64,
    pub vmag: f64,
}

/// Apparent geocentric `(ra, dec)` in degrees, true equator and equinox of
/// date: linear proper motion from J2000.0, precession, aberration and
/// nutation, in the order of [`crate::planets::apparent_ra_dec_dist`]. Parallax
/// is ignored (at most 0.75″, for α Cen).
///
/// The RA proper motion is divided by cos δ, which blows up at the pole; it is
/// fine for Polaris (44 mas/yr, cos δ ≈ 0.02).
pub fn apparent_ra_dec(star: &Star, jde: f64) -> (f64, f64) {
    let years = (jde - 2451545.0) / 365.25;
    let dec0 = star.dec_deg + star.pm_dec_mas_yr * years / 3.6e6;
    let ra0 = star.ra_deg + star.pm_ra_mas_yr * years / 3.6e6 / star.dec_deg.to_radians().cos();
    let (ra, dec) = precess_from_j2000(ra0, dec0, jde);
    let (lon, lat) = equatorial_to_ecliptic(ra, dec, mean_obliquity(jde));
    let (d_lon_ab, d_lat_ab) = aberration_ecliptic(jde, lon, lat);
    let (dpsi, _) = nutation(jde);
    ecliptic_to_equatorial(
        (lon + d_lon_ab + dpsi).rem_euclid(360.0),
        lat + d_lat_ab,
        true_obliquity(jde),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_has_100_named_stars_sorted_by_name() {
        assert_eq!(STARS.len(), 100);
        assert!(
            STARS
                .windows(2)
                .all(|w| w[0].name.to_lowercase() < w[1].name.to_lowercase())
        );
        for name in ["Vega", "Arcturus", "Sirius", "Polaris"] {
            assert!(STARS.iter().any(|s| s.name == name), "{name} missing");
        }
    }

    #[test]
    fn theta_persei_meeus_example_23a() {
        // Meeus Example 23.a (θ Persei, 2028 Nov 13.19 TD, JDE 2462088.69). Book wins if these
        // remembered values differ: α0 2h44m11.986s, δ0 +49°13′42.48″, μα +0.03425 s/yr,
        // μδ −0.0895″/yr → apparent α 2h46m14.390s = 41.5599583°, δ +49°21′07.45″ = 49.3520694°.
        let star = Star {
            name: "θ Per",
            hip: 12777,
            ra_deg: 41.0499417,
            dec_deg: 49.2284667,
            pm_ra_mas_yr: 0.03425 * 15.0 * 1000.0 * 49.2284667_f64.to_radians().cos(),
            pm_dec_mas_yr: -89.5,
            vmag: 4.1,
        };
        let (ra, dec) = apparent_ra_dec(&star, 2462088.69);
        assert!((ra - 41.5599583).abs() * 3600.0 < 2.0, "ra {ra}");
        assert!((dec - 49.3520694).abs() * 3600.0 < 2.0, "dec {dec}");
    }
}
