//! Pure-Rust ephemeris (Meeus, *Astronomical Algorithms* 2nd ed.) giving
//! topocentric azimuth/elevation of the Moon, the bright planets and
//! 100 named bright stars.
//!
//! Accuracy target: about one arcminute, checked against Skyfield/DE440s over
//! 2000–2100 (`tests/reference.rs`). Modules: [`time`] (Julian day, ΔT,
//! sidereal time), [`coords`] (nutation, aberration, precession, frames,
//! parallax), [`moon`] (lunar theory), [`planets`] (VSOP87), [`stars`]
//! (named-star catalog, apparent places), [`refraction`], [`events`] (set
//! times).

pub mod coords;
pub mod events;
pub mod moon;
pub mod planets;
pub mod refraction;
pub mod stars;
mod stars_data;
pub mod time;
mod vsop87_data;

use std::time::SystemTime;

/// A solar-system body with a known ephemeris.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Body {
    Moon,
    Mercury,
    Venus,
    Mars,
    Jupiter,
    Saturn,
}

impl Body {
    pub const ALL: [Body; 6] = [
        Body::Moon,
        Body::Mercury,
        Body::Venus,
        Body::Mars,
        Body::Jupiter,
        Body::Saturn,
    ];

    pub fn name(&self) -> &'static str {
        match self {
            Body::Moon => "Moon",
            Body::Mercury => "Mercury",
            Body::Venus => "Venus",
            Body::Mars => "Mars",
            Body::Jupiter => "Jupiter",
            Body::Saturn => "Saturn",
        }
    }
}

/// Index into [`stars::STARS`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct StarId(pub u16);

impl StarId {
    pub fn star(self) -> &'static stars::Star {
        &stars::STARS[self.0 as usize]
    }
}

/// Something the telescope can be pointed at: a solar-system body or a
/// catalog star.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Target {
    Body(Body),
    Star(StarId),
}

impl From<Body> for Target {
    fn from(body: Body) -> Self {
        Target::Body(body)
    }
}

impl Target {
    pub fn name(&self) -> &'static str {
        match self {
            Target::Body(b) => b.name(),
            Target::Star(s) => s.star().name,
        }
    }

    /// Visual magnitude; `None` for bodies (it varies with phase and distance).
    pub fn magnitude(&self) -> Option<f64> {
        match self {
            Target::Body(_) => None,
            Target::Star(s) => Some(s.star().vmag),
        }
    }

    /// Every catalog star, in catalog order.
    pub fn stars() -> impl Iterator<Item = Target> {
        (0..stars::STARS.len()).map(|i| Target::Star(StarId(i as u16)))
    }

    /// The target with exactly this name; bodies are tried before stars.
    pub fn find(name: &str) -> Option<Target> {
        Body::ALL
            .iter()
            .find(|b| b.name() == name)
            .map(|&b| Target::Body(b))
            .or_else(|| Target::stars().find(|t| t.name() == name))
    }
}

/// Geodetic observer position. East longitude is positive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observer {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

/// Horizontal coordinates: azimuth from true north, clockwise, in [0, 360).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Horizontal {
    pub az_deg: f64,
    pub el_deg: f64,
}

pub trait Ephemeris: Send + Sync {
    /// Apparent place (aberration, nutation, precession to date) as seen from
    /// `observer`, including topocentric parallax, without refraction.
    fn topocentric(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal;

    /// [`Ephemeris::topocentric`] with atmospheric refraction added to the elevation.
    fn apparent(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal {
        let h = self.topocentric(target, utc, observer);
        Horizontal {
            az_deg: h.az_deg,
            el_deg: h.el_deg + refraction::refraction_deg(h.el_deg),
        }
    }
}

/// Meeus-series ephemeris.
pub struct Meeus;

impl Ephemeris for Meeus {
    fn topocentric(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal {
        let jd_ut = time::julian_day(utc);
        let jde = time::jde_from_jd_ut(jd_ut);
        let (ra, dec, dist_au) = match target {
            Target::Body(body) => planets::apparent_ra_dec_dist(body, jde),
            Target::Star(id) => {
                let (ra, dec) = stars::apparent_ra_dec(id.star(), jde);
                // Infinite distance: no topocentric parallax (under 1″ for every catalog star).
                (ra, dec, f64::INFINITY)
            }
        };
        let lst = coords::apparent_sidereal_deg(jd_ut, jde) + observer.lon_deg;
        let (ra_t, dec_t) =
            coords::topocentric_equatorial(ra, dec, dist_au, observer.lat_deg, observer.alt_m, lst);
        let (az, el) = coords::equatorial_to_horizontal(ra_t, dec_t, observer.lat_deg, lst);
        Horizontal {
            az_deg: az,
            el_deg: el,
        }
    }
}

/// Great-circle angle between two directions, degrees.
pub fn separation_deg(a: Horizontal, b: Horizontal) -> f64 {
    let (e1, e2) = (a.el_deg.to_radians(), b.el_deg.to_radians());
    let d_az = (a.az_deg - b.az_deg).to_radians();
    // Haversine: stable for small separations.
    let h = ((e1 - e2) / 2.0).sin().powi(2) + e1.cos() * e2.cos() * (d_az / 2.0).sin().powi(2);
    (2.0 * h.sqrt().min(1.0).asin()).to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    const OBS: Observer = Observer {
        lat_deg: 40.0,
        lon_deg: -105.0,
        alt_m: 1600.0,
    };

    #[test]
    fn separation_basics() {
        let a = Horizontal {
            az_deg: 10.0,
            el_deg: 20.0,
        };
        assert!(separation_deg(a, a).abs() < 1e-9);
        let b = Horizontal {
            az_deg: 190.0,
            el_deg: 70.0,
        };
        assert!((separation_deg(a, b) - 90.0).abs() < 1e-9);
        let up = Horizontal {
            az_deg: 0.0,
            el_deg: 90.0,
        };
        let hz = Horizontal {
            az_deg: 123.0,
            el_deg: 0.0,
        };
        assert!((separation_deg(up, hz) - 90.0).abs() < 1e-9);
        let n = Horizontal {
            az_deg: 359.5,
            el_deg: 0.0,
        };
        let m = Horizontal {
            az_deg: 0.5,
            el_deg: 0.0,
        };
        assert!((separation_deg(n, m) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn body_names_and_all() {
        assert_eq!(Body::ALL.len(), 6);
        assert_eq!(Body::Moon.name(), "Moon");
        assert_eq!(Body::Saturn.name(), "Saturn");
    }

    #[test]
    fn target_lookup() {
        let vega = Target::find("Vega").unwrap();
        assert!(matches!(vega, Target::Star(_)));
        assert!(vega.magnitude().unwrap().abs() < 0.2);
        assert_eq!(vega.name(), "Vega");
        assert_eq!(Target::find("Jupiter"), Some(Target::Body(Body::Jupiter)));
        assert_eq!(Target::Body(Body::Moon).magnitude(), None);
        assert_eq!(Target::find("Nonesuch"), None);
        assert_eq!(Target::stars().count(), 100);
    }

    #[test]
    fn apparent_adds_refraction() {
        let t = UNIX_EPOCH + Duration::from_secs(1_800_000_000);
        let top = Meeus.topocentric(Body::Moon.into(), t, &OBS);
        let app = Meeus.apparent(Body::Moon.into(), t, &OBS);
        assert_eq!(top.az_deg, app.az_deg);
        assert!((app.el_deg - top.el_deg - refraction::refraction_deg(top.el_deg)).abs() < 1e-12);
    }

    #[test]
    fn moon_parallax_lowers_elevation() {
        // Find a moment when the Moon is just above the geocentric horizon and
        // compare the geocentric and topocentric elevations.
        let start = 1_800_000_000u64;
        let mut checked = false;
        for k in 0..(3 * 24 * 12) {
            let t = UNIX_EPOCH + Duration::from_secs(start + k * 300);
            let jd_ut = time::julian_day(t);
            let jde = time::jde_from_jd_ut(jd_ut);
            let (ra, dec) = moon::apparent_ra_dec(jde);
            let lst = coords::apparent_sidereal_deg(jd_ut, jde) + OBS.lon_deg;
            let (_, geo_el) = coords::equatorial_to_horizontal(ra, dec, OBS.lat_deg, lst);
            if (0.5..3.0).contains(&geo_el) {
                let topo = Meeus.topocentric(Body::Moon.into(), t, &OBS).el_deg;
                let drop = geo_el - topo;
                assert!(
                    (0.85..1.05).contains(&drop),
                    "drop {drop} at geo el {geo_el}"
                );
                checked = true;
                break;
            }
        }
        assert!(checked, "no near-horizon Moon found in 3 days");
    }

    #[test]
    fn moon_az_el_is_plausible_over_a_month() {
        // Elevation must stay within the physically possible band for 40° N
        // (|dec| ≤ ~29° → el ≤ 79°) and the Moon must rise and set.
        let start = 1_800_000_000u64;
        let (mut min, mut max) = (f64::MAX, f64::MIN);
        for k in 0..(30 * 24) {
            let t = UNIX_EPOCH + Duration::from_secs(start + k * 3600);
            let h = Meeus.topocentric(Body::Moon.into(), t, &OBS);
            assert!((0.0..360.0).contains(&h.az_deg));
            min = min.min(h.el_deg);
            max = max.max(h.el_deg);
        }
        assert!(
            max < 80.0 && max > 40.0 && min < -40.0 && min > -80.0,
            "{min} {max}"
        );
    }
}
