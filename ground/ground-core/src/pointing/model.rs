//! The IMU mount model: how the base stands (from a magnetometer spin and a quiet reading), and
//! the map between sky azimuth/elevation and the mount's axis angles.
//!
//! Frames and signs as the sim's (`telescope/host/sim/include/sim/imu.hpp`): world is east,
//! north, up; base is forward, left, up, with forward the direction of azimuth axis angle 0 and
//! up the azimuth axis; tube x points to the sky end, y along the elevation axle, z = x × y.
//! The azimuth axis positive turns the tube clockwise from above, the elevation axis positive
//! raises it. Base tilt is pitch (raising forward, about base left), then roll (raising left,
//! about base forward), after the heading.

use super::PointingError;
use crate::tracker::path::AxisTarget;
use ephemeris::Horizontal;

type Vec3 = [f64; 3];

/// How the mount's base stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orientation {
    /// Heading of base forward (azimuth axis angle 0 as reported), clockwise from true north, in
    /// degrees. An azimuth encoder offset is absorbed here.
    pub base_heading_deg: f64,
    /// Base tilt raising its forward side, in degrees.
    pub base_pitch_deg: f64,
    /// Base tilt raising its left side, in degrees.
    pub base_roll_deg: f64,
    /// True base-frame elevation minus the reported elevation axis angle, in degrees.
    pub el_offset_deg: f64,
}

/// A hard-iron fit from a magnetometer spin about the azimuth axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HardIronFit {
    /// Magnetometer bias in the tube frame, in µT, without its component along the azimuth axis
    /// (unobservable from one spin, taken as 0).
    pub bias_ut: [f64; 3],
    /// The azimuth axis in the tube frame, a unit vector with a positive z (the side of
    /// gravity's reaction for a tube between straight down and straight up).
    pub axis_in_tube: [f64; 3],
    /// RMS distance of the samples from the fitted circle, in µT.
    pub residual_ut: f64,
}

/// Averaged IMU readings with the mount still, and the axis angles they were taken at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuietReading {
    pub accel_g: [f64; 3],
    pub mag_ut: [f64; 3],
    pub az_axis_deg: f64,
    pub el_axis_deg: f64,
}

/// The least azimuth turn the spin must cover, in degrees: a full turn less a margin for noise
/// in the samples' angles about the circle.
const MIN_SPIN_DEG: f64 = 355.0;

/// The fewest spin samples the fit accepts.
const MIN_SPIN_SAMPLES: usize = 8;

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(k: f64, v: Vec3) -> Vec3 {
    [k * v[0], k * v[1], k * v[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(v: Vec3) -> f64 {
    dot(v, v).sqrt()
}

/// `v` scaled to unit length, or `None` for a (near) zero vector.
fn unit(v: Vec3) -> Option<Vec3> {
    let n = norm(v);
    (n > 1e-12 && n.is_finite()).then(|| scale(1.0 / n, v))
}

/// The base's forward, left and up axes in the world frame (east, north, up).
fn base_axes(o: &Orientation) -> [Vec3; 3] {
    let heading = o.base_heading_deg.to_radians();
    let pitch = o.base_pitch_deg.to_radians();
    let roll = o.base_roll_deg.to_radians();
    let forward0 = [heading.sin(), heading.cos(), 0.0];
    let left0 = [-heading.cos(), heading.sin(), 0.0];
    let up0 = [0.0, 0.0, 1.0];
    let forward = add(scale(pitch.cos(), forward0), scale(pitch.sin(), up0));
    let up1 = add(scale(-pitch.sin(), forward0), scale(pitch.cos(), up0));
    let left = add(scale(roll.cos(), left0), scale(roll.sin(), up1));
    let up = add(scale(-roll.sin(), left0), scale(roll.cos(), up1));
    [forward, left, up]
}

/// The tube's x, y and z axes in the base frame at azimuth axis angle `az_deg` and true base
/// elevation `el_deg`.
fn tube_in_base(az_deg: f64, el_deg: f64) -> [Vec3; 3] {
    let az = az_deg.to_radians();
    let el = el_deg.to_radians();
    let level = [az.cos(), -az.sin(), 0.0];
    let up = [0.0, 0.0, 1.0];
    [
        add(scale(el.cos(), level), scale(el.sin(), up)),
        [az.sin(), az.cos(), 0.0],
        add(scale(-el.sin(), level), scale(el.cos(), up)),
    ]
}

/// `deg` in [0, 360).
fn wrap_360(deg: f64) -> f64 {
    let w = deg.rem_euclid(360.0);
    if w >= 360.0 { 0.0 } else { w }
}

/// Where the tube points in the sky at the given axis angles.
pub fn axis_to_sky(o: &Orientation, axis: AxisTarget) -> Horizontal {
    let [forward, left, up] = base_axes(o);
    let az = axis.az_deg.to_radians();
    let el = (axis.el_deg + o.el_offset_deg).to_radians();
    let d = add(
        add(
            scale(el.cos() * az.cos(), forward),
            scale(-el.cos() * az.sin(), left),
        ),
        scale(el.sin(), up),
    );
    Horizontal {
        az_deg: wrap_360(d[0].atan2(d[1]).to_degrees()),
        el_deg: d[2].clamp(-1.0, 1.0).asin().to_degrees(),
    }
}

/// The axis angles that point the tube at `sky`, with the azimuth axis angle the solution
/// nearest `near_az_deg` (the azimuth axis turns without limit). The elevation axis angle is
/// the one with the true base elevation in [-90°, 90°].
pub fn sky_to_axis(o: &Orientation, sky: Horizontal, near_az_deg: f64) -> AxisTarget {
    let [forward, left, up] = base_axes(o);
    let az = sky.az_deg.to_radians();
    let el = sky.el_deg.to_radians();
    let d = [el.cos() * az.sin(), el.cos() * az.cos(), el.sin()];
    let (f, l, u) = (dot(forward, d), dot(left, d), dot(up, d));
    let base_az = (-l).atan2(f).to_degrees();
    AxisTarget {
        az_deg: base_az + 360.0 * ((near_az_deg - base_az) / 360.0).round(),
        el_deg: u.clamp(-1.0, 1.0).asin().to_degrees() - o.el_offset_deg,
    }
}

/// Eigen-decomposition of a symmetric 3×3 matrix by cyclic Jacobi rotations.
///
/// Returns the eigenvalues and the matching unit eigenvectors.
fn symmetric_eigen(mut a: [[f64; 3]; 3]) -> ([f64; 3], [Vec3; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let off = a[0][1].powi(2) + a[0][2].powi(2) + a[1][2].powi(2);
        if off < 1e-30 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            // A ← Jᵀ A J, with J the rotation in the (p, q) plane.
            for row in &mut a {
                let akp = row[p];
                let akq = row[q];
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let apk = a[p][k];
                let aqk = a[q][k];
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for row in &mut v {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let column = |k: usize| [v[0][k], v[1][k], v[2][k]];
    (
        [a[0][0], a[1][1], a[2][2]],
        [column(0), column(1), column(2)],
    )
}

/// Solves `m x = b` for a 3×3 `m` by Cramer's rule, or `None` if `m` is (near) singular.
fn solve3(m: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
    let det = |m: [[f64; 3]; 3]| dot(m[0], cross(m[1], m[2]));
    let d = det(m);
    let scale_ref = m.iter().flatten().map(|x| x.abs()).fold(0.0, f64::max);
    if d.abs() <= 1e-12 * scale_ref.powi(3) || !d.is_finite() {
        return None;
    }
    let mut x = [0.0; 3];
    for (k, xk) in x.iter_mut().enumerate() {
        let mut mk = m;
        for (row, bi) in mk.iter_mut().zip(b) {
            row[k] = bi;
        }
        *xk = det(mk) / d;
    }
    Some(x)
}

/// Fits the hard-iron bias and the azimuth axis from magnetometer samples taken, in order,
/// while the mount turned at least a full turn in azimuth at a fixed elevation.
///
/// The samples trace a circle about the azimuth axis: its plane's normal (the direction of
/// least variance) is the axis, and its centre, less its component along the axis, the bias.
pub fn fit_hard_iron(mag_ut: &[[f64; 3]]) -> Result<HardIronFit, PointingError> {
    if mag_ut.len() < MIN_SPIN_SAMPLES {
        return Err(PointingError::Degenerate("too few spin samples"));
    }
    let n = mag_ut.len() as f64;
    let mean = scale(1.0 / n, mag_ut.iter().fold([0.0; 3], |s, &m| add(s, m)));
    let mut cov = [[0.0; 3]; 3];
    for &m in mag_ut {
        let d = sub(m, mean);
        for (i, row) in cov.iter_mut().enumerate() {
            for (j, c) in row.iter_mut().enumerate() {
                *c += d[i] * d[j] / n;
            }
        }
    }
    let (values, vectors) = symmetric_eigen(cov);
    let smallest = (0..3)
        .min_by(|&i, &j| values[i].total_cmp(&values[j]))
        .unwrap_or(0);
    // The mount puts the azimuth axis at (sin e, 0, cos e) in the tube frame: square to the
    // elevation axle. Drop the fit's y component, which is only noise.
    let [nx, _, nz] = vectors[smallest];
    let mut axis = unit([nx, 0.0, nz]).ok_or(PointingError::Degenerate("no plane in the spin"))?;
    if axis[2] < 0.0 {
        axis = scale(-1.0, axis);
    }

    // An orthonormal basis (p, q) of the circle's plane.
    let helper = if axis[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let p = unit(cross(axis, helper)).ok_or(PointingError::Degenerate("no plane basis"))?;
    let q = cross(axis, p);

    // Algebraic circle fit in the plane: u² + v² = A u + B v + C.
    let uv: Vec<(f64, f64)> = mag_ut
        .iter()
        .map(|&m| {
            let d = sub(m, mean);
            (dot(d, p), dot(d, q))
        })
        .collect();
    let mut normal = [[0.0; 3]; 3];
    let mut rhs = [0.0; 3];
    for &(u, v) in &uv {
        let row = [u, v, 1.0];
        let r2 = u * u + v * v;
        for i in 0..3 {
            for j in 0..3 {
                normal[i][j] += row[i] * row[j];
            }
            rhs[i] += row[i] * r2;
        }
    }
    let [a, b, c] =
        solve3(normal, rhs).ok_or(PointingError::Degenerate("no circle in the spin"))?;
    let (cu, cv) = (a / 2.0, b / 2.0);
    let radius = (c + cu * cu + cv * cv).sqrt();
    if radius.is_nan() || radius <= 1e-6 {
        return Err(PointingError::Degenerate("no circle in the spin"));
    }

    // How far the samples went round the circle, unwrapping consecutive angles.
    let mut turned = 0.0_f64;
    let (mut lo, mut hi) = (0.0_f64, 0.0_f64);
    let mut previous: Option<f64> = None;
    for &(u, v) in &uv {
        let angle = (v - cv).atan2(u - cu);
        if let Some(prev) = previous {
            let mut step = angle - prev;
            if step > std::f64::consts::PI {
                step -= std::f64::consts::TAU;
            } else if step < -std::f64::consts::PI {
                step += std::f64::consts::TAU;
            }
            turned += step;
            lo = lo.min(turned);
            hi = hi.max(turned);
        }
        previous = Some(angle);
    }
    let span_deg = (hi - lo).to_degrees();
    if span_deg < MIN_SPIN_DEG {
        return Err(PointingError::SpinTooShort { span_deg });
    }

    let centre = add(mean, add(scale(cu, p), scale(cv, q)));
    let bias_ut = sub(centre, scale(dot(centre, axis), axis));
    let residual_ut = (uv
        .iter()
        .zip(mag_ut)
        .map(|(&(u, v), &m)| {
            let radial = (u - cu).hypot(v - cv) - radius;
            let along = dot(sub(m, centre), axis);
            radial * radial + along * along
        })
        .sum::<f64>()
        / n)
        .sqrt();
    Ok(HardIronFit {
        bias_ut,
        axis_in_tube: axis,
        residual_ut,
    })
}

/// How the base stands, from the spin's fit and a quiet reading taken at the spin's
/// elevation.
///
/// The axis in the tube frame gives the base-frame elevation during the spin and so the
/// elevation offset; gravity and the bias-corrected field give the tube's attitude in the
/// world; with the tube's known attitude in the base, that gives the base's.
///
/// The bias's component along the azimuth axis, b_a, is unobservable from one spin and taken
/// as 0. It leaves a fixed heading error of about b_a · (the axis's tilt from vertical) / B_h,
/// with B_h the horizontal field: about 0.12° with the sim's default bias and the geared
/// scenario's base tilt. A quiet reading at an elevation other than the spin's tilts the axis
/// (and so b_a's direction) further from vertical, and makes the error larger.
pub fn solve_orientation(
    fit: &HardIronFit,
    spin_el_axis_deg: f64,
    quiet: &QuietReading,
    declination_deg: f64,
) -> Result<Orientation, PointingError> {
    let axis = fit.axis_in_tube;
    let spin_base_el_deg = axis[0].atan2(axis[2]).to_degrees();
    let el_offset_deg = spin_base_el_deg - spin_el_axis_deg;

    // The world's axes in the tube frame.
    let up = unit(quiet.accel_g).ok_or(PointingError::Degenerate("no gravity reading"))?;
    let field = sub(quiet.mag_ut, fit.bias_ut);
    let magnetic_north = unit(sub(field, scale(dot(field, up), up)))
        .ok_or(PointingError::Degenerate("no horizontal field"))?;
    // Magnetic north lies `declination_deg` east of true north, so turn it back westward: a
    // positive right-handed rotation about up.
    let dec = declination_deg.to_radians();
    let north = add(
        scale(dec.cos(), magnetic_north),
        scale(dec.sin(), cross(up, magnetic_north)),
    );
    let east = cross(north, up);

    // The base's axes in the tube frame, then in the world.
    let [tx, ty, tz] = tube_in_base(quiet.az_axis_deg, quiet.el_axis_deg + el_offset_deg);
    let base_in_world = |k: usize| {
        let in_tube = [tx[k], ty[k], tz[k]];
        [dot(east, in_tube), dot(north, in_tube), dot(up, in_tube)]
    };
    let (forward, left, base_up) = (base_in_world(0), base_in_world(1), base_in_world(2));
    Ok(Orientation {
        base_heading_deg: wrap_360(forward[0].atan2(forward[1]).to_degrees()),
        base_pitch_deg: forward[2].clamp(-1.0, 1.0).asin().to_degrees(),
        base_roll_deg: left[2].atan2(base_up[2]).to_degrees(),
        el_offset_deg,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::geometry::{self, Base, Gaussian, MagneticField};

    /// The sim's default hard-iron bias and noise (`scenario.cpp`).
    const BIAS_UT: [f64; 3] = [2.0, -1.5, 1.0];
    const ACCEL_NOISE_G: f64 = 0.002;
    const MAG_NOISE_UT: f64 = 0.3;

    fn tilted() -> Orientation {
        Orientation {
            base_heading_deg: 20.0,
            base_pitch_deg: 1.5,
            base_roll_deg: -1.0,
            el_offset_deg: 3.0,
        }
    }

    fn base_of(o: &Orientation, declination_deg: f64) -> Base {
        Base {
            heading_deg: o.base_heading_deg,
            pitch_deg: o.base_pitch_deg,
            roll_deg: o.base_roll_deg,
            field: MagneticField {
                declination_deg,
                ..MagneticField::default()
            },
        }
    }

    fn az_diff(a: f64, b: f64) -> f64 {
        (a - b + 180.0).rem_euclid(360.0) - 180.0
    }

    /// Angle between two sky directions, in degrees.
    fn separation_deg(a: Horizontal, b: Horizontal) -> f64 {
        let v = |h: Horizontal| {
            let (az, el) = (h.az_deg.to_radians(), h.el_deg.to_radians());
            [el.cos() * az.sin(), el.cos() * az.cos(), el.sin()]
        };
        norm(cross(v(a), v(b))).atan2(dot(v(a), v(b))).to_degrees()
    }

    /// Spin samples: `count` magnetometer readings over `turn_deg` of azimuth at true base
    /// elevation `el_deg`, plus bias and optional noise.
    fn spin(
        base: &Base,
        el_deg: f64,
        turn_deg: f64,
        count: usize,
        bias: Vec3,
        noise: Option<&mut Gaussian>,
    ) -> Vec<Vec3> {
        let mut noise = noise;
        (0..count)
            .map(|i| {
                let az = turn_deg * i as f64 / (count - 1) as f64;
                let m = add(geometry::truth(base, az, el_deg).mag_ut, bias);
                match noise.as_deref_mut() {
                    Some(g) => g.perturb(m, MAG_NOISE_UT),
                    None => m,
                }
            })
            .collect()
    }

    fn in_plane(bias: Vec3, axis: Vec3) -> Vec3 {
        sub(bias, scale(dot(bias, axis), axis))
    }

    #[test]
    fn sky_axis_round_trip_tilted() {
        let o = tilted();
        for az in (0..360).step_by(15) {
            for el in (-10..=85).step_by(5) {
                let sky = Horizontal {
                    az_deg: az as f64,
                    el_deg: el as f64,
                };
                let back = axis_to_sky(&o, sky_to_axis(&o, sky, 0.0));
                assert!(
                    az_diff(back.az_deg, sky.az_deg).abs() < 1e-9,
                    "{sky:?} {back:?}"
                );
                assert!((back.el_deg - sky.el_deg).abs() < 1e-9, "{sky:?} {back:?}");
            }
        }
    }

    #[test]
    fn axis_to_sky_matches_the_sim_geometry() {
        let o = tilted();
        let base = base_of(&o, 0.0);
        for az in (-360..720).step_by(35) {
            for el in (0..=80).step_by(10) {
                let axis = AxisTarget {
                    az_deg: az as f64,
                    el_deg: el as f64,
                };
                let ours = axis_to_sky(&o, axis);
                let sim = geometry::tube_sky(&base, axis.az_deg, axis.el_deg + o.el_offset_deg);
                assert!(
                    separation_deg(ours, sim) < 1e-9,
                    "{axis:?} {ours:?} {sim:?}"
                );
            }
        }
    }

    #[test]
    fn sky_to_axis_picks_nearest_turn() {
        let o = tilted();
        for az in (0..360).step_by(30) {
            let sky = Horizontal {
                az_deg: az as f64,
                el_deg: 40.0,
            };
            let axis = sky_to_axis(&o, sky, 725.0);
            assert!((axis.az_deg - 725.0).abs() <= 180.0, "{axis:?}");
            assert!(separation_deg(axis_to_sky(&o, axis), sky) < 1e-9);
        }
    }

    #[test]
    fn level_base_is_identity_plus_heading() {
        let o = Orientation {
            base_heading_deg: 40.0,
            base_pitch_deg: 0.0,
            base_roll_deg: 0.0,
            el_offset_deg: 0.0,
        };
        let sky = axis_to_sky(
            &o,
            AxisTarget {
                az_deg: 10.0,
                el_deg: 30.0,
            },
        );
        assert!((sky.az_deg - 50.0).abs() < 1e-9, "{sky:?}");
        assert!((sky.el_deg - 30.0).abs() < 1e-9, "{sky:?}");
        let axis = sky_to_axis(
            &o,
            Horizontal {
                az_deg: 350.0,
                el_deg: 60.0,
            },
            0.0,
        );
        assert!((axis.az_deg - -50.0).abs() < 1e-9, "{axis:?}");
        assert!((axis.el_deg - 60.0).abs() < 1e-9, "{axis:?}");
    }

    #[test]
    fn hard_iron_fit_recovers_in_plane_bias() {
        let base = base_of(&tilted(), 6.0);
        let samples = spin(&base, 30.0, 360.0, 361, BIAS_UT, None);
        let fit = fit_hard_iron(&samples).unwrap();
        let axis = geometry::az_axis_in_tube(30.0);
        assert!(norm(sub(fit.axis_in_tube, axis)) < 1e-9, "{fit:?}");
        let error = norm(sub(fit.bias_ut, in_plane(BIAS_UT, axis)));
        assert!(error < 0.05, "{fit:?} error {error}");
        assert!(fit.residual_ut < 0.01, "{fit:?}");
    }

    /// Spin at elevation axis angle 30 and a quiet reading there; `bias` added to every
    /// magnetometer reading.
    fn orient_exact(o: &Orientation, declination_deg: f64, bias: Vec3) -> Orientation {
        let base = base_of(o, declination_deg);
        let spin_el_axis = 30.0;
        let true_el = spin_el_axis + o.el_offset_deg;
        let fit = fit_hard_iron(&spin(&base, true_el, 360.0, 361, bias, None)).unwrap();
        let truth = geometry::truth(&base, 123.0, true_el);
        let quiet = QuietReading {
            accel_g: truth.accel_g,
            mag_ut: add(truth.mag_ut, bias),
            az_axis_deg: 123.0,
            el_axis_deg: spin_el_axis,
        };
        solve_orientation(&fit, spin_el_axis, &quiet, declination_deg).unwrap()
    }

    fn assert_orientation_near(got: &Orientation, want: &Orientation, tol_deg: f64) {
        assert!(
            az_diff(got.base_heading_deg, want.base_heading_deg).abs() < tol_deg
                && (got.base_pitch_deg - want.base_pitch_deg).abs() < tol_deg
                && (got.base_roll_deg - want.base_roll_deg).abs() < tol_deg
                && (got.el_offset_deg - want.el_offset_deg).abs() < tol_deg,
            "got {got:?}, want {want:?}"
        );
    }

    #[test]
    fn solve_orientation_exact_without_noise() {
        let o = tilted();
        // Only the bias's in-plane part is observable from one spin; with no component along
        // the azimuth axis the solution is exact.
        let bias = in_plane(BIAS_UT, geometry::az_axis_in_tube(30.0 + o.el_offset_deg));
        assert_orientation_near(&orient_exact(&o, 6.0, bias), &o, 0.01);
        assert_orientation_near(&orient_exact(&o, -6.0, [0.0; 3]), &o, 0.01);
    }

    #[test]
    fn solve_orientation_with_sim_noise() {
        // The plan's 0.5° is a typical-case budget, so it bounds the 90th percentile over many
        // seeds; the slice's acceptance after Orient is 2°, and a sync removes the residual.
        const SEEDS: u64 = 100;
        let o = tilted();
        let declination = 6.0;
        let base = base_of(&o, declination);
        let spin_el_axis = 30.0;
        let true_el = spin_el_axis + o.el_offset_deg;
        // Per seed, the worst pointing error over the sky.
        let mut per_seed = Vec::with_capacity(SEEDS as usize);
        for seed in 1..=SEEDS {
            let mut worst = 0.0_f64;
            let mut g = Gaussian::new(seed);
            let samples = spin(&base, true_el, 365.0, 360, BIAS_UT, Some(&mut g));
            let fit = fit_hard_iron(&samples).unwrap();
            let truth = geometry::truth(&base, 200.0, true_el);
            let (mut accel, mut mag) = ([0.0; 3], [0.0; 3]);
            for _ in 0..20 {
                accel = add(accel, g.perturb(truth.accel_g, ACCEL_NOISE_G));
                mag = add(mag, g.perturb(add(truth.mag_ut, BIAS_UT), MAG_NOISE_UT));
            }
            let quiet = QuietReading {
                accel_g: scale(1.0 / 20.0, accel),
                mag_ut: scale(1.0 / 20.0, mag),
                az_axis_deg: 200.0,
                el_axis_deg: spin_el_axis,
            };
            let got = solve_orientation(&fit, spin_el_axis, &quiet, declination).unwrap();
            for az in (0..360).step_by(20) {
                for el in (0..=80).step_by(10) {
                    let axis = AxisTarget {
                        az_deg: az as f64,
                        el_deg: el as f64,
                    };
                    let sim = geometry::tube_sky(&base, axis.az_deg, axis.el_deg + o.el_offset_deg);
                    worst = worst.max(separation_deg(axis_to_sky(&got, axis), sim));
                }
            }
            per_seed.push(worst);
        }
        per_seed.sort_by(f64::total_cmp);
        // The 90th percentile: the 90th of 100 sorted values.
        let p90 = per_seed[per_seed.len() * 9 / 10 - 1];
        let max = per_seed[per_seed.len() - 1];
        assert!(
            p90 < 0.5 && max < 1.0,
            "per-seed worst pointing error: p90 {p90:.3}° (bound 0.5°), max {max:.3}° (bound 1.0°)"
        );
    }

    #[test]
    fn fit_refuses_less_than_a_turn() {
        let base = base_of(&tilted(), 6.0);
        let samples = spin(&base, 30.0, 270.0, 271, BIAS_UT, None);
        assert!(matches!(
            fit_hard_iron(&samples),
            Err(PointingError::SpinTooShort { .. })
        ));
        assert!(matches!(
            fit_hard_iron(&samples[..3]),
            Err(PointingError::Degenerate(_))
        ));
    }
}
