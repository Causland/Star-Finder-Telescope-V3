//! A port of the sim's IMU geometry (`telescope/host/sim/src/imu.cpp`): exact accelerometer
//! and magnetometer vectors in the tube frame for a given base and pose, plus seeded Gaussian
//! noise, so tests can feed the pointing model what the sim's IMU would read.
//!
//! Frames and signs as `telescope/host/sim/include/sim/imu.hpp`: world is east, north, up;
//! base is forward, left, up (forward = azimuth axis angle 0, up = azimuth axis); tube x points
//! to the sky end, y along the elevation axle, z = x × y. Azimuth positive turns the tube
//! clockwise from above; elevation positive raises it. Base tilt is pitch (raising forward)
//! about base left, then roll (raising left) about base forward.

use ephemeris::Horizontal;

pub type Vec3 = [f64; 3];

/// Three axes of one frame, in a parent frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axes {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

/// The Earth's magnetic field at the telescope (the sim's `MagneticField_t`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagneticField {
    /// Total intensity, in µT.
    pub total_ut: f64,
    /// Dip below the horizontal, in degrees; positive points down.
    pub inclination_deg: f64,
    /// Magnetic north from true north, east positive, in degrees.
    pub declination_deg: f64,
}

impl Default for MagneticField {
    fn default() -> Self {
        Self {
            total_ut: 50.0,
            inclination_deg: 65.0,
            declination_deg: 0.0,
        }
    }
}

/// How the mount's base stands, and the field (the geometric part of the sim's `ImuParams_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Base {
    /// Heading of base forward (azimuth axis angle 0), clockwise from true north, in degrees.
    pub heading_deg: f64,
    /// Base tilt raising its forward side, in degrees.
    pub pitch_deg: f64,
    /// Base tilt raising its left side, in degrees.
    pub roll_deg: f64,
    pub field: MagneticField,
}

/// Noise-free sensor vectors in the tube frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TubeVectors {
    /// Gravity's reaction, in g: 1 g toward world up.
    pub accel_g: Vec3,
    /// The Earth's field, in µT.
    pub mag_ut: Vec3,
}

fn scale(k: f64, v: Vec3) -> Vec3 {
    [k * v[0], k * v[1], k * v[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn to_parent(frame: &Axes, v: Vec3) -> Vec3 {
    add(
        add(scale(v[0], frame.x), scale(v[1], frame.y)),
        scale(v[2], frame.z),
    )
}

fn from_parent(frame: &Axes, v: Vec3) -> Vec3 {
    [dot(frame.x, v), dot(frame.y, v), dot(frame.z, v)]
}

/// The base's forward, left and up axes in the world frame (the sim's `baseInWorld`).
pub fn base_in_world(base: &Base) -> Axes {
    let heading = base.heading_deg.to_radians();
    let pitch = base.pitch_deg.to_radians();
    let roll = base.roll_deg.to_radians();

    // Level, turned to the heading.
    let forward0 = [heading.sin(), heading.cos(), 0.0];
    let left0 = [-heading.cos(), heading.sin(), 0.0];
    let up0 = [0.0, 0.0, 1.0];

    // Pitch about left: forward rises toward up.
    let forward1 = add(scale(pitch.cos(), forward0), scale(pitch.sin(), up0));
    let up1 = add(scale(-pitch.sin(), forward0), scale(pitch.cos(), up0));

    // Roll about forward: left rises toward up.
    let left2 = add(scale(roll.cos(), left0), scale(roll.sin(), up1));
    let up2 = add(scale(-roll.sin(), left0), scale(roll.cos(), up1));
    Axes {
        x: forward1,
        y: left2,
        z: up2,
    }
}

/// The tube's axes in the base frame at the given true axis angles (the sim's `tubeInBase`).
pub fn tube_in_base(az_deg: f64, el_deg: f64) -> Axes {
    let az = az_deg.to_radians();
    let el = el_deg.to_radians();
    // Clockwise from above turns forward toward the right, which is -left.
    let level = [az.cos(), -az.sin(), 0.0];
    let axle = [az.sin(), az.cos(), 0.0];
    let up = [0.0, 0.0, 1.0];
    Axes {
        x: add(scale(el.cos(), level), scale(el.sin(), up)),
        y: axle,
        z: add(scale(-el.sin(), level), scale(el.cos(), up)),
    }
}

/// The tube's axes in the world frame (the sim's `tubeInWorld`).
pub fn tube_in_world(base: &Base, az_deg: f64, el_deg: f64) -> Axes {
    let b = base_in_world(base);
    let t = tube_in_base(az_deg, el_deg);
    Axes {
        x: to_parent(&b, t.x),
        y: to_parent(&b, t.y),
        z: to_parent(&b, t.z),
    }
}

/// The noise-free, bias-free vectors in the tube frame (the sim's `ImuModel::truth`).
pub fn truth(base: &Base, az_deg: f64, el_deg: f64) -> TubeVectors {
    let tube = tube_in_world(base, az_deg, el_deg);
    let declination = base.field.declination_deg.to_radians();
    let inclination = base.field.inclination_deg.to_radians();
    let horizontal_ut = base.field.total_ut * inclination.cos();
    let field_ut = [
        horizontal_ut * declination.sin(),
        horizontal_ut * declination.cos(),
        -base.field.total_ut * inclination.sin(),
    ];
    TubeVectors {
        accel_g: from_parent(&tube, [0.0, 0.0, 1.0]),
        mag_ut: from_parent(&tube, field_ut),
    }
}

/// Where the tube's sky end truly points (the sim's `tubeAzimuthDeg` and `tubeElevationDeg`).
pub fn tube_sky(base: &Base, az_deg: f64, el_deg: f64) -> Horizontal {
    let sky = tube_in_world(base, az_deg, el_deg).x;
    let az = sky[0].atan2(sky[1]).to_degrees();
    Horizontal {
        az_deg: if az < 0.0 { az + 360.0 } else { az },
        el_deg: sky[2].clamp(-1.0, 1.0).asin().to_degrees(),
    }
}

/// The azimuth axis (base up) in the tube frame at the given true elevation axis angle.
pub fn az_axis_in_tube(el_deg: f64) -> Vec3 {
    // Base up does not depend on azimuth or on the base's tilt.
    from_parent(&tube_in_base(0.0, el_deg), [0.0, 0.0, 1.0])
}

/// A seeded, deterministic standard-normal source (xorshift64* and Box–Muller), standing in for
/// the sim's Gaussian noise. Equal seeds give equal draws.
pub struct Gaussian {
    state: u64,
    spare: Option<f64>,
}

impl Gaussian {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed.max(1),
            spare: None,
        }
    }

    /// A uniform draw in (0, 1).
    fn uniform(&mut self) -> f64 {
        self.state ^= self.state >> 12;
        self.state ^= self.state << 25;
        self.state ^= self.state >> 27;
        let bits = self.state.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11;
        (bits as f64 + 0.5) / (1u64 << 53) as f64
    }

    /// A standard normal draw.
    pub fn draw(&mut self) -> f64 {
        if let Some(z) = self.spare.take() {
            return z;
        }
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let theta = std::f64::consts::TAU * self.uniform();
        self.spare = Some(r * theta.sin());
        r * theta.cos()
    }

    /// `v` plus independent noise of standard deviation `sigma` per component.
    pub fn perturb(&mut self, v: Vec3, sigma: f64) -> Vec3 {
        [
            v[0] + sigma * self.draw(),
            v[1] + sigma * self.draw(),
            v[2] + sigma * self.draw(),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_base_reads_like_the_sim_doc() {
        // imu.hpp: level base, no bias: accel reads (sin e, 0, cos e) at elevation e.
        let base = Base {
            heading_deg: 30.0,
            ..Base::default()
        };
        let v = truth(&base, 77.0, 25.0);
        let e = 25f64.to_radians();
        for (a, b) in v.accel_g.iter().zip([e.sin(), 0.0, e.cos()]) {
            assert!((a - b).abs() < 1e-12);
        }
        let sky = tube_sky(&base, 77.0, 25.0);
        assert!((sky.az_deg - 107.0).abs() < 1e-9);
        assert!((sky.el_deg - 25.0).abs() < 1e-9);
    }

    #[test]
    fn gaussian_has_unit_spread() {
        let mut g = Gaussian::new(7);
        let n = 20_000;
        let draws: Vec<f64> = (0..n).map(|_| g.draw()).collect();
        let mean = draws.iter().sum::<f64>() / n as f64;
        let var = draws.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / n as f64;
        assert!(mean.abs() < 0.03, "{mean}");
        assert!((var - 1.0).abs() < 0.05, "{var}");
    }
}
