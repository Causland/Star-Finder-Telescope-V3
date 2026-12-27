//! How the camera sees moves of the telescope: turned by some angle, perhaps mirrored (a star
//! diagonal does that), and at some scale. None of the three is known; a few looks at the same
//! target from different places give them.

use super::Shift;

/// Where the target was in the picture with the telescope `at` a shift from where it started.
#[derive(Clone, Copy, Debug)]
pub struct Look {
    pub at: Shift,
    /// In parts of the picture's width from its middle, right and down.
    pub x: f64,
    pub y: f64,
    /// How much the look counts in a fit.
    pub weight: f64,
}

/// `picture = turn · shift + middle` in complex numbers, with the shift's `up` negated if mirrored.
#[derive(Clone, Copy, Debug)]
pub struct CameraMap {
    turn: (f64, f64),
    middle: (f64, f64),
    /// ±1: what `up` is multiplied by.
    hand: f64,
    /// The root mean square distance of the looks from the map, in picture widths.
    pub residual: f64,
}

impl CameraMap {
    /// The map that fits `looks` best; `None` if they were all made from one place. Two places
    /// leave open whether the picture is mirrored, as do places in one line.
    pub fn fit(looks: &[Look]) -> Option<CameraMap> {
        [1.0, -1.0]
            .into_iter()
            .filter_map(|hand| Self::fit_with(looks, hand))
            .min_by(|a, b| a.residual.total_cmp(&b.residual))
    }

    fn fit_with(looks: &[Look], hand: f64) -> Option<CameraMap> {
        let total: f64 = looks.iter().map(|look| look.weight).sum();
        let mean = |of: &dyn Fn(&Look) -> f64| {
            looks.iter().map(|look| look.weight * of(look)).sum::<f64>() / total
        };
        let (a, b) = (mean(&|l| l.at.across), mean(&|l| hand * l.at.up));
        let (x, y) = (mean(&|l| l.x), mean(&|l| l.y));
        let parts = |l: &Look| (l.at.across - a, hand * l.at.up - b, l.x - x, l.y - y);
        let spread = mean(&|l| {
            let (a, b, _, _) = parts(l);
            a * a + b * b
        });
        if spread.is_nan() || spread <= 1e-9 {
            return None;
        }
        let re = mean(&|l| {
            let (a, b, x, y) = parts(l);
            a * x + b * y
        }) / spread;
        let im = mean(&|l| {
            let (a, b, x, y) = parts(l);
            a * y - b * x
        }) / spread;
        let mut map = CameraMap {
            turn: (re, im),
            middle: (x - (re * a - im * b), y - (re * b + im * a)),
            hand,
            residual: 0.0,
        };
        map.residual = mean(&|l| {
            let (x, y) = map.picture(l.at);
            (x - l.x).powi(2) + (y - l.y).powi(2)
        })
        .sqrt();
        Some(map)
    }

    /// Where the target is in the picture from `at`.
    fn picture(&self, at: Shift) -> (f64, f64) {
        let ((re, im), (a, b)) = (self.turn, (at.across, self.hand * at.up));
        (
            re * a - im * b + self.middle.0,
            re * b + im * a + self.middle.1,
        )
    }

    /// Picture widths for each degree on the sky.
    pub fn scale(&self) -> f64 {
        self.turn.0.hypot(self.turn.1)
    }

    /// Where the telescope has to go for the target seen by `look` to be in the middle.
    pub fn centring(&self, look: &Look) -> Shift {
        let ((re, im), scale2) = (self.turn, self.scale().powi(2));
        // −picture / turn
        let (a, b) = (
            -(look.x * re + look.y * im) / scale2,
            -(look.y * re - look.x * im) / scale2,
        );
        Shift {
            across: look.at.across + a,
            up: look.at.up + self.hand * b,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a camera turned by `turn_deg` that sees `width_deg` sees from `at`, the target being
    /// centred from `target`.
    fn look(
        at: (f64, f64),
        target: (f64, f64),
        turn_deg: f64,
        mirrored: bool,
        width_deg: f64,
    ) -> Look {
        let (mut right, up) = (target.0 - at.0, target.1 - at.1);
        if mirrored {
            right = -right;
        }
        let (sin, cos) = turn_deg.to_radians().sin_cos();
        Look {
            at: Shift {
                across: at.0,
                up: at.1,
            },
            x: (right * cos + up * sin) / width_deg,
            y: -(up * cos - right * sin) / width_deg,
            weight: 1.0,
        }
    }

    #[test]
    fn three_looks_tell_how_the_camera_sits() {
        let target = (0.4, -0.3);
        for mirrored in [false, true] {
            for turn_deg in [0.0, 37.0, 90.0, 200.0] {
                for width_deg in [0.5, 2.4] {
                    let looks = [(0.0, 0.0), (0.2, 0.0), (0.2, 0.2)]
                        .map(|at| look(at, target, turn_deg, mirrored, width_deg));
                    let map = CameraMap::fit(&looks).unwrap();
                    assert!((map.scale() * width_deg - 1.0).abs() < 1e-9);
                    assert!(map.residual < 1e-9);
                    let to = map.centring(&looks[0]);
                    let off = (to.across - target.0).hypot(to.up - target.1);
                    assert!(off < 1e-9, "{mirrored} {turn_deg} {width_deg}: {to:?}");
                }
            }
        }
    }

    #[test]
    fn a_target_that_does_not_move_gives_no_scale() {
        let mut looks =
            [(0.0, 0.0), (0.2, 0.0), (0.2, 0.2)].map(|at| look(at, (0.4, -0.3), 0.0, false, 2.4));
        for l in &mut looks {
            (l.x, l.y) = (0.1, 0.1);
        }
        assert!(CameraMap::fit(&looks).unwrap().scale() < 1e-9);
        assert!(CameraMap::fit(&looks[..1]).is_none());
    }
}
