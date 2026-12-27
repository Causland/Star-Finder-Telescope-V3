//! Where the target is in a live-view frame.

use crate::camera::picture::{BORDER_PART, Cells, luma, quantile};

/// The target is what stands above the background by this many times the noise...
const LIT_NOISES: f64 = 8.0;
/// ... and by this part of the brightest cell, which leaves out the glare around it.
const LIT_PART: f64 = 0.25;
/// This part of the picture is taken as darker than the background: a Moon may fill most of it.
const BACKGROUND_PART: f64 = 0.1;
/// A single cell may be a broken pixel.
const MIN_CELLS: usize = 2;
/// A target of fewer cells has no shape to go by: its light's middle counts.
const MIN_DISK_CELLS: usize = 60;

/// The target's centre, in parts of the picture's width from its middle: `x` to the right, `y`
/// down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spot {
    pub x: f64,
    pub y: f64,
    /// All of it is in the picture; else the centre is less certain.
    pub whole: bool,
}

#[derive(Clone, Copy)]
struct Point {
    x: f64,
    y: f64,
}

/// A circle, as its centre and the square of its radius.
#[derive(Clone, Copy)]
struct Circle {
    centre: Point,
    radius2: f64,
}

impl Circle {
    fn holds(&self, p: Point) -> bool {
        square(p, self.centre) <= self.radius2 * (1.0 + 1e-9) + 1e-9
    }

    fn across(a: Point, b: Point) -> Circle {
        let centre = Point {
            x: (a.x + b.x) / 2.0,
            y: (a.y + b.y) / 2.0,
        };
        Circle {
            centre,
            radius2: square(a, centre),
        }
    }

    /// Through three points; `None` if they are in line.
    fn through(a: Point, b: Point, c: Point) -> Option<Circle> {
        let (bx, by, cx, cy) = (b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y);
        let d = 2.0 * (bx * cy - by * cx);
        if d.abs() < 1e-9 {
            return None;
        }
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        let centre = Point {
            x: a.x + (cy * b2 - by * c2) / d,
            y: a.y + (bx * c2 - cx * b2) / d,
        };
        Some(Circle {
            centre,
            radius2: square(a, centre),
        })
    }
}

fn square(a: Point, b: Point) -> f64 {
    (a.x - b.x).powi(2) + (a.y - b.y).powi(2)
}

/// The smallest circle around `points`. The lit part of the Moon reaches both ends of a diameter,
/// so this is the Moon's own edge, except for a crescent too thin at its ends to show there.
fn smallest_circle(points: &[Point]) -> Option<Circle> {
    let mut circle = Circle {
        centre: *points.first()?,
        radius2: 0.0,
    };
    for (i, &a) in points.iter().enumerate() {
        if circle.holds(a) {
            continue;
        }
        circle = Circle {
            centre: a,
            radius2: 0.0,
        };
        for (j, &b) in points[..i].iter().enumerate() {
            if circle.holds(b) {
                continue;
            }
            circle = Circle::across(a, b);
            for &c in &points[..j] {
                if !circle.holds(c) {
                    circle = Circle::through(a, b, c).unwrap_or(circle);
                }
            }
        }
    }
    Some(circle)
}

/// The corners of the tightest outline around `points` without a dent: of a crescent's edge, the
/// outer side.
fn outline(points: &[Point]) -> Vec<Point> {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let half = |points: &mut dyn Iterator<Item = Point>| {
        let mut chain: Vec<Point> = Vec::new();
        for p in points {
            while let [.., a, b] = chain[..]
                && (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) <= 0.0
            {
                chain.pop();
            }
            chain.push(p);
        }
        chain.pop();
        chain
    };
    let mut corners = half(&mut sorted.iter().copied());
    corners.extend(half(&mut sorted.iter().rev().copied()));
    corners
}

/// The circle that `edge`, the edge of what is lit, follows best. Part of the edge may be the
/// border between day and night, and part may be missing.
fn disk_of(edge: &[Point], whole: bool, largest: f64) -> Option<Circle> {
    let around = if whole { smallest_circle(edge) } else { None };
    let on = |circle: &Circle| {
        let radius = circle.radius2.sqrt();
        edge.iter()
            .filter(|&&p| (square(p, circle.centre).sqrt() - radius).abs() <= 1.0)
            .count()
    };
    [around, fitted_circle(edge), fitted_circle(&outline(edge))]
        .into_iter()
        .flatten()
        .filter(|circle| circle.radius2 < largest * largest)
        .max_by_key(on)
}

/// The circle that fits `points` best.
fn fitted_circle(points: &[Point]) -> Option<Circle> {
    let n = points.len().max(1) as f64;
    let mean = |of: &dyn Fn(&Point) -> f64| points.iter().map(of).sum::<f64>() / n;
    let (mx, my) = (mean(&|p| p.x), mean(&|p| p.y));
    let (u, v) = (move |p: &Point| p.x - mx, move |p: &Point| p.y - my);
    let (uu, vv, uv) = (
        mean(&|p| u(p) * u(p)),
        mean(&|p| v(p) * v(p)),
        mean(&|p| u(p) * v(p)),
    );
    let r2 = move |p: &Point| u(p).powi(2) + v(p).powi(2);
    let (ur, vr) = (mean(&|p| u(p) * r2(p)) / 2.0, mean(&|p| v(p) * r2(p)) / 2.0);
    let det = uu * vv - uv * uv;
    if det <= 1e-6 * (uu + vv).powi(2) {
        return None; // Nearly a straight line.
    }
    let (cu, cv) = ((ur * vv - vr * uv) / det, (vr * uu - ur * uv) / det);
    Some(Circle {
        centre: Point {
            x: mx + cu,
            y: my + cv,
        },
        radius2: cu * cu + cv * cv + uu + vv,
    })
}

/// The connected lit cells that hold the most light, and that light.
fn brightest_group(levels: &[f64], width: usize, dark: f64, limit: f64) -> Vec<usize> {
    let height = levels.len() / width;
    let mut seen: Vec<bool> = levels.iter().map(|level| *level <= limit).collect();
    let mut best = (0.0, Vec::new());
    for start in 0..levels.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut group = vec![start];
        let mut next = 0;
        while next < group.len() {
            let (x, y) = (group[next] % width, group[next] / width);
            next += 1;
            for ny in y.saturating_sub(1)..=(y + 1).min(height - 1) {
                for nx in x.saturating_sub(1)..=(x + 1).min(width - 1) {
                    let at = ny * width + nx;
                    if !seen[at] {
                        seen[at] = true;
                        group.push(at);
                    }
                }
            }
        }
        let light: f64 = group.iter().map(|&i| levels[i] - dark).sum();
        if group.len() >= MIN_CELLS && light > best.0 {
            best = (light, group);
        }
    }
    best.1
}

/// The target in a grey picture; `None` when nothing stands out, or it fills the picture.
fn of_luma(luma: &[u8], width: usize, height: usize) -> Option<Spot> {
    let cells = Cells::of(luma, width, height);
    let (columns, levels) = (cells.width, &cells.levels);
    if columns < 3 || levels.len() < 3 * columns {
        return None;
    }
    let dark = quantile(levels.clone(), BACKGROUND_PART);
    let peak = levels.iter().copied().fold(dark, f64::max) - dark;
    let limit = dark + (LIT_NOISES * cells.noise()).max(LIT_PART * peak);
    let group = brightest_group(levels, columns, dark, limit);
    if group.is_empty() {
        return None;
    }

    let rows = levels.len() / columns;
    let point = |i: usize| Point {
        x: (i % columns) as f64,
        y: (i / columns) as f64,
    };
    let at_border = |i: usize| {
        let (x, y) = (i % columns, i / columns);
        x == 0 || y == 0 || x == columns - 1 || y == rows - 1
    };
    let whole = !group.iter().any(|&i| at_border(i));
    let light: f64 = group.iter().map(|&i| levels[i] - dark).sum();
    let middle = |of: fn(Point) -> f64| {
        let sum: f64 = group
            .iter()
            .map(|&i| of(point(i)) * (levels[i] - dark))
            .sum();
        sum / light
    };
    let mut centre = Point {
        x: middle(|p| p.x),
        y: middle(|p| p.y),
    };
    if group.len() >= MIN_DISK_CELLS {
        let mut lit = vec![false; levels.len()];
        group.iter().for_each(|&i| lit[i] = true);
        // The target's own edge: not where the picture cuts it.
        let edge: Vec<Point> = group
            .iter()
            .filter(|&&i| {
                !at_border(i)
                    && [i - 1, i + 1, i - columns, i + columns]
                        .iter()
                        .any(|&n| !lit[n])
            })
            .map(|&i| point(i))
            .collect();
        if edge.is_empty() {
            return None;
        }
        centre = disk_of(&edge, whole, (2 * columns) as f64).map_or(centre, |disk| disk.centre);
    }

    // A cell is 2 × 2 pixels, after the border.
    let pixel = |cell: f64, size: usize| (size / BORDER_PART) as f64 + 2.0 * cell + 0.5;
    let part = |cell: f64, size: usize| (pixel(cell, size) - size as f64 / 2.0) / width as f64;
    Some(Spot {
        x: part(centre.x, width),
        y: part(centre.y, height),
        whole,
    })
}

/// The target in a JPEG frame; `None` when nothing stands out from the background. An error when
/// the frame does not decode.
pub fn spot(jpeg: &[u8]) -> Result<Option<Spot>, String> {
    let picture = luma(jpeg)?;
    Ok(of_luma(&picture.levels, picture.width, picture.height))
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 640;
    const HEIGHT: usize = 480;

    /// A picture whose pixel (x, y from the middle) is `level(x, y)` over a sky of 10, with
    /// uniform noise of up to `noise` either way.
    fn draw(noise: f64, level: impl Fn(f64, f64) -> f64) -> Vec<u8> {
        let mut state = 1_u64;
        (0..WIDTH * HEIGHT)
            .map(|i| {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1);
                let random = (state >> 33) as f64 / f64::from(1_u32 << 31) * 2.0 - 1.0;
                let (x, y) = ((i % WIDTH) as f64 - 320.0, (i / WIDTH) as f64 - 240.0);
                (10.0 + level(x, y) + random * noise)
                    .round()
                    .clamp(0.0, 255.0) as u8
            })
            .collect()
    }

    fn disk(x0: f64, y0: f64, radius: f64) -> impl Fn(f64, f64) -> f64 {
        move |x, y| 180.0 * f64::from((x - x0).hypot(y - y0) <= radius)
    }

    /// Asserts that the spot is within `tolerance` pixels of (x, y).
    #[track_caller]
    fn expect(picture: &[u8], x: f64, y: f64, tolerance: f64, whole: bool) {
        let spot = of_luma(picture, WIDTH, HEIGHT).expect("a spot");
        let (sx, sy) = (spot.x * 640.0, spot.y * 640.0);
        assert!(
            (sx - x).hypot(sy - y) <= tolerance,
            "({sx:.1}, {sy:.1}), not ({x}, {y})"
        );
        assert_eq!(spot.whole, whole);
    }

    #[test]
    fn finds_a_disk() {
        for noise in [0.0, 6.0] {
            expect(
                &draw(noise, disk(-120.0, 80.0, 66.0)),
                -120.0,
                80.0,
                1.5,
                true,
            );
        }
    }

    #[test]
    fn finds_the_moons_centre_at_every_phase() {
        // The terminator is half an ellipse, `k` radii from the middle: 0.9 is a thin crescent,
        // 0 a half Moon, -0.5 a gibbous one.
        for k in [0.8, 0.3, 0.0, -0.5] {
            let moon = move |x: f64, y: f64| {
                let (x, y) = (x - 60.0, y + 40.0);
                let half = (66.0_f64.powi(2) - y * y).max(0.0).sqrt();
                180.0 * f64::from(x <= half && x >= k * half && half > 0.0)
            };
            expect(&draw(4.0, moon), 60.0, -40.0, 4.0, true);
        }
    }

    #[test]
    fn finds_a_star() {
        let star = |x: f64, y: f64| {
            let r2 = (x - 31.0).powi(2) + (y + 77.0).powi(2);
            150.0 * (-r2 / 4.0).exp()
        };
        expect(&draw(4.0, star), 31.0, -77.0, 1.0, true);
    }

    #[test]
    fn a_disk_cut_by_the_edge_still_has_its_centre() {
        // The part that counts ends 280 px from the middle.
        expect(&draw(4.0, disk(270.0, 20.0, 66.0)), 270.0, 20.0, 6.0, false);
        expect(
            &draw(4.0, disk(-300.0, 0.0, 66.0)),
            -300.0,
            0.0,
            12.0,
            false,
        );
        // A Moon larger than the picture is high.
        expect(
            &draw(4.0, disk(120.0, 60.0, 260.0)),
            120.0,
            60.0,
            6.0,
            false,
        );
    }

    #[test]
    fn the_brightest_of_several_counts() {
        let (moon, star) = (disk(100.0, 0.0, 40.0), disk(-100.0, 0.0, 3.0));
        expect(
            &draw(4.0, |x, y| moon(x, y) + star(x, y)),
            100.0,
            0.0,
            1.5,
            true,
        );
    }

    #[test]
    fn a_picture_with_nothing_in_it_has_none() {
        for noise in [0.0, 4.0, 12.0] {
            assert_eq!(of_luma(&draw(noise, |_, _| 0.0), WIDTH, HEIGHT), None);
        }
        // A broken pixel; and a Moon that fills the picture, which has no edge to go by.
        let pixel = |x: f64, y: f64| 200.0 * f64::from(x == 10.0 && y == 10.0);
        assert_eq!(of_luma(&draw(0.0, pixel), WIDTH, HEIGHT), None);
        assert_eq!(of_luma(&draw(0.0, |_, _| 200.0), WIDTH, HEIGHT), None);
        assert_eq!(of_luma(&[], 0, 0), None);
    }

    #[test]
    fn a_broken_frame_is_an_error() {
        assert!(spot(&[1, 2, 3]).is_err());
    }
}
