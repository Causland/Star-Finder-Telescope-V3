//! How sharp a live-view frame is.
//!
//! The number is the squared brightness steps of the target, summed, over the square of its
//! light. Losing focus spreads the same light out, so the steps shrink and the light stays;
//! dividing by it keeps a brighter exposure from looking sharper. The number only compares
//! frames of the same target: a small target gives larger values than a large one.

use crate::camera::picture::{Cells, luma, quantile};

/// The target is what stands above the background by this many times the noise.
const LIT_NOISES: f64 = 6.0;
/// A target covers at least this many cells.
const MIN_LIT_CELLS: usize = 4;
/// A step counts when its square is above this many times the noise's.
const STEP_NOISES: f64 = 12.0;

/// The sharpness of a grey picture; `None` when nothing in it stands out.
fn of_luma(luma: &[u8], width: usize, height: usize) -> Option<f64> {
    let cells = Cells::of(luma, width, height);
    if cells.width < 3 || cells.levels.len() < 3 * cells.width {
        return None;
    }
    let noise = cells.noise();
    let background = quantile(cells.levels.clone(), 0.25);
    let lit = cells
        .levels
        .iter()
        .map(|level| level - background)
        .filter(|above| *above > LIT_NOISES * noise);
    let (count, light) = lit.fold((0, 0.0), |(n, sum), above| (n + 1, sum + above));
    if count < MIN_LIT_CELLS {
        return None;
    }
    let steps: f64 = cells
        .squared_steps()
        .filter(|step| *step > STEP_NOISES * noise * noise)
        .sum();
    Some(steps / (light * light))
}

/// The sharpness of a JPEG frame; `None` when nothing in it stands out from the background.
/// An error when it does not decode.
pub fn sharpness(jpeg: &[u8]) -> Result<Option<f64>, String> {
    let picture = luma(jpeg)?;
    Ok(of_luma(&picture.levels, picture.width, picture.height))
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 640;
    const HEIGHT: usize = 480;

    /// A picture whose pixel is `level(distance from the centre)`.
    fn draw(level: impl Fn(f64) -> f64) -> Vec<f64> {
        (0..WIDTH * HEIGHT)
            .map(|i| {
                let x = (i % WIDTH) as f64 - 320.0;
                let y = (i / WIDTH) as f64 - 240.0;
                level(x.hypot(y))
            })
            .collect()
    }

    /// A disk of radius 60 px whose edge is spread over `2 * blur` px.
    fn disk(blur: f64, level: f64) -> Vec<f64> {
        draw(|r| level * ((60.0 + blur - r) / (2.0 * blur)).clamp(0.0, 1.0))
    }

    /// A star of fixed light, `sigma` px wide.
    fn star(sigma: f64) -> Vec<f64> {
        draw(|r| 1000.0 / (sigma * sigma) * (-r * r / (2.0 * sigma * sigma)).exp())
    }

    /// Whole levels over a sky of 10, with uniform noise of up to `noise` either way.
    fn expose(picture: &[f64], noise: f64) -> Vec<u8> {
        let mut state = 1_u64;
        picture
            .iter()
            .map(|level| {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1);
                let random = (state >> 33) as f64 / f64::from(1_u32 << 31) * 2.0 - 1.0;
                (10.0 + level + random * noise).round().clamp(0.0, 255.0) as u8
            })
            .collect()
    }

    fn of(picture: &[f64], noise: f64) -> Option<f64> {
        of_luma(&expose(picture, noise), WIDTH, HEIGHT)
    }

    #[test]
    fn sharpness_falls_as_the_blur_grows() {
        for noise in [0.0, 4.0] {
            for pictures in [
                [1.0, 3.0, 6.0, 12.0].map(|blur| disk(blur, 128.0)),
                [2.0, 3.0, 4.0, 6.0].map(star),
            ] {
                let values = pictures.map(|picture| of(&picture, noise).unwrap());
                assert!(
                    values.is_sorted_by(|sharper, blurred| *sharper > 1.2 * blurred),
                    "noise {noise}: {values:?}"
                );
            }
        }
    }

    #[test]
    fn brightness_is_not_sharpness() {
        let bright = of(&disk(4.0, 200.0), 0.0).unwrap();
        let dim = of(&disk(4.0, 100.0), 0.0).unwrap();
        assert!((dim / bright - 1.0).abs() < 0.05, "{dim} {bright}");
    }

    #[test]
    fn a_picture_with_nothing_in_it_has_none() {
        assert_eq!(of(&draw(|_| 0.0), 0.0), None);
        assert_eq!(of(&draw(|_| 120.0), 0.0), None);
        assert_eq!(of(&draw(|_| 0.0), 4.0), None);
        assert_eq!(of(&draw(|_| 0.0), 12.0), None);
        assert_eq!(of_luma(&[], 0, 0), None);
        assert_eq!(of_luma(&[200; 12], 4, 3), None);
    }

    #[test]
    fn the_border_does_not_count() {
        let mut picture = expose(&disk(4.0, 128.0), 0.0);
        let clean = of_luma(&picture, WIDTH, HEIGHT);
        for y in 0..8 {
            picture[y * WIDTH..y * WIDTH + 128].fill(200);
        }
        assert_eq!(of_luma(&picture, WIDTH, HEIGHT), clean);
    }

    #[test]
    fn a_frame_that_does_not_decode_is_an_error() {
        assert!(sharpness(b"not a picture").is_err());
        assert!(sharpness(&[]).is_err());
    }
}
