//! Live-view frames as levels: decoding, and the numbers the ground station's measurements on
//! pictures share.

use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::bytestream::ZCursor;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;

/// The border left out on every side is the picture's size over this.
pub(crate) const BORDER_PART: usize = 16;
/// The noise is taken as at least this, in levels: JPEG hides a smaller one.
const MIN_NOISE: f64 = 0.5;

/// A grey picture, row by row.
pub(crate) struct Luma {
    pub levels: Vec<u8>,
    pub width: usize,
    pub height: usize,
}

/// Decodes a JPEG frame's brightness.
pub(crate) fn luma(jpeg: &[u8]) -> Result<Luma, String> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
    let levels = decoder.decode().map_err(|error| error.to_string())?;
    let (width, height) = decoder.dimensions().ok_or("no dimensions")?;
    if levels.len() != width * height {
        return Err("unexpected pixel format".into());
    }
    Ok(Luma {
        levels,
        width,
        height,
    })
}

/// The part of the picture that counts, each cell the mean of 2 × 2 pixels.
pub(crate) struct Cells {
    pub width: usize,
    pub levels: Vec<f64>,
}

impl Cells {
    pub fn of(luma: &[u8], width: usize, height: usize) -> Cells {
        let (left, top) = (width / BORDER_PART, height / BORDER_PART);
        let columns = width.saturating_sub(2 * left) / 2;
        let rows = height.saturating_sub(2 * top) / 2;
        let pixel = |x: usize, y: usize| f64::from(luma[(top + y) * width + left + x]);
        let levels = (0..rows * columns)
            .map(|i| {
                let (x, y) = (2 * (i % columns), 2 * (i / columns));
                (pixel(x, y) + pixel(x + 1, y) + pixel(x, y + 1) + pixel(x + 1, y + 1)) / 4.0
            })
            .collect();
        Cells {
            width: columns,
            levels,
        }
    }

    /// The square of the brightness step at every cell inside the edge.
    pub fn squared_steps(&self) -> impl Iterator<Item = f64> {
        let (width, levels) = (self.width, &self.levels);
        (width..levels.len().saturating_sub(width))
            .filter(move |i| (1..width - 1).contains(&(i % width)))
            .map(move |i| {
                let across = (levels[i + 1] - levels[i - 1]) / 2.0;
                let down = (levels[i + width] - levels[i - width]) / 2.0;
                across * across + down * down
            })
    }

    /// The standard deviation of the noise, from the usual step between neighbours.
    pub fn noise(&self) -> f64 {
        let steps = self
            .levels
            .windows(2)
            .map(|pair| (pair[1] - pair[0]).abs())
            .collect();
        // The median of the difference of two normal values is 0.954 deviations.
        (quantile(steps, 0.5) / 0.954).max(MIN_NOISE)
    }
}

/// The value that `part` of `values` lie below; `values` is not empty.
pub(crate) fn quantile(mut values: Vec<f64>, part: f64) -> f64 {
    let at = ((values.len() - 1) as f64 * part) as usize;
    *values.select_nth_unstable_by(at, f64::total_cmp).1
}
