//! Pointing: the models that turn a sky target into mount axis angles.

pub mod declination;
pub mod model;

pub use declination::declination_deg;

#[derive(Debug, thiserror::Error)]
pub enum PointingError {
    #[error("the spin turned {span_deg:.0}° in azimuth; it needs a full turn")]
    SpinTooShort { span_deg: f64 },
    #[error("degenerate IMU readings: {0}")]
    Degenerate(&'static str),
}
