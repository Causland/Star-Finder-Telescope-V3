//! Pointing: the models that turn a sky target into mount axis angles.

pub mod declination;
pub mod model;
pub mod orient;

pub use declination::declination_deg;
pub use orient::{OrientConfig, OrientPhase, Oriented, orient};

use crate::session::SessionError;

#[derive(Debug, thiserror::Error)]
pub enum PointingError {
    #[error("the spin turned {span_deg:.0}° in azimuth; it needs a full turn")]
    SpinTooShort { span_deg: f64 },
    #[error("degenerate IMU readings: {0}")]
    Degenerate(&'static str),
    #[error("no GPS fix")]
    NoGpsFix,
    #[error("the telescope is not idle: {0}")]
    NotIdle(String),
    #[error("the mount was stopped or taken over by something else")]
    Stopped,
    #[error("the telescope faulted: {0}")]
    Fault(String),
    #[error("the IMU readings did not settle in time")]
    Unsettled,
    #[error("{0}")]
    Session(#[from] SessionError),
    #[error("timed out")]
    Timeout,
    #[error("the spin could not be fitted: {0}")]
    Fit(String),
}
