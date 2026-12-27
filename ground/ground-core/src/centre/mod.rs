//! Centring: finds the target a track follows in the live view and moves it to the middle.
//! [`spot::spot`] finds the target in a frame, [`map::CameraMap`] is how the camera sees moves of
//! the telescope, [`search::places`] says where to look, and [`centre`] does it on a telescope.

pub mod map;
mod run;
pub mod search;
pub mod spot;

pub use run::{CentreError, Centred, Progress, Reach, Steer, SteerError, centre};

/// A shift on the sky, in degrees: `across` as azimuth turns (at the elevation it is made at), and
/// `up` as elevation does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shift {
    pub across: f64,
    pub up: f64,
}
