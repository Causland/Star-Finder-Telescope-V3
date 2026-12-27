//! Autofocus: finds the sharpest focus from the live view. [`sharpness::sharpness`] turns a
//! frame into a number, [`search::Search`] picks the focus angles to measure and finds the
//! peak, and [`autofocus`] does both on a telescope.

mod run;
pub mod search;
pub mod sharpness;

pub use run::{AutofocusError, Focused, Progress, autofocus};
