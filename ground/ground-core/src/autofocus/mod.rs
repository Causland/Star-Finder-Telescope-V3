//! Autofocus: finds the sharpest focus from the live view. [`sharpness::sharpness`] turns a
//! frame into a number, [`search::Search`] picks the focus angles to measure and finds the
//! peak.

pub mod search;
pub mod sharpness;
