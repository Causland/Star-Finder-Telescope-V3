//! The ground station app: a headless controller that owns the session with the telescope,
//! and the egui pages that render its snapshots.

pub mod app;
pub mod controller;
pub mod sim;
mod sim_sky;
mod times;
