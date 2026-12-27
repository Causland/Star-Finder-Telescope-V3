//! Ground station core: the session with the telescope (command link, time sync, telemetry, logs).

pub mod autofocus;
pub mod camera;
pub mod centre;
mod command_task;
pub mod config_fields;
pub mod config_file;
mod datagrams;
pub mod focus;
pub mod framing;
mod log_task;
pub mod ota;
pub mod pointing;
pub mod session;
pub mod telemetry_store;
mod telemetry_task;
#[cfg(any(test, feature = "test-support"))]
#[doc(hidden)]
pub mod test_support;
pub mod time_sync;
pub mod tracker;
