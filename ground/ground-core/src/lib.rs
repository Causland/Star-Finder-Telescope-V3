//! Ground station core: the session with the telescope (command link, time sync, telemetry).

mod command_task;
pub mod framing;
pub mod session;
mod telemetry_task;
pub mod time_sync;
pub mod tracker;
