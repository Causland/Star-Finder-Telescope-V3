//! Ground station core: the session with the telescope (command link, time sync, telemetry).

mod command_task;
pub mod framing;
pub mod session;
pub mod time_sync;
