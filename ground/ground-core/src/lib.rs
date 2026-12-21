//! Ground station core: the session with the telescope (command link, time sync, telemetry).

mod command_task;
pub mod framing;
pub mod session;
mod telemetry_task;
#[cfg(test)]
mod test_support;
pub mod time_sync;
pub mod tracker;
