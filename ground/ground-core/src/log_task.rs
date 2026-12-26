//! The task that receives log datagrams from the telescope and hands them to subscribers.

use crate::datagrams::Datagrams;
use crate::session::{ReceivedLogLine, SessionState};
use starfinder_proto::{LogLine, Message};
use std::time::SystemTime;
use tokio::sync::{broadcast, watch};
use tokio::task::JoinHandle;

/// Receives log lines until aborted. A datagram that does not decode is counted; the
/// task never ends the session.
pub(crate) fn spawn(
    mut datagrams: Datagrams,
    state: watch::Sender<SessionState>,
    lines: broadcast::Sender<ReceivedLogLine>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        loop {
            let Ok(datagram) = datagrams.next().await else {
                continue;
            };
            match LogLine::decode(datagram) {
                Ok(line) => {
                    // No subscriber is not an error.
                    let _ = lines.send(ReceivedLogLine {
                        text: line.text,
                        truncated: line.truncated,
                        received: SystemTime::now(),
                    });
                }
                Err(_) => state.send_modify(|state| state.log_decode_errors += 1),
            }
        }
    })
}
