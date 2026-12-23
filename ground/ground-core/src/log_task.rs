//! The task that receives log datagrams from the telescope and hands them to subscribers.

use crate::session::{ReceivedLogLine, SessionState};
use crate::telemetry_task::{DATAGRAM_BYTES, accepts};
use starfinder_proto::{LogLine, Message};
use std::net::IpAddr;
use std::time::{Duration, SystemTime};
use tokio::net::UdpSocket;
use tokio::sync::{broadcast, watch};
use tokio::task::JoinHandle;

/// Receives log lines until aborted. A datagram that does not decode is counted; the
/// task never ends the session.
pub(crate) fn spawn(
    socket: UdpSocket,
    telescope_ip: IpAddr,
    state: watch::Sender<SessionState>,
    lines: broadcast::Sender<ReceivedLogLine>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut buffer = vec![0u8; DATAGRAM_BYTES];
        loop {
            let (length, source) = match socket.recv_from(&mut buffer).await {
                Ok(received) => received,
                Err(_) => {
                    // Often transient (e.g. an ICMP error report); do not spin on it.
                    tokio::time::sleep(Duration::from_millis(10)).await;
                    continue;
                }
            };
            if !accepts(source, telescope_ip) {
                continue;
            }
            match LogLine::decode(&buffer[..length]) {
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
