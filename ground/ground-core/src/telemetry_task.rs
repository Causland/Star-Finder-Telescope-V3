//! The task that receives telemetry datagrams and publishes them in the session state.

use crate::session::{ReceivedTelemetry, SessionState};
use starfinder_proto::{Message, Telemetry};
use std::net::{IpAddr, SocketAddr};
use std::time::{Duration, SystemTime};
use tokio::net::UdpSocket;
use tokio::sync::watch;
use tokio::task::JoinHandle;

/// Larger than any telemetry message; a bigger datagram is truncated and fails to decode.
const DATAGRAM_BYTES: usize = 2048;

/// Telemetry is taken only from the telescope's IP; the source port does not matter.
pub(crate) fn accepts(source: SocketAddr, telescope_ip: IpAddr) -> bool {
    source.ip() == telescope_ip
}

/// Receives telemetry until aborted. Undecodable datagrams are counted and dropped; the
/// task never ends the session.
pub(crate) fn spawn(
    socket: UdpSocket,
    telescope_ip: IpAddr,
    state: watch::Sender<SessionState>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut buffer = vec![0u8; DATAGRAM_BYTES];
        loop {
            let (length, source) = match socket.recv_from(&mut buffer).await {
                Ok(received) => received,
                Err(_) => {
                    // Transient (e.g. an ICMP error report); do not spin on it.
                    tokio::time::sleep(Duration::from_millis(10)).await;
                    continue;
                }
            };
            if !accepts(source, telescope_ip) {
                continue;
            }
            let received = SystemTime::now();
            match Telemetry::decode(&buffer[..length]) {
                Ok(message) => state.send_modify(|state| {
                    state.telemetry = Some(ReceivedTelemetry { message, received });
                    state.telemetry_count += 1;
                }),
                Err(_) => state.send_modify(|state| state.telemetry_decode_errors += 1),
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_from_other_host_is_ignored() {
        let telescope: IpAddr = "127.0.0.1".parse().unwrap();
        assert!(!accepts("127.0.0.2:1".parse().unwrap(), telescope));
        assert!(accepts("127.0.0.1:5555".parse().unwrap(), telescope));
    }
}
