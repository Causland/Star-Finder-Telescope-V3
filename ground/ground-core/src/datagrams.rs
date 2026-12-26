//! The telescope's UDP datagrams, as the telemetry, log and live-view tasks receive them.

use std::net::{IpAddr, SocketAddr};
use std::time::Duration;
use tokio::net::UdpSocket;

/// Larger than any datagram the telescope sends; a bigger one is truncated and fails to decode.
const DATAGRAM_BYTES: usize = 2048;

/// How long to wait after a failed receive. It is often transient (e.g. an ICMP error report);
/// this keeps the task from spinning on it.
const ERROR_PAUSE: Duration = Duration::from_millis(10);

/// Datagrams are taken only from the telescope's IP; the source port does not matter.
fn accepts(source: SocketAddr, telescope_ip: IpAddr) -> bool {
    source.ip() == telescope_ip
}

/// A socket the telescope sends to.
pub(crate) struct Datagrams {
    socket: UdpSocket,
    telescope_ip: IpAddr,
    buffer: Vec<u8>,
    /// The last receive failed, so the next one waits `ERROR_PAUSE` first.
    failed: bool,
}

impl Datagrams {
    pub fn new(socket: UdpSocket, telescope_ip: IpAddr) -> Self {
        Datagrams {
            socket,
            telescope_ip,
            buffer: vec![0; DATAGRAM_BYTES],
            failed: false,
        }
    }

    /// The next datagram from the telescope; those of other hosts are skipped. After an error
    /// the caller just asks for the next one.
    pub async fn next(&mut self) -> std::io::Result<&[u8]> {
        if std::mem::take(&mut self.failed) {
            tokio::time::sleep(ERROR_PAUSE).await;
        }
        loop {
            match self.socket.recv_from(&mut self.buffer).await {
                Ok((length, source)) if accepts(source, self.telescope_ip) => {
                    return Ok(&self.buffer[..length]);
                }
                Ok(_) => {}
                Err(error) => {
                    self.failed = true;
                    return Err(error);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn datagrams_from_other_hosts_are_ignored() {
        let telescope: IpAddr = "127.0.0.1".parse().unwrap();
        assert!(!accepts("127.0.0.2:1".parse().unwrap(), telescope));
        assert!(accepts("127.0.0.1:5555".parse().unwrap(), telescope));
    }
}
