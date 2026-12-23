//! The task that receives telemetry datagrams and publishes them in the session state.

use crate::session::{ReceivedTelemetry, SessionState};
use starfinder_proto::{Message, Telemetry};
use std::net::{IpAddr, SocketAddr};
use std::time::{Duration, SystemTime};
use tokio::net::UdpSocket;
use tokio::sync::{broadcast, watch};
use tokio::task::JoinHandle;

/// Larger than any telemetry message; a bigger datagram is truncated and fails to decode.
pub(crate) const DATAGRAM_BYTES: usize = 2048;

/// Telemetry is taken only from the telescope's IP; the source port does not matter.
pub(crate) fn accepts(source: SocketAddr, telescope_ip: IpAddr) -> bool {
    source.ip() == telescope_ip
}

/// A datagram this much older than the telemetry held is taken as a telescope reboot
/// (accepted); anything closer is a reordered datagram (dropped). Reordering on the
/// telescope's Wi-Fi is milliseconds, and a reboot also drops the TCP link.
const REORDER_WINDOW_US: u64 = 1_000_000;

/// Receives telemetry until aborted. Undecodable datagrams and receive errors are counted;
/// the task never ends the session.
pub(crate) fn spawn(
    socket: UdpSocket,
    telescope_ip: IpAddr,
    state: watch::Sender<SessionState>,
    samples: broadcast::Sender<ReceivedTelemetry>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut buffer = vec![0u8; DATAGRAM_BYTES];
        loop {
            let result = socket.recv_from(&mut buffer).await;
            let failed = result.is_err();
            let datagram = match result {
                Ok((length, source)) if accepts(source, telescope_ip) => Ok(&buffer[..length]),
                Ok(_) => continue,
                Err(error) => Err(error),
            };
            let received = SystemTime::now();
            state.send_if_modified(|state| {
                let accepted = state.telemetry_count;
                let changed = apply(state, datagram, received);
                if state.telemetry_count != accepted
                    && let Some(sample) = &state.telemetry
                {
                    // No subscriber is not an error.
                    let _ = samples.send(sample.clone());
                }
                changed
            });
            if failed {
                // Often transient (e.g. an ICMP error report); do not spin on it.
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        }
    })
}

/// Applies one receive outcome to the state; returns whether the state changed.
pub(crate) fn apply(
    state: &mut SessionState,
    datagram: std::io::Result<&[u8]>,
    received: SystemTime,
) -> bool {
    let bytes = match datagram {
        Ok(bytes) => bytes,
        Err(_) => {
            state.telemetry_receive_errors += 1;
            return true;
        }
    };
    let Ok(message) = Telemetry::decode(bytes) else {
        state.telemetry_decode_errors += 1;
        return true;
    };
    if let Some(boot) = &state.telemetry_after_reboot {
        let ceiling = boot
            .to_telescope_us(received)
            .saturating_add(REORDER_WINDOW_US);
        if message.telescope_time_us > ceiling {
            // From before the drop: the telescope has since restarted.
            state.telemetry_out_of_order += 1;
            return true;
        }
        state.telemetry_after_reboot = None;
    }
    if let Some(latest) = &state.telemetry {
        let held = latest.message.telescope_time_us;
        let behind = held.saturating_sub(message.telescope_time_us);
        if behind > 0 && behind < REORDER_WINDOW_US {
            state.telemetry_out_of_order += 1;
            return true;
        }
    }
    state.telemetry = Some(ReceivedTelemetry { message, received });
    state.telemetry_count += 1;
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::session::SessionState;
    use starfinder_proto::Mode;

    fn encoded(time_us: u64) -> Vec<u8> {
        Telemetry {
            telescope_time_us: time_us,
            mode: Mode::Hold as i32,
            ..Default::default()
        }
        .encode_to_vec()
    }

    fn latest_time(state: &SessionState) -> u64 {
        state.telemetry.as_ref().unwrap().message.telescope_time_us
    }

    #[test]
    fn receive_error_is_counted() {
        let mut state = SessionState::new();
        let error = std::io::Error::from(std::io::ErrorKind::ConnectionRefused);
        assert!(apply(&mut state, Err(error), SystemTime::now()));
        assert_eq!(state.telemetry_receive_errors, 1);
        assert_eq!(state.telemetry_count, 0);
    }

    #[test]
    fn late_datagram_does_not_replace_newer_telemetry() {
        let mut state = SessionState::new();
        apply(&mut state, Ok(&encoded(2_000_000)), SystemTime::now());
        apply(&mut state, Ok(&encoded(1_990_000)), SystemTime::now());
        assert_eq!(latest_time(&state), 2_000_000);
        assert_eq!(state.telemetry_count, 1);
        assert_eq!(state.telemetry_out_of_order, 1);
    }

    #[test]
    fn large_backwards_jump_is_taken_as_a_reboot() {
        let mut state = SessionState::new();
        apply(&mut state, Ok(&encoded(5_000_000)), SystemTime::now());
        apply(&mut state, Ok(&encoded(1_000)), SystemTime::now());
        assert_eq!(latest_time(&state), 1_000);
        assert_eq!(state.telemetry_count, 2);
        assert_eq!(state.telemetry_out_of_order, 0);
    }

    #[test]
    fn telemetry_from_other_host_is_ignored() {
        let telescope: IpAddr = "127.0.0.1".parse().unwrap();
        assert!(!accepts("127.0.0.2:1".parse().unwrap(), telescope));
        assert!(accepts("127.0.0.1:5555".parse().unwrap(), telescope));
    }
}
