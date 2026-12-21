//! Runs `telescope-sim` for an end-to-end test.

use ground_core::session::SessionState;
use std::io::{BufRead, BufReader};
use std::net::{SocketAddr, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::time::Duration;
use tokio::sync::watch;

const BUILD_HINT: &str = "build it with `cd telescope && cmake --build build/host --target telescope-sim`, or set TELESCOPE_SIM";

/// A running simulator on free ports; killed when dropped.
pub struct SimProcess {
    pub command: SocketAddr,
    child: Child,
    _settings: tempfile::TempDir,
    _truth: UdpSocket,
}

impl SimProcess {
    /// Starts the simulator and returns it with the bound telemetry socket it sends to.
    /// Panics (never skips) when the binary is missing.
    pub fn start() -> (SimProcess, UdpSocket) {
        let binary = std::env::var_os("TELESCOPE_SIM")
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                PathBuf::from(concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../telescope/build/host/sim/telescope-sim"
                ))
            });
        assert!(
            binary.is_file(),
            "telescope-sim not found at {}: {BUILD_HINT}",
            binary.display()
        );

        let telemetry = UdpSocket::bind("127.0.0.1:0").unwrap();
        let truth = UdpSocket::bind("127.0.0.1:0").unwrap();
        let settings = tempfile::tempdir().unwrap();
        let mut child = Command::new(&binary)
            .arg("--port")
            .arg("0")
            .arg("--telemetry-port")
            .arg(telemetry.local_addr().unwrap().port().to_string())
            .arg("--truth-port")
            .arg(truth.local_addr().unwrap().port().to_string())
            .arg("--settings")
            .arg(settings.path().join("settings.txt"))
            // Kept open: the simulator reads scenario events and fault commands from it.
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap_or_else(|e| panic!("cannot start {}: {e}", binary.display()));

        // Drain stdout for the simulator's whole life, so a full pipe never blocks it.
        let stdout = child.stdout.take().unwrap();
        let (port_tx, port_rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(port) = line.strip_prefix("listening on port ") {
                    let _ = port_tx.send(port.trim().parse::<u16>().unwrap());
                }
            }
        });
        let port = match port_rx.recv_timeout(Duration::from_secs(10)) {
            Ok(port) => port,
            Err(_) => {
                let _ = child.kill();
                let _ = child.wait();
                panic!("telescope-sim did not report its port within 10 s");
            }
        };
        let sim = SimProcess {
            command: SocketAddr::from(([127, 0, 0, 1], port)),
            child,
            _settings: settings,
            _truth: truth,
        };
        (sim, telemetry)
    }

    pub fn kill(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for SimProcess {
    fn drop(&mut self) {
        self.kill();
    }
}

/// Waits until `f` holds for the session state; panics with the last state on timeout.
pub async fn wait_for(
    rx: &mut watch::Receiver<SessionState>,
    timeout: Duration,
    f: impl Fn(&SessionState) -> bool,
) -> SessionState {
    let matched = tokio::time::timeout(timeout, rx.wait_for(|s| f(s)))
        .await
        .map(|result| result.map(|state| state.clone()));
    match matched {
        Ok(Ok(state)) => state,
        _ => panic!(
            "state did not match within {timeout:?}; last: {:#?}",
            *rx.borrow()
        ),
    }
}
