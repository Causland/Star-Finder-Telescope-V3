//! Starts `telescope-sim` as a child process on free ports, for trying the app without
//! hardware.

use crate::sim_sky;
use std::io::{BufRead, BufReader};
use std::net::{SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc;
use std::time::Duration;

const BUILD_COMMAND: &str = "cd telescope && cmake --build build/host --target telescope-sim";

#[derive(Debug)]
pub enum SimError {
    NotFound { build_command: String },
    Start(String),
}

impl std::fmt::Display for SimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SimError::NotFound { build_command } => write!(
                f,
                "telescope-sim not found: build it with `{build_command}`, or set TELESCOPE_SIM"
            ),
            SimError::Start(error) => write!(f, "cannot start telescope-sim: {error}"),
        }
    }
}

impl std::error::Error for SimError {}

/// A running simulator on free ports; killed when dropped.
pub struct SimProcess {
    /// Where the simulator takes commands.
    pub telescope: SocketAddr,
    /// Where it sends telemetry.
    pub telemetry_port: u16,
    /// Where it sends its log lines.
    pub log_port: u16,
    /// Where it sends live view.
    pub live_view_port: u16,
    child: Child,
    // Kept open: the simulator reads commands from it. `show_sky` takes it.
    stdin: Option<ChildStdin>,
    _settings: tempfile::TempDir,
    // Held so the simulator's truth datagrams have somewhere to go.
    _truth: UdpSocket,
}

/// The simulator binary: `TELESCOPE_SIM`, else the host build in the repository.
pub fn find_binary() -> Result<PathBuf, SimError> {
    let binary = std::env::var_os("TELESCOPE_SIM")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../telescope/build/host/sim/telescope-sim"
            ))
        });
    if binary.is_file() {
        Ok(binary)
    } else {
        Err(SimError::NotFound {
            build_command: BUILD_COMMAND.to_string(),
        })
    }
}

/// `N` free loopback UDP ports that differ. Every probe socket is held until every port is
/// read, so the kernel cannot hand out one port twice.
fn free_ports<const N: usize>() -> std::io::Result<[u16; N]> {
    let sockets = (0..N)
        .map(|_| UdpSocket::bind("127.0.0.1:0"))
        .collect::<std::io::Result<Vec<_>>>()?;
    let mut ports = [0; N];
    for (port, socket) in ports.iter_mut().zip(&sockets) {
        *port = socket.local_addr()?.port();
    }
    Ok(ports)
}

impl SimProcess {
    /// Starts the simulator and waits until it reports its command port.
    pub fn start(binary: &Path) -> Result<SimProcess, SimError> {
        if !binary.is_file() {
            return Err(SimError::NotFound {
                build_command: BUILD_COMMAND.to_string(),
            });
        }
        let start = |e: std::io::Error| SimError::Start(e.to_string());
        // The telemetry, log and live-view sockets are released for the app to bind; the truth
        // socket is kept. All four are held until every port is known, so no two share one.
        let truth = UdpSocket::bind("127.0.0.1:0").map_err(start)?;
        let truth_port = truth.local_addr().map_err(start)?.port();
        let [telemetry_port, log_port, live_view_port] = free_ports().map_err(start)?;
        let settings = tempfile::tempdir().map_err(start)?;
        let mut child = Command::new(binary)
            .arg("--port")
            .arg("0")
            // An ephemeral OTA port, so parallel simulators do not collide on 8004.
            .arg("--ota-port")
            .arg("0")
            // Likewise for the capture port and 8006; the capture reply names the one bound.
            .arg("--capture-port")
            .arg("0")
            .arg("--live-view-port")
            .arg(live_view_port.to_string())
            .arg("--telemetry-port")
            .arg(telemetry_port.to_string())
            .arg("--log-port")
            .arg(log_port.to_string())
            .arg("--truth-port")
            .arg(truth_port.to_string())
            .arg("--settings")
            .arg(settings.path().join("settings.txt"))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|e| SimError::Start(format!("{}: {e}", binary.display())))?;
        let stdin = child.stdin.take();
        let stdout = child.stdout.take().expect("stdout is piped");
        // Drain stdout for the simulator's whole life, so a full pipe never blocks it.
        let (port_tx, port_rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(port) = line.strip_prefix("listening on port ")
                    && let Ok(port) = port.trim().parse::<u16>()
                {
                    let _ = port_tx.send(port);
                }
            }
        });
        let port = match port_rx.recv_timeout(Duration::from_secs(10)) {
            Ok(port) => port,
            Err(_) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(SimError::Start(
                    "it did not report its port within 10 s".to_string(),
                ));
            }
        };
        Ok(SimProcess {
            telescope: SocketAddr::from(([127, 0, 0, 1], port)),
            telemetry_port,
            log_port,
            live_view_port,
            child,
            stdin,
            _settings: settings,
            _truth: truth,
        })
    }

    /// From now on the simulated camera sees the sky as it is, instead of a test disk.
    pub fn show_sky(&mut self) {
        if let Some(stdin) = self.stdin.take() {
            sim_sky::feed(stdin);
        }
    }
}

impl Drop for SimProcess {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::free_ports;

    #[test]
    fn the_probed_ports_differ() {
        for _ in 0..200 {
            let [a, b, c] = free_ports().unwrap();
            assert!(a != b && b != c && a != c);
        }
    }
}
