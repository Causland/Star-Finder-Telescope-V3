//! Runs `telescope-sim` for an end-to-end test.

use ground_core::session::SessionState;
use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;
use tokio::sync::watch;

const BUILD_HINT: &str = "build it with `cd telescope && cmake --build build/host --target telescope-sim`, or set TELESCOPE_SIM";

/// What a simulator starts with besides its defaults.
#[derive(Clone, Debug, Default)]
pub struct SimOptions {
    /// The scenario file's contents (`telescope/host/sim/src/scenario.cpp`); none for the
    /// defaults.
    pub scenario: Option<String>,
    /// The settings file's contents: a protobuf-encoded `Config`, as the firmware saves it
    /// (`telescope/host/sim/src/file_settings_store.cpp`); none for nothing stored.
    pub settings: Option<Vec<u8>>,
    /// Send telemetry to this existing port instead of a socket of its own: a restarted
    /// simulator reaches the session that is already bound there (see
    /// [`SimProcess::restart_to`]).
    pub telemetry_port: Option<u16>,
    /// Send log lines to this port at the session's address (`--log-port`); none turns
    /// them off, so a test that does not read logs never sends to the real port 8002.
    pub log_port: Option<u16>,
    /// Send live view to this port at the session's address (`--live-view-port`); none
    /// turns it off, so a test that does not read live view never sends to the real port 8005.
    pub live_view_port: Option<u16>,
}

/// One truth datagram (`telescope/host/sim/include/sim/truth_publisher.hpp`).
#[allow(dead_code)] // Not every test binary reads the truth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimTruth {
    /// Telescope time, in µs: the clock telemetry is stamped with.
    pub t_us: u64,
    /// True azimuth of the tube's sky end, clockwise from true north, in degrees.
    pub tube_az_deg: f64,
    /// True elevation of the tube, in degrees.
    pub tube_el_deg: f64,
    pub gps_fix: bool,
    /// True azimuth axis angle, in degrees.
    pub az_axis_deg: f64,
    /// True elevation axis angle, in degrees.
    pub el_axis_deg: f64,
    /// Azimuth servo shaft angle since startup, in degrees: what the feedback shows.
    pub az_shaft_deg: f64,
    /// Elevation servo shaft angle since startup, in degrees.
    pub el_shaft_deg: f64,
    /// True focus axis angle, in degrees.
    pub focus_axis_deg: f64,
}

impl SimTruth {
    /// Parses the datagram's JSON; `None` if a field is missing or null.
    fn parse(json: &str) -> Option<SimTruth> {
        let az = object(json, "az")?;
        let el = object(json, "el")?;
        let focus = object(json, "focus")?;
        Some(SimTruth {
            t_us: value(json, "t_us")?.parse().ok()?,
            tube_az_deg: value(json, "tube_az_deg")?.parse().ok()?,
            tube_el_deg: value(json, "tube_el_deg")?.parse().ok()?,
            gps_fix: value(json, "gps_fix")? == "true",
            az_axis_deg: value(az, "axis_deg")?.parse().ok()?,
            el_axis_deg: value(el, "axis_deg")?.parse().ok()?,
            az_shaft_deg: value(az, "shaft_deg")?.parse().ok()?,
            el_shaft_deg: value(el, "shaft_deg")?.parse().ok()?,
            focus_axis_deg: value(focus, "axis_deg")?.parse().ok()?,
        })
    }
}

/// The first `"key":value` scalar in `json` (no nesting is crossed for the value itself).
fn value<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let start = json.find(&format!("\"{key}\":"))? + key.len() + 3;
    let rest = &json[start..];
    let end = rest.find([',', '}'])?;
    Some(rest[..end].trim())
}

/// The text of the `"key":{...}` object in `json` (the truth's axis objects hold no objects).
fn object<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let start = json.find(&format!("\"{key}\":{{"))? + key.len() + 3;
    let rest = &json[start..];
    Some(&rest[..=rest.find('}')?])
}

/// Keeps the latest truth datagram, read on a thread of its own.
struct TruthReader {
    latest: Arc<Mutex<Option<SimTruth>>>,
    stop: Arc<AtomicBool>,
}

impl TruthReader {
    fn start(socket: UdpSocket) -> TruthReader {
        let latest = Arc::new(Mutex::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        socket
            .set_read_timeout(Some(Duration::from_millis(100)))
            .unwrap();
        let (latest_w, stop_r) = (latest.clone(), stop.clone());
        std::thread::spawn(move || {
            let mut buffer = [0u8; 2048];
            while !stop_r.load(Ordering::Relaxed) {
                let Ok(n) = socket.recv(&mut buffer) else {
                    continue;
                };
                let parsed = std::str::from_utf8(&buffer[..n])
                    .ok()
                    .and_then(SimTruth::parse);
                if let Some(truth) = parsed {
                    *latest_w.lock().unwrap() = Some(truth);
                }
            }
        });
        TruthReader { latest, stop }
    }
}

impl Drop for TruthReader {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// A running simulator on free ports; killed when dropped.
pub struct SimProcess {
    pub command: SocketAddr,
    capture_port: u16,
    child: Child,
    _files: tempfile::TempDir,
    truth: TruthReader,
}

impl SimProcess {
    /// Starts the simulator with its defaults and returns it with the bound telemetry socket
    /// it sends to. Panics (never skips) when the binary is missing.
    #[allow(dead_code)] // Not every test binary uses the defaults.
    pub fn start() -> (SimProcess, UdpSocket) {
        Self::start_with(SimOptions::default())
    }

    /// [`SimProcess::start`] with a scenario and stored settings.
    pub fn start_with(options: SimOptions) -> (SimProcess, UdpSocket) {
        assert!(
            options.telemetry_port.is_none(),
            "a telemetry port is for restart_to"
        );
        let telemetry = UdpSocket::bind("127.0.0.1:0").unwrap();
        let sim = Self::launch(options, telemetry.local_addr().unwrap().port());
        (sim, telemetry)
    }

    /// Starts a simulator that sends telemetry to `options.telemetry_port`, a port someone
    /// else holds; a fresh boot of the telescope the session already talks to.
    #[allow(dead_code)] // Only the restart test uses it.
    pub fn restart_to(options: SimOptions) -> SimProcess {
        let port = options.telemetry_port.expect("restart_to needs a port");
        Self::launch(options, port)
    }

    fn launch(options: SimOptions, telemetry_port: u16) -> SimProcess {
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

        let truth = UdpSocket::bind("127.0.0.1:0").unwrap();
        let files = tempfile::tempdir().unwrap();
        let settings_path = files.path().join("settings.bin");
        if let Some(settings) = &options.settings {
            std::fs::write(&settings_path, settings).unwrap();
        }
        let mut command = Command::new(&binary);
        if let Some(scenario) = &options.scenario {
            let scenario_path = files.path().join("scenario.ini");
            std::fs::write(&scenario_path, scenario).unwrap();
            command.arg("--scenario").arg(scenario_path);
        }
        let mut child = command
            .arg("--port")
            .arg("0")
            // An ephemeral OTA port, so parallel simulators do not collide on 8004.
            .arg("--ota-port")
            .arg("0")
            // Likewise for the capture port and 8006; the simulator prints the one it bound.
            .arg("--capture-port")
            .arg("0")
            .arg("--live-view-port")
            .arg(options.live_view_port.unwrap_or(0).to_string())
            .arg("--telemetry-port")
            .arg(telemetry_port.to_string())
            .arg("--log-port")
            .arg(options.log_port.unwrap_or(0).to_string())
            .arg("--truth-port")
            .arg(truth.local_addr().unwrap().port().to_string())
            .arg("--settings")
            .arg(&settings_path)
            // Kept open: the simulator reads scenario events and fault commands from it.
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap_or_else(|e| panic!("cannot start {}: {e}", binary.display()));

        // Drain stdout for the simulator's whole life, so a full pipe never blocks it.
        let stdout = child.stdout.take().unwrap();
        let (port_tx, port_rx) = mpsc::channel();
        let (capture_tx, capture_rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(port) = line.strip_prefix("listening on port ") {
                    let _ = port_tx.send(port.trim().parse::<u16>().unwrap());
                } else if let Some(port) = line.strip_prefix("capture on port ") {
                    let _ = capture_tx.send(port.trim().parse::<u16>().unwrap());
                }
            }
        });
        // The capture port is printed right after the command port.
        let ports = port_rx
            .recv_timeout(Duration::from_secs(10))
            .and_then(|port| Ok((port, capture_rx.recv_timeout(Duration::from_secs(10))?)));
        let (port, capture_port) = match ports {
            Ok(ports) => ports,
            Err(_) => {
                let _ = child.kill();
                let _ = child.wait();
                panic!("telescope-sim did not report its ports within 10 s");
            }
        };
        SimProcess {
            command: SocketAddr::from(([127, 0, 0, 1], port)),
            capture_port,
            child,
            _files: files,
            truth: TruthReader::start(truth),
        }
    }

    /// The TCP port the simulator's capture channel listens on, as it printed it.
    #[allow(dead_code)] // Only the camera tests use it.
    pub fn capture_port(&self) -> u16 {
        self.capture_port
    }

    /// The latest truth datagram, if one has arrived; does not wait.
    #[allow(dead_code)] // Not every test binary reads the truth.
    pub fn truth(&self) -> Option<SimTruth> {
        *self.truth.latest.lock().unwrap()
    }

    /// The bytes of the simulator's settings file, as `ConfigSave` left them; none if absent.
    #[allow(dead_code)] // Only the config tests use it.
    pub fn stored_settings(&self) -> Option<Vec<u8>> {
        std::fs::read(self._files.path().join("settings.bin")).ok()
    }

    /// Gives the simulator one line on its standard input: a fault or `sky` command.
    #[allow(dead_code)] // Not every test binary gives commands.
    pub fn command_line(&mut self, line: &str) {
        let stdin = self.child.stdin.as_mut().expect("stdin is piped");
        writeln!(stdin, "{line}").unwrap();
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
