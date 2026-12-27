# 06 — Testing and Simulation

Goal: exercise the whole system — ground station logic, wire protocol, firmware
logic — end to end on a Linux machine with no hardware, including in CI.

![Simulation and test setup](diagrams/simulation.svg)

## Test levels

| Level | What | Runs on |
| --- | --- | --- |
| Firmware unit tests | `components/core` modules against fake hardware interfaces (PID, unwrap, interpolation, safety rules, command validation). Each component's test plan is in its [core](core/00-overview.md#testability-rules) doc. | Host (CMake + GoogleTest, `telescope/host/test`) |
| Ground unit tests | `cargo test` per crate (time sync math, planner, mount model, protocol encode/decode) | Host |
| Ephemeris tests | Skyfield boundary against known positions | Host (needs bundled Python) |
| Protocol contract tests | Same `.proto` encoded on one side decodes on the other; golden byte fixtures | Host |
| **End-to-end (SIL)** | `ground-core` drives `telescope-sim` over real sockets | Host / CI |
| Firmware bench apps | Standalone ESP-IDF apps that run `core` on the real drivers from a serial console: one servo through `Axis` (`telescope/bench/servo`), and the whole `ControlLoop` (`telescope/bench/control`) | ESP32, manual; CI builds them |
| Hardware smoke tests | Ground station against the real telescope on the bench | Manual, later |

## Host simulator: `telescope-sim`

The firmware's application core is built for Linux with `host/sim` providing
every hardware interface. Same core code, same command server, same telemetry
publisher, real sockets on `localhost`.

Simulated hardware:

- **Mount physics**: servo speed as a function of PWM (deadband, max speed, noise),
  gear ratios, axis inertia/lag, gear play (the axis has an angle of its own, apart from the
  shaft's), and an unbalanced tube that turns an undriven servo at a constant speed; produces the Feedback 360 duty-cycle signal for the
  `PulseCapture` interface.
- **Limit switches**: focus travel and elevation mechanical ends at configured
  positions.
- **Settings store**: a host file standing in for NVS, so config persistence across
  simulated reboots is testable.
- **GPS**: scripted NMEA stream (location, fix acquisition delay, no-fix case).
- **IMU**: readings derived from the simulated true mount orientation, plus bias and
  noise.
- **Camera**: generated JPEG frames, a disk whose brightness follows exposure and gain, and
  which blurs with the true focus angle's distance from a best focus, 40° by default. Once told what is in the sky
  (the `sky` command on standard input), it draws that from the tube's true direction instead, as
  a camera turned and mirrored as the scenario says. The ground station's own simulator is told
  the Moon, the planets and the named stars every second.
- **Clock**: real time. The `Clock` interface leaves room for faster-than-real-time
  later if tests need it; not built now.

**Scenario file**: true location, true mount heading/tilt, servo characteristics,
sensor noise, injected faults (feedback loss, limit switch stuck, link drop).
*Built* (`telescope-sim --scenario FILE`; keys in `telescope/README.md`), with the
faults as timed events or as commands on the simulator's stdin, plus GPS fix loss.
Link drop is not injected by the simulator: the test harness drops or silences the
connection itself.

**Firmware update**: `telescope-sim --ota-dir DIR --ota-port TCP_PORT` (default 8004; 0
picks a free port). The OTA channel writes the image to `slot.bin` (`sim::FileFirmwareTarget`).
Activating it makes the simulator re-execute itself (SIGUSR1) with the same ports, so the
ground station sees a real disconnect and reconnect; the simulator restarts from its
scenario and keeps its saved config. *Built*; the SIL tests are in
`ground-core/tests/ota_sim.rs`.

**Log output**: `telescope-sim --log-port UDP_PORT` (default 8002; 0 turns it off) sends log
lines to the command client as the firmware does. The sim's own lines (scenario events,
bad stdin commands) go in through a host `LogSource` (`sim::LogRing`), and the control tick's events (mode changes, faults, limits)
through the same event logger as the firmware (`I (1234) event: mode Manual`). The truth
channel's default port is 8003, so it does not clash with the logs.

**Truth output**: the simulator publishes ground-truth state (true axis angles, true
sky pointing) on a sim-only channel, so tests can assert real pointing error, not
just what the telescope believes. *Built*: JSON datagrams on localhost, which also
carry the switch, stop, fault-injection, and GPS fix state.

Status: everything above is built except the faster-than-real-time clock.

## End-to-end tests

Today `telescope/tools/sim_checks.py` drives `telescope-sim` directly over the wire
protocol (no ground station yet) and covers the scenarios below that need only the
telescope: link drop, focus jog into a limit switch, no GPS fix (the telescope side:
no fix reported), horizon limit, config round trip, corrupt config, out-of-bounds
`ConfigSet`, plus feedback loss, a stuck limit switch, an unbalanced tube sinking to its low
stop in Hold, and elevation stopping at its high switch. The simulator does not say whether the
real tube sinks: that depends on the torque that turns an unpowered servo, which has to be
measured ([07](07-hardware.md#mount)).

The first Rust end-to-end tests, `ground/ground-core/tests/sim.rs`, check the
`ground-core` session against `telescope-sim`: Hello versions, telemetry in Hold, time
sync of telemetry to UTC, manual rate, idle pings keeping a manual move alive past the
silence timeout, go-to into the hold band, stop, a rejected `ClearFault`, and the session
closing when the simulator exits. They read the simulator path from `TELESCOPE_SIM`
(default `telescope/build/host/sim/telescope-sim`) and fail, never skip, when it is
missing.

`ground/ground-ui` has two kinds of tests. The controller is tested headless: its
jog, stop, track and nudge logic against a scripted session, and the whole app side
against `telescope-sim` (`ground-ui/tests`, which start the simulator the same way and
fail, never skip, without it). The pages are tested with `egui_kittest`: each render
function is driven with a hand-built `Snapshot`, and the test checks the labels shown and
the intents returned (Stop, arrow-key jogs, Space not pressing a focused button, the log
filter and Save button). No test draws to a real display.

The log history is tested headless too: a fake telescope sends `LogLine` datagrams to the
session's log port and the snapshot's `Log` shows them as `Telescope` entries with the level
parsed (`ground-ui/src/controller/tests.rs`, `mod logs`); the 10,000-entry cap and the
discarded count, the history shared between snapshots, the saved file's name and every line's
format, and a failing save (a file where the folder should be) are unit tests. They give the controller a
temporary folder (`ControllerConfig::log_dir`), never the real `$XDG_DATA_HOME`. The
`controller_sim` test `the_simulators_log_lines_reach_the_log` checks the UI's own simulator
(started with a free `--log-port` the session binds) gets its lines onto the page.

`ground/ground-core/tests/tracker_sim.rs` checks the trajectory tracker the same way,
with a small config (`step` 0.5 s, `lead` 6 s, `refill_below` 3 s) and paths built from
the measured angles. Measured angles are held to 1°, not the 0.4° hold band: the axis holds
until its error exceeds the band, so the measured error briefly passes 0.4° by design.
Where the axes follow a path (outside the catch-up after a start or a splice), the
telescope's own setpoint must also match the path within 0.05°, the proof that the
tracker uploads the right points (loose enough for the drift of the time mapping as the
smallest round trip shifts on a loaded machine: 0.05° is 25 ms at 2°/s).

1. Rolling top-up: a 2°/s az sweep for 15 s stays on the path after a 2 s catch-up, in
   Trajectory throughout, with more than one upload and no retries.
2. A finite sweep ends `Completed`, in Hold, within the band of its end.
3. A one-point path (+15° az) ends `Completed` within the band.
4. `replace_path` turns a +2°/s sweep around to −2°/s without leaving Trajectory, and
   the az follows the new path.
5. `stop()` ends `Stopped`, with Hold within 1 s.
6. Link loss: after `close()` the track ends `LinkClosed`; past the last uploaded point
   plus the 5 s settle timeout, a new session sees Hold.
7. A `TrajectoryAbort` sent behind the tracker's back ends it `TelescopeEnded` in Hold,
   and the trajectory is not restarted.
8. Points buffered in Hold but never started (ending 90° away) are cleared: the az never
   runs ahead of the sweep that follows.
9. A manual move during a track is rejected (`ABORT_TRAJECTORY_FIRST`) and tracking
   continues on the path.

The same file checks the tracker across a dropped command link, through
`test_support::relay::Relay` (a TCP relay in front of the simulator that a test can
sever, make refuse connections, or point at a restarted simulator; it is cut only once
the session is `Connected` through it). The simulator sends telemetry only while a command
link is up, so a sample after the reconnect is the first sight of what the telescope did
during the drop.

10. `short_drop_keeps_trajectory_running`: a 2 s cut mid-track: phase `Waiting`, then
    `Tracking`; the telescope stays in Trajectory and the setpoints are on the path.
11. `long_drop_restarts_from_hold`: a 15 s cut: the telescope ran out its buffer, the
    first sample after the reconnect is Hold, the track restarts and rejoins the path.
12. `stop_during_drop_wins`: `stop()` during the cut returns without the link and ends
    `Stopped`; after the reconnect the telescope reaches Hold at once, never runs the
    buffer, and the axes come to rest.
13. `repeated_drops_resume_once`: two cuts a second apart: `reconnects == 2`, tracking
    resumes, and Trajectory is never re-entered (no restart was needed).
14. `reboot_during_drop_ends_track`: the simulator restarted behind the relay ends the
    track `TelescopeRebooted`.

Unit tests with the fake telescope (`tracker/mod.rs`) cover a stop asked for as the link
dies (abort and manual stop arrive first after the redial, no start or append follows),
a finite path that ended during the drop (`Completed`) and a drop before
`StartTrajectory` is answered (the start is redone).

The scenario tests below are planned.

Written in Rust against `ground-core` (no UI). Each test starts `telescope-sim` with
a scenario, connects a `Session`, issues high-level commands, and asserts on
telemetry and truth. Example scenarios:

- Track the Moon for N minutes → true pointing error stays within the mount model's
  expected bound.
- Upload, then drop the link → telescope finishes the buffer, enters Hold.
- Telescope reboot mid-session → ground station detects clock reset, re-syncs, resumes.
- Focus jog into a limit switch → motion stops at the switch, the move ends (servo
  unpowered, no focus setpoint), and `ConfigSave` is accepted.
- No GPS fix → ground station refuses to plan, reports why.
- Trajectory below the horizon → elevation stops at the horizon limit, azimuth
  continues, `horizon_limited` reported.
- Capture during live view → full image arrives intact.
- Config round trip: `ConfigSet` partial change → `ConfigGet` reflects it → survives
  a simulated reboot.
- Corrupt or missing stored config → telescope boots on defaults and reports it.
- `ConfigSet` outside hard safety bounds → rejected, nothing changes.

## What this requires from the architecture

These constraints are why the other documents look the way they do:

- Firmware logic touches hardware only through interfaces (02).
- Networking uses BSD sockets on both targets (02, 04).
- The ground station's logic lives in a headless crate (03).
- The ephemeris is behind a boundary (03), so tests can also use a fixed fake.
- Time is explicit: the telescope clock is an interface, and the ground station's
  time mapping is a module (05).
