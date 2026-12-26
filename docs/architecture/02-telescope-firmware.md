# 02 — Telescope Firmware

ESP32, ESP-IDF v6.1, FreeRTOS. C++26 with the STL (ESP-IDF supports the STL, including
its threading primitives, on top of FreeRTOS). Follows the
project's C++ coding standard (C++ Core Guidelines; see the `cpp-coding-standards`
skill).

![Telescope firmware layers](diagrams/telescope-firmware.svg)

## Scope

The firmware does only what needs to be close to the hardware:

- Read sensors: servo feedback (encoders), limit switches (focus and elevation), GPS,
  IMU, camera.
- Drive actuators: three servo PWM outputs.
- Close the loop per axis and interpolate the uploaded trajectory.
- Enforce safety.
- Move data: accept commands, publish telemetry, logs, and camera frames, apply OTA.
- Hold its tunable parameters in persistent configuration (NVS).

It does **not** compute sky positions, plan trajectories, or interpret orientation.
It works in **axis angles** (degrees of each axis since boot, multi-turn unwrapped)
and its **own monotonic clock** (microseconds since boot).

## Layers

Three layers, with dependencies pointing down only:

1. **Application core** (`components/core`, portable C++26, no ESP-IDF headers; uses
   the nanopb code generated from `proto/` in `components/proto`). All logic:
   trajectory executor, axis controllers, safety supervisor, command dispatch,
   telemetry assembly, camera service, GPS parsing, IMU sampling. Detailed in
   [core/00-overview.md](core/00-overview.md).
2. **Hardware interfaces** (part of `core`). Small abstract interfaces the core
   depends on, e.g.:
   - `PwmOutput` — set pulse width
   - `PulseCapture` — duty-cycle measurement (servo feedback)
   - `DigitalInput` — limit switch (focus and elevation)
   - `ByteStream` — GPS UART
   - `ImuSensor` — magnetometer + accelerometer sample
   - `CameraSensor` — configure, capture, read frame
   - `Clock` — monotonic now, sleep-until
   - `SettingsStore` — load/save one opaque blob (the config)
   - `FirmwareUpdateTarget` — write, hash, and activate an OTA image; confirm it
   - `LogSource` — log lines from the platform log hook (the ESP32 `esp_log` output, the
     sim's own lines)

   Full list with signature sketches and test fakes:
   [core/hardware-interfaces.md](core/hardware-interfaces.md).
3. **Platforms** — one implementation of every interface per target:
   - `components/platform_esp32`: ESP-IDF drivers (MCPWM output and capture, GPIO, UART, I2C, SPI,
     `esp_timer`).
   - `host/sim`: Linux host simulation (see
     [06-testing-and-simulation.md](06-testing-and-simulation.md)).

Networking is not abstracted: ESP-IDF's lwIP exposes BSD sockets, so the link code is
identical on ESP32 and Linux.

`main` (per platform) is the composition root: it constructs platform drivers, hands
them to the core by reference, and starts execution. No global task registry (V2's
`Tasks` singleton is not carried over).

## Drop the Arduino layer

V2 pulled in `arduino-esp32`, ESP32Servo, and the ArduCAM Arduino library. V3 uses
ESP-IDF drivers directly:

| Need | V2 | V3 |
| --- | --- | --- |
| Servo PWM | ESP32Servo `writeMicroseconds` | MCPWM generator (see D7) |
| Servo feedback (encoder) | Hand-written polled `measureDutyCycle` | MCPWM capture: hardware-timestamped edges |
| Camera | ArduCAM library over Arduino `SPI`/`Wire` | Small driver on `spi_master` + `i2c_master`, reusing ArduCAM's OV2640 register tables (data only) |
| GPS parsing | TinyGPSPlus-ESPIDF fork | Small RMC/GGA parser in the core |

Benefits: more precise feedback capture, no header conflicts (V2's `IPADDR_NONE`
workaround), smaller dependency surface, and every hardware touch point sits behind
an interface the simulator can replace.

## Modules (application core)

Each module has its own contract-level document in [`core/`](core/00-overview.md):
owned state, contract, invariants, variation points, methodology, and testing.

| Module | Responsibility |
| --- | --- |
| **Control loop** | Runs one control tick in a fixed order; holds the intent queue for commands that touch control state; publishes one consistent snapshot set per tick. |
| **Axis** (×3: az, el, focus) | Unwrap servo feedback into a multi-turn axis angle; velocity feedforward plus PID on angle; output PWM within the supervisor's permit. |
| **Trajectory executor** | Holds a buffer of `{t, az_axis, el_axis}` points in telescope clock; interpolates the setpoint for az/el axes each control tick; accepts appends while running (rolling trajectory); an append that starts inside the buffer replaces the later points (splice), so the ground station can re-plan without stopping. |
| **Safety supervisor** | Owns the operating mode; enforces focus and elevation limit switches, the elevation horizon limit, max slew rate, link-loss policy; gives each axis a permit (allowed directions, rate and acceleration caps). |
| **Setpoint sources** | Manual control (az/el rate or go-to), focus control (jog or go-to), and per-axis shapers that apply rate and acceleration caps to every target. |
| **Command dispatcher** | Decodes protobuf commands from the link, validates them, routes them to modules, returns a response stamped with telescope clock. |
| **Telemetry publisher** | Samples module state at a configurable rate and publishes one protobuf telemetry message. |
| **GPS** | Parses NMEA from the UART stream; exposes the last fresh fix: position, altitude, UTC. |
| **IMU** | Samples magnetometer + accelerometer; exposes raw (calibrated-units) readings. One piece of orientation math on board: tube elevation from the gravity vector, used only by the safety supervisor for the horizon limit (see Safety rules). Everything else is done on the ground. |
| **Camera service** | Live-view mode (small JPEG frames, best effort) and capture mode (full-resolution still, reliable transfer); sensor settings. |
| **Log forwarder** | Forwards log lines from `LogSource` and from the event logger to the ground station on UDP 8002, fire and forget; drops the oldest when its queue is full. Drops are counted only while the link is up (connected or silent), not while disconnected. |
| **Event logger** | Turns state changes (mode, faults, limits, IMU, GPS, config source, link) into log lines. The control tick only records compact events; the network task formats them. |
| **Config store** | Loads, validates, persists, and serves the configuration (a protobuf `Config`) (see Configuration below). |
| **OTA** | Receives a firmware image streamed by the ground station over TCP, writes it through `FirmwareUpdateTarget` (ESP-IDF's `esp_ota_ops` on the ESP32, which validates the image and its built-in SHA-256), checks it against the size and hash announced in `OtaBegin`, switches partitions, reboots. With app rollback enabled, the new image must confirm itself healthy (e.g. once the ground station connects) or the bootloader reverts to the previous one (V2 feature, reworked). |

## Operating modes

Owned by the safety supervisor. Proposed set:

| Mode | Axis setpoints come from | Entered by |
| --- | --- | --- |
| **Hold** | None: az/el outputs off (no holding current, so magnetometer readings are clean) | Boot, end of trajectory, abort, stop of manual motion, link loss (Manual at once, Trajectory at buffer end) |
| **Manual** | Manual move/jog commands (refused during a trajectory: abort it first) | Manual command |
| **Trajectory** | Trajectory executor | Start-trajectory command with valid points |
| **Fault** | None — all outputs off | Any safety violation on any axis (e.g. encoder signal lost); stops the whole telescope; cleared by command once the cause is gone |
| **Updating** | None — outputs off | OTA begin |

Focus moves (jog or go-to-position) are allowed in Hold, Manual, and Trajectory and
are always gated by the limit switches. Full transition table:
[core/safety-supervisor.md](core/safety-supervisor.md#transitions).

## Safety rules (always on board, never delegated)

- Focus servo cannot drive past an active limit switch.
- Elevation is bounded by two separate rules, because a tilted tripod makes "angle
  to the horizon" and "angle relative to the mount" differ by up to the tilt, varying
  with azimuth:
  - **Mechanical ends:** two elevation limit switches stop the tube before it hits
    the mount, gated like the focus switches. They measure the mechanism directly,
    so base tilt does not matter.
  - **Horizon limit:** the accelerometer on the tube gives tube elevation relative to
    the horizon directly (gravity vector, simple `atan2`). The firmware reads it
    continuously, not just at boot, filters it, and ignores samples whose magnitude
    is far from 1 g (handling, vibration). Implausible readings for too long →
    Fault. It is a soft floor: on a tilted base azimuth motion can lower the tube,
    and filter lag and coasting add overshoot, so the configured limit carries a
    margin for both (D32).
  Neither rule depends on the ground station's mount model.
- Azimuth has no travel limit: all electronics ride on the rotating upper assembly
  and the azimuth gear drives against the base, so there is no cable wrap.
- Slew rate and acceleration are capped regardless of trajectory content.
- Trajectory points that are out of order in time or in the past are rejected with an
  error response. Points are not checked against the horizon at upload (axis angles
  cannot say where the horizon is); the horizon limit stops elevation at runtime and
  the ground planner keeps plans above it.
- **Link loss**: continue executing already-uploaded points; when they run out, enter
  Hold. Manual motion stops immediately on link loss.
- Lost or implausible servo feedback on any axis → Fault for the whole telescope.

## Configuration

Tunable parameters live in **persistent storage on the telescope**, not in the
firmware image. Tuning therefore never needs an OTA update; OTA is only for software
changes.

**What's in it:** PID gains and hold band per axis, servo calibration (PWM
center/deadband, feedback duty-cycle range), gear ratios, elevation horizon limit,
slew-rate and acceleration caps, focus speeds, telemetry rate, camera defaults.
Anything a module would otherwise hard-code as a tunable belongs here.

**Parameter table (source of truth).** The firmware defines every parameter once:
its field path, hard bounds, and whether it applies live or after reboot. The table
drives validation, merging, and conversion to the wire message. Defaults come from
the composition root.

**Storage.** The whole config is stored as **one protobuf blob in ESP-IDF NVS**
(the `Config` message of `proto/config.proto`), behind the `SettingsStore` interface.
NVS is already required by the Wi-Fi driver, so it adds no dependency or partition;
it is power-safe and wear-levelled. One blob rather than one key per parameter,
because a single-key write is atomic: a power cut mid-update leaves the previous
config intact. Protobuf rather than JSON (D15): the stored blob is the same message
that goes over the wire, fixed in size and parsed without the heap.

No filesystem is needed: camera captures stream straight from the ArduCAM's own
frame buffer to the ground station, and OTA uses its own partitions.

**Lifecycle:**

- **Boot:** load the blob; if it is missing, does not decode, or fails validation,
  use compiled-in defaults, report that in telemetry, and log why. Fields missing
  from a stored blob take their defaults. The telescope always boots into a usable
  state.
- **Query:** `ConfigGet` returns the full effective config as a `Config` message, so
  the ground station can download, display, diff, and save it.
- **Change:** `ConfigSet` takes a `Config` message with only the fields to change,
  merged into the current config. The telescope validates the merged result and applies it
  in RAM only. Invalid input is rejected as a whole with a reason, and nothing
  changes. Telemetry reports whether there are unsaved changes.
- **Save:** `ConfigSave` writes the current config to NVS. Saving is separate because
  an NVS write pauses code running from flash on both cores (for up to tens of
  milliseconds), which would disturb the control loop if it happened on every tweak
  during live tuning. `ConfigSave` is refused while an axis is moving (Manual or
  Trajectory mode, or a focus move in progress).
- **Apply:** values apply live (e.g. new PID gains take effect on the next control
  tick). A value that cannot change at runtime (gear ratio, direction, duty
  calibration, the network's boot values) is marked as "applies after reboot", and
  the response says so (`ConfigSetReply.reboot_required`).
- **Reset:** `ConfigReset` restores compiled-in defaults (in RAM; `ConfigSave` to
  persist them).

**Safety bounds stay in firmware.** Each safety-relevant value (elevation limits,
slew caps, …) has hard bounds compiled into the firmware. Config can tighten within
those bounds but never loosen past them, so a bad config cannot make the telescope
unsafe.

**Same code in simulation:** `platform_esp32` implements `SettingsStore` with NVS;
`host/sim` implements it with a plain file, which a scenario can pre-populate.

## Execution model

**Chosen: one loop per core** (D14). The ESP32 has two cores, and network work stays
away from the control loop's core:

- **Core 0, the network task:** the network loop. It accepts the ground station's
  connection, turns command frames into intents through the dispatcher, sends responses,
  and keeps the link state. After each pass it sends [telemetry](core/telemetry.md) if a
  message is due. The Wi-Fi and TCP/IP tasks are pinned to this core too, so
  nothing from the network side can preempt the control tick.
- **Core 0, the IMU reader task:** reads the accelerometer and magnetometer over I2C at
  50 Hz, below the network task's priority (3 against 5), so the control tick never waits
  on the bus.
- **Core 0, the OTA task** (priority 4): receives and writes a firmware image
  ([OTA](core/ota.md)).
- **Core 0, the camera task** (priority 2, the lowest): steps the
  [camera service](core/camera-service.md) every 2 ms while live view or a photo runs and
  every 10 ms otherwise. It alone touches the camera and the capture channel.
- **Core 1, the control task:** the control loop's fixed-rate tick (axes, trajectory
  executor, safety).

Five hand-offs connect them:

- a queue of intents to the control task (network requests, and local commands such as
  the bench console's);
- a queue of results back to the network task, carrying only the results of network
  requests;
- the link state, an atomic value the control task reads into each tick's inputs;
- the latest IMU sample, copied under a spinlock by the control loop's `ImuSensor::read()`;
- the control loop's snapshot, copied under a spinlock after each tick and again by the
  network task when telemetry is due.

The loops themselves (`runtime`: socket shell, network loop,
telemetry publisher, control runner, camera runner, capture server) are portable, and so is
one pass of each task (`runtime::TaskLoops`). The tasks, queues, locks and core pinning are a
platform concern: `esp32::Runtime` on the telescope, `sim::Runtime` (threads) in
`telescope-sim`.

Constraints that any change to this model must keep:

- the control loop (axes + trajectory executor + safety) runs at a fixed rate with
  bounded jitter;
- slow work (camera transfer, OTA, network I/O) never stalls the control loop;
- the same loop code runs on ESP32 and in `telescope-sim`; on Linux the simulator ignores
  core pinning;
- flash writes (`ConfigSave`, OTA) stall flash-resident code on both cores, so they
  only happen when the axes are stopped (enforced by the modes above).

## Project layout

`telescope/` is an ESP-IDF project with a separate plain-CMake host project beside it:

```
telescope/
  main/                 ESP32 composition root (app_main)
  components/
    core/               application core + hardware interfaces (builds under both)
    runtime/            portable task loops and socket servers (builds under both)
    platform_esp32/     ESP-IDF drivers
    proto/              nanopb code generated from ../proto (builds under both)
  host/                 host-only build: test/ (unit tests), sim/ (telescope-sim)
  bench/                standalone ESP-IDF apps that exercise core on real hardware
  tools/                format, clang-tidy, cppcheck scripts
```

- `main/` and `components/` follow ESP-IDF conventions (entry component, scanned
  component directory).
- `core` has one `CMakeLists.txt` that registers an ESP-IDF component under `idf.py`
  and a plain CMake library under the host build. The host build has no ESP-IDF on
  its include path, so it enforces "no ESP-IDF headers in core".
- Unit tests and the simulator are host-only, so they live under `host/`, not in a
  top-level `test/` (ESP-IDF's `test/` conventions are for on-device tests).

## Build targets

- **ESP-IDF build** (`idf.py build`): `core` + `proto` + `platform_esp32` + `main` →
  firmware image.
- **Host build** (plain CMake, Linux): `core` + `proto` + `host/sim` → `telescope-sim`
  executable, plus GoogleTest unit test binaries for `core`.

Project settings live in `sdkconfig.defaults` (only non-default values); the full
`sdkconfig` is generated and not committed. Tooling (clang-format, clang-tidy,
cppcheck, Doxygen) and setup commands are in `telescope/README.md`.

Implementation specifics (exact class shapes, PID tuning, buffer sizes, rates) are
decided when the firmware is built.
