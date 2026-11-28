# 02 — Telescope Firmware

ESP32, ESP-IDF, FreeRTOS. C++23 with the STL (ESP-IDF supports the STL, including
its threading primitives, on top of FreeRTOS). Follows the
project's C++ coding standard (C++ Core Guidelines; see the `cpp-coding-standards`
skill).

![Telescope firmware layers](diagrams/telescope-firmware.svg)

## Scope

The firmware does only what needs to be close to the hardware:

- Read sensors: servo feedback (encoders), limit switches, GPS, IMU, camera.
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

1. **Application core** (`telescope/core`, portable C++23, no ESP-IDF headers).
   All logic: trajectory executor, axis controllers, safety supervisor, command
   dispatch, telemetry assembly, camera service, GPS parsing, IMU sampling.
2. **Hardware interfaces** (part of `core`). Small abstract interfaces the core
   depends on, e.g.:
   - `PwmOutput` — set pulse width
   - `PulseCapture` — duty-cycle measurement (servo feedback)
   - `DigitalInput` — limit switch
   - `ByteStream` — GPS UART
   - `ImuSensor` — magnetometer + accelerometer sample
   - `CameraSensor` — configure, capture, read frame
   - `Clock` — monotonic now, sleep-until
   - `SettingsStore` — load/save one opaque blob (the config)
3. **Platforms** — one implementation of every interface per target:
   - `platform/esp32`: ESP-IDF drivers (LEDC, MCPWM capture, GPIO, UART, I2C, SPI,
     `esp_timer`).
   - `platform/sim`: Linux host simulation (see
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
| Servo PWM | ESP32Servo `writeMicroseconds` | LEDC channel |
| Servo feedback (encoder) | Hand-written polled `measureDutyCycle` | MCPWM capture: hardware-timestamped edges |
| Camera | ArduCAM library over Arduino `SPI`/`Wire` | Small driver on `spi_master` + `i2c_master`, reusing ArduCAM's OV2640 register tables (data only) |
| GPS parsing | TinyGPSPlus-ESPIDF fork | Same (no Arduino dependency) |

Benefits: more precise feedback capture, no header conflicts (V2's `IPADDR_NONE`
workaround), smaller dependency surface, and every hardware touch point sits behind
an interface the simulator can replace.

## Modules (application core)

| Module | Responsibility |
| --- | --- |
| **Axis** (×3: az, el, focus) | Unwrap servo feedback into a multi-turn axis angle; PID on angle; output PWM. Focus axis adds limit-switch gating. |
| **Trajectory executor** | Holds a buffer of `{t, az_axis, el_axis}` points in telescope clock; interpolates the setpoint for az/el axes each control tick; accepts appends while running (rolling trajectory). |
| **Safety supervisor** | Owns the operating mode; enforces focus limit switches, elevation soft limits, max slew rate, link-loss policy; can force any axis to stop. |
| **Command dispatcher** | Decodes protobuf commands from the link, validates them, routes them to modules, returns a response stamped with telescope clock. |
| **Telemetry publisher** | Samples module state at a configurable rate and publishes one protobuf telemetry message. |
| **GPS** | Parses NMEA from the UART stream; exposes fix, position, UTC. |
| **IMU** | Samples magnetometer + accelerometer; exposes raw (calibrated-units) readings. One piece of orientation math on board: tube elevation from the gravity vector, used only by the safety supervisor (see Safety rules). Everything else is done on the ground. |
| **Camera service** | Live-view mode (small JPEG frames, best effort) and capture mode (full-resolution still, reliable transfer); sensor settings. |
| **Log forwarder** | Forwards ESP-IDF log output over the link (V2 feature). |
| **Config store** | Loads, validates, persists, and serves the JSON configuration (see Configuration below). |
| **OTA** | Pulls a signed image from the ground station, verifies, swaps partitions, reboots (V2 feature). |

## Operating modes

Owned by the safety supervisor. Proposed set:

| Mode | Axis setpoints come from | Entered by |
| --- | --- | --- |
| **Hold** | Current position (servos stopped/holding) | Boot, end of trajectory, abort, link loss after trajectory end |
| **Manual** | Manual move/jog commands | Manual command |
| **Trajectory** | Trajectory executor | Start-trajectory command with valid points |
| **Fault** | None — outputs off | Safety violation (e.g. encoder signal lost); cleared by command |
| **Updating** | None — outputs off | OTA begin |

Focus moves (jog or go-to-position) are allowed in Hold, Manual, and Trajectory and
are always gated by the limit switches.

## Safety rules (always on board, never delegated)

- Focus servo cannot drive past an active limit switch.
- Elevation axis stays within configured soft limits (no driving the tube into the
  mount or below horizon). Axis angles are relative to power-on, so the firmware
  anchors the elevation axis at boot from the accelerometer's gravity vector (tube
  elevation = simple `atan2`) and checks limits against that. This keeps the safety
  rule independent of the ground station's mount model.
- Azimuth has no travel limit: all electronics ride on the rotating upper assembly
  and the azimuth gear drives against the base, so there is no cable wrap.
- Slew rate and acceleration are capped regardless of trajectory content.
- Trajectory points that are out of limits, out of order in time, or in the past
  are rejected with an error response.
- **Link loss**: continue executing already-uploaded points; when they run out, enter
  Hold. Manual motion stops immediately on link loss.
- Lost or implausible servo feedback → Fault for that axis.

## Configuration

Tunable parameters live in **persistent storage on the telescope**, not in the
firmware image. Tuning therefore never needs an OTA update; OTA is only for software
changes.

**What's in it:** PID gains per axis, servo calibration (PWM center/deadband,
feedback duty-cycle range), gear ratios, elevation soft limits, slew-rate and
acceleration caps, focus speeds, telemetry rate, camera defaults. Anything a
module would otherwise hard-code as a tunable belongs here.

**Parameter table (source of truth).** The firmware defines every parameter once:
name, type, default, hard bounds, and whether it applies live or after reboot. The
table drives defaults, validation, JSON generation, and parsing.

**Storage.** The whole config is stored as **one JSON blob in ESP-IDF NVS**, behind
the `SettingsStore` interface. NVS is already required by the Wi-Fi driver, so it
adds no dependency or partition; it is power-safe and wear-levelled. One blob
rather than one key per parameter, because a single-key write is atomic: a power cut
mid-update leaves the previous config intact. JSON (via ESP-IDF's bundled cJSON)
rather than a binary format, so the stored blob is the same text that goes over the
wire and is readable when debugging.

No filesystem is needed: camera captures stream straight from the ArduCAM's own
frame buffer to the ground station, and OTA uses its own partitions.

**Lifecycle:**

- **Boot:** load the blob; if it is missing or invalid, use compiled-in defaults
  and report that in telemetry. The telescope always boots into a usable state.
- **Query:** `ConfigGet` returns the full effective config as JSON, so the ground
  station can download, display, diff, and save it.
- **Change:** `ConfigSet` takes a JSON document (full or partial; partial is merged
  into the current config). The telescope validates the merged result, applies it,
  and saves the blob. Invalid input is rejected as a whole with a reason, and nothing
  changes.
- **Apply:** values apply live (e.g. new PID gains take effect on the next control
  tick). A key that cannot change at runtime is marked as "applies after reboot",
  and the response says so.
- **Reset:** `ConfigReset` restores compiled-in defaults.

**Safety bounds stay in firmware.** Each safety-relevant value (elevation limits,
slew caps, …) has hard bounds compiled into the firmware. Config can tighten within
those bounds but never loosen past them, so a bad config cannot make the telescope
unsafe.

**Same code in simulation:** `platform/esp32` implements `SettingsStore` with NVS;
`platform/sim` implements it with a plain file, which a scenario can pre-populate.

## Execution model (open)

How the modules are scheduled is deliberately undecided and is future
architecture work. Candidates:

- a single thread running a round-robin schedule of non-blocking module steps;
- the same, expressed with C++ coroutines;
- a small set of threads (V2's approach), only if a module genuinely needs it.

Whatever is chosen must satisfy:

- the control loop (axes + trajectory executor + safety) runs at a fixed rate with
  bounded jitter;
- slow work (camera transfer, OTA, network I/O) never stalls the control loop;
- the same scheduling code runs on ESP32 and in `telescope-sim`.

**Dual core.** The ESP32 has two cores, and the design should use them. Candidate
splits:

- core 0: Wi-Fi stack and networking (where ESP-IDF runs Wi-Fi by default), plus
  camera transfer; core 1: control loop and everything else;
- core 0: networking only; core 1: everything else, camera included.

The aim is the same either way: keep network and bulk transfer work away from the
control loop's core. Core pinning is a platform concern (`platform/esp32`); on Linux
the simulator ignores it.

## Build targets

- **ESP-IDF build** (`idf.py build`): `core` + `platform/esp32` → firmware image.
- **Host build** (plain CMake, Linux): `core` + `platform/sim` → `telescope-sim`
  executable, plus unit test binaries for `core`.

Implementation specifics (exact class shapes, PID tuning, buffer sizes, rates) are
decided when the firmware is built.
