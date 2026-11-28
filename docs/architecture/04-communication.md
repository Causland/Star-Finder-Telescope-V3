# 04 — Communication

![Communication channels](diagrams/communication.svg)

## Network

The ESP32 runs its own Wi-Fi **access point**; the laptop joins it. No router or
internet needed in the field. Fixed addressing as in V2 (telescope `192.168.4.1`,
laptop `192.168.4.2`). Station mode (joining a home network) is not planned.

## Message definitions

All messages are defined once in `proto/` as Protocol Buffers:

- Telescope: generated with **nanopb** (static allocation, no heap, small code).
- Ground station: generated with **prost**.

Field bounds (string lengths, repeated counts) are declared in nanopb `.options`
files so the ESP32 side has fixed-size messages. Adding fields is
backward-compatible; each side reports its protocol version at connect.

## Channels

| Channel | Transport | Direction | Delivery | Content |
| --- | --- | --- | --- | --- |
| Command | TCP | ground ⇄ telescope | Reliable, ordered | Request/response; every response carries telescope clock |
| Telemetry | UDP | telescope → ground | Best effort | Periodic state snapshot |
| Logs | UDP | telescope → ground | Best effort | Log lines |
| Live view | UDP | telescope → ground | Best effort, frames may drop | Small JPEG frames, chunked |
| Capture | TCP | telescope → ground | Reliable | Full-resolution still, one transfer per capture |
| OTA | HTTPS (telescope pulls) | ground → telescope | Reliable | Firmware image |

Framing on TCP channels: length-prefixed protobuf messages. Port numbers are an
implementation detail (V2 used 8000–8004).

Why TCP for commands: V2 sent commands over UDP without acknowledgement, so a dropped
trajectory chunk failed silently. TCP gives delivery and ordering for free, and the
request/response pattern gives every command an explicit success/error result.

Why a separate TCP connection for captures: a large image must arrive intact but must
not block commands behind it.

## Message families

Names indicative only.

**Commands (ground → telescope), each with a response**

- `Hello` / `Ping` — protocol version, firmware version, telescope clock (time sync).
- `SetTelemetryRate`
- `TrajectoryAppend` — trajectory ID + a bounded batch of `{t_telescope, az_axis, el_axis}` points.
- `TrajectoryStart`, `TrajectoryAbort`
- `ManualMove` — axis rate or axis go-to.
- `Focus` — jog or go-to axis angle.
- `CameraConfig`, `LiveView` (on/off/rate), `Capture`
- `ConfigGet` — returns the full effective configuration (JSON).
- `ConfigSet` — full or partial JSON; validated, applied, saved to NVS on the telescope.
- `ConfigReset` — restore compiled-in defaults.
- `ClearFault`
- `OtaBegin` — URL/size/hash of the image to pull.

**Response**: status (ok / rejected + reason), telescope clock at handling time,
command-specific payload.

**Telemetry (telescope → ground)**

- Telescope clock at sample time, operating mode, fault flags.
- Per axis: angle, setpoint, output, limit state.
- Trajectory: ID, points buffered, current index, time to buffer end.
- GPS: fix quality, lat/lon/alt, UTC (if fixed).
- IMU: raw magnetometer and accelerometer vectors.
- System: firmware version, uptime, free heap, link stats, config source (stored or defaults).

The configuration itself is a JSON document carried as a string field inside the
protobuf `ConfigGet`/`ConfigSet` messages. It is the same text the telescope stores;
protobuf still frames and versions the command.

## Link loss

Detected on the telescope by TCP disconnect or by command silence beyond a timeout
(the ground station pings while idle). Behavior is defined in
[02 — Safety rules](02-telescope-firmware.md#safety-rules-always-on-board-never-delegated):
finish the uploaded trajectory, then Hold. On reconnect, the ground station re-syncs
time before uploading anything.
