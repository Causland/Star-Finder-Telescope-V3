# 04 — Communication

![Communication channels](diagrams/communication.svg)

## Network

The ESP32 runs its own Wi-Fi **access point**; the laptop joins it. No router or
internet needed in the field. The telescope is at `192.168.4.1` and hands the laptop
an address by DHCP. The ground station connects to the telescope's command port; the
telescope learns the ground station's address from that connection and sends its UDP
streams there. Nothing is hard-coded to one laptop address, and the same code works
against `telescope-sim` on `localhost`. Station mode (joining a home network) is not
planned.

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
| Logs | UDP | telescope → ground | Best effort, fire and forget | Log lines (one `LogLine` per datagram) |
| Live view | UDP | telescope → ground | Best effort, frames may drop | Small JPEG frames, chunked |
| Capture | TCP | telescope → ground | Reliable | Full-resolution still, one transfer per capture |
| OTA | TCP (ground station streams) | ground → telescope | Reliable | Raw firmware image bytes (no length prefix; the size comes from `OtaBegin`), written with `esp_ota_ops` |

Framing on TCP channels: length-prefixed protobuf messages, except the OTA channel, which
carries the image bytes as they are. A UDP datagram carries its
message with no prefix. Port numbers are an implementation detail (V2 used 8000–8004):
commands use 8000 on the telescope, the OTA channel 8004 (the sim default too; `0`
picks a free port, which `OtaBeginReply` reports), the capture channel 8006 (reported by
`CaptureReply`), and telemetry goes to port 8001 and log lines to
port 8002, both at the address the command client connected from, one message per
datagram. Live-view chunks go to port 8005 at the same address, one `LiveViewChunk` (up to
1400 bytes of JPEG) per datagram. Log lines are sent only while a command client exists; there is no client, no
log traffic, and nothing is kept for later.

Why TCP for commands: V2 sent commands over UDP without acknowledgement, so a dropped
trajectory chunk failed silently. TCP gives delivery and ordering for free, and the
request/response pattern gives every command an explicit success/error result.

Why a separate TCP connection for captures: a large image must arrive intact but must
not block commands behind it. The ground station connects to it after `CaptureReply` and
reads a length-prefixed `CaptureHeader` (capture ID, size), then exactly that many bytes of
JPEG. Fewer bytes mean that the photo failed.

## Message families

The schemas in `proto/` are authoritative; this section summarizes them.

**Commands (ground → telescope), each with a response**

- `Hello` / `Ping` — protocol version, firmware version, telescope clock (time sync).
- `SetTelemetryRate`
- `TrajectoryAppend` — trajectory ID + a bounded batch of `{t_telescope, az_axis, el_axis}` points. A batch that starts inside the buffered window replaces the later points (splice).
- `TrajectoryStart`, `TrajectoryAbort`
- `ManualMove` — axis rate, axis go-to, or stop (back to Hold). Refused during a
  trajectory (`abort trajectory first`).
- `Focus` — jog or go-to axis angle.
- `CameraConfig` — auto exposure, or an exposure time and a gain; the reply carries the
  values applied (clamped) and the sensor's limits.
- `LiveView` — on or off, and the rate (1–10 frames per second).
- `Capture` — one full-resolution photo; the reply (`CaptureReply`) carries the capture ID
  and the capture channel's TCP port. Refused `CAMERA_BUSY` while a photo is in progress.
- `ConfigGet` — returns the full effective configuration (`Config` message).
- `ConfigSet` — a partial `Config` (only the fields to change); validated and applied
  live (RAM only), or rejected whole naming the field.
- `ConfigSave` — write the current config to NVS; refused while an axis is moving.
- `ConfigReset` — restore compiled-in defaults (RAM; `ConfigSave` to persist).
- `ClearFault`
- `OtaBegin` — size and SHA-256 of the image about to be streamed on the OTA channel;
  the telescope enters Updating. The reply is `OtaBeginReply` with the OTA channel's TCP
  port. Refused (`OTA_FAILED`) if the size is zero or exceeds the slot, or if the OTA task
  is busy; the ground station then waits for a failure in telemetry (`last_ota_failure`).

**Response**: status (ok / rejected + reason), telescope clock at handling time,
command-specific payload. Commands that change control state are applied at the start
of the next control tick, and the clock on the response is that tick's time. Reasons
include `invalid: <field>`, `busy` (command queue full), `hello_first` (a connection's
first request was not `Hello`), and state refusals from the
owning component (e.g. `abort trajectory first`, `axes moving`). Owners per command:
[core/00-overview.md](core/00-overview.md#command-owners).

**Telemetry (telescope → ground)**

- Telescope clock at sample time, operating mode, fault reason, horizon limited.
- Per axis: angle, epoch (bumped when the turn count is lost), setpoint, output,
  limit state, feedback ok.
- Trajectory: ID, points buffered, current index, time to buffer end.
- GPS: lat/lon/alt, UTC, and age of the fix (absent without a fresh fix).
- IMU: raw magnetometer and accelerometer vectors, tube elevation, plausible.
- System: firmware version, uptime, free heap, link stats, config source (stored or defaults), unsaved config changes, log lines dropped (only those lost while the link is up), OTA confirmed, booted pending verify (`booted_pending_verify`: the running image booted from an update, so a confirmed reboot is the new image, not a rollback), last OTA failure (`last_ota_failure`: why the last update failed, until the next accepted one), control tick overruns.
- Camera: state (idle, live view, capturing), live-view frames sent and dropped, photos
  failed, the applied exposure and gain.

Field-by-field sources: [core/telemetry.md](core/telemetry.md#field-table).

The configuration itself is the protobuf `Config` message (`proto/config.proto`),
carried inside `ConfigGet`/`ConfigSet` and their replies. It is the same message the
telescope stores in NVS. Every scalar is `optional`, so a partial `ConfigSet` says
which fields it changes; a rejection names the first bad field by its path
(`az.pid.kp`).

## Link loss

Detected on the telescope by TCP disconnect or by command silence beyond a timeout
(the ground station pings while idle). Behavior is defined in
[02 — Safety rules](02-telescope-firmware.md#safety-rules-always-on-board-never-delegated):
finish the uploaded trajectory, then Hold.

Ground side: the ground station redials every second, with no time limit, until the
telescope answers or the session is closed. The session stays the same; requests made
meanwhile fail with `Reconnecting`. Once reconnected it repeats `Hello` and the protocol
check, and the first exchange is a new time sync sample, before anything else is sent.
