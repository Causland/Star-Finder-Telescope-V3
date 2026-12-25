# Telemetry

Part of the [application core](00-overview.md).

## Responsibility

Builds the periodic telemetry message from published snapshots and hands it to the
[link](link.md) for UDP sending. It reads snapshots only; it never asks a component
for live state.

## Owned state

- Publish period and the time of the last publish.
- The rate at boot, passed in by the composition root from the config
  (`network.telemetry_rate_hz`).

## Contract

**Operations:**

- `due(now) → bool`: true once per period.
- `assemble(control, link, config, gps, free heap, camera) → Telemetry`: pure; one message from one consistent
  snapshot set. It takes no `now`: the message carries the time of the tick it describes.
- `setRate(rate) → nothing | bad field` for `SetTelemetryRate` (immediate path, called by
  the [dispatcher](command-dispatcher.md)). Outside the bounds it answers `rate_hz`, which
  becomes `rejected{invalid: rate_hz}`, and the rate stays. A new rate applies to the period
  already running.
- `rateHz()`: the current rate.

**Rates:** the rate at boot comes from the [config store](config-store.md)
(`network.telemetry_rate_hz`, 10 Hz by default, applied at the next boot when changed);
1–50 Hz accepted, compiled-in. The rate survives a reconnect (`Hello` does not
reset telescope state) and resets on reboot.

**Inputs:** the snapshots in the field table below and free heap; `now` for `due`.

**Output:** a `Telemetry` message to the link's UDP sender.

**Snapshot:** current rate.

### Field table

Every telemetry field and the snapshot it comes from. Fields marked *new* were added
by the application core design.

| Field | Source |
| --- | --- |
| Telescope clock at sample time | `ControlSnapshot_t.nowUs`, the tick's time ([control loop](control-loop.md)) |
| Operating mode | `SupervisorOutputs_t.mode` ([supervisor](safety-supervisor.md)) |
| Fault reason (*new*, replaces "fault flags") | `SupervisorOutputs_t.faultReason` |
| Horizon limited (*new*) | `SupervisorOutputs_t.horizonLimited` |
| Per axis: angle, epoch, setpoint, output, limit state, feedback ok | `AxisSnapshot_t` ([axis](axis.md)) |
| Trajectory: ID, points buffered, current index, time to buffer end | `TrajectorySnapshot_t` ([trajectory executor](trajectory-executor.md)) |
| GPS: lat/lon/alt, UTC, age; absent without a fresh fix | [GPS](gps.md) fix, read on the network task |
| IMU: raw magnetometer and accelerometer vectors (tube frame), tube elevation, plausible | `ImuSnapshot_t` ([IMU](imu.md)) |
| Firmware version | build constant |
| Uptime | `ControlSnapshot_t.nowUs`: the clock counts from boot |
| Free heap | the runtime, passed as a value |
| Link stats | link snapshot ([link](link.md)) |
| Config source (stored or defaults), unsaved changes | `ConfigSnapshot_t` from the [config store](config-store.md), read on the network task; every fallback (nothing stored, unreadable, invalid) is `DEFAULTS` |
| Log lines dropped (*new*) | log forwarder snapshot ([log forwarder](log-forwarder.md)): lines lost while the link is up only |
| OTA confirmed (*new*) | OTA snapshot ([OTA](ota.md)) |
| Booted pending verify (*new*) | OTA snapshot's `bootedPendingVerify` ([OTA](ota.md)) |
| Last OTA failure (*new*) | OTA snapshot's `lastFailure` ([OTA](ota.md)) |
| Camera: state, live-view frames sent and dropped, photos failed, applied exposure and gain (*new*) | `CameraSnapshot_t` ([camera service](camera-service.md)), read on the network task |
| Control tick overruns (*new*) | control loop snapshot ([control loop](control-loop.md)) |

## Invariants

- One message per period at most; a late call sends one message, never a burst.
- All fields of a message come from the same published snapshot set, so mode,
  setpoints, and angles in one message agree with each other.
- Assembly never blocks or waits on a component.

## Variation points

- **New fields:** add a snapshot field, a row here, and the proto field. Nothing else
  changes.
- **Per-group rates** (e.g. GPS slower than axes) if bandwidth ever matters: several
  `due` timers over the same `assemble`.

## Methodology

- Snapshots are read from the control loop's published set plus the latest snapshots
  of components outside the tick (GPS, link, config, log forwarder, OTA, camera).
- Proto field bounds are fixed in nanopb `.options`, so the message has a fixed
  maximum size.

## Testing

**Unit:**

- `due` with scripted `now`: period, late call, rate change;
- `assemble` from a fixed snapshot set: every row of the field table lands in the
  right proto field (one test per group);
- `setRate` bounds.

**SIL only:** telemetry stream received by `ground-core` at the set rate.

**Bench only:** the stream over the real Wi-Fi, checked with
`telescope/tools/link_client.py --telemetry`.
