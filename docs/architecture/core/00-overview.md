# Application Core — Overview

The application core (`telescope/components/core`) is all of the telescope firmware's
logic: portable C++26 with no ESP-IDF headers
([02](../02-telescope-firmware.md#layers)). These documents describe it at the
**contract level**: what each component owns, what crosses between components, what
is expected to change, and how each part is tested. They stop short of class and
method definitions; signatures appear only as sketches for the
[hardware interfaces](hardware-interfaces.md).

The execution model is one loop per core (D14,
[02](../02-telescope-firmware.md#execution-model)), but no contract here depends on it:
each holds under any scheduling.

## Components

![Application core components](diagrams/components.svg)

**Inside the control tick** (run by the [control loop](control-loop.md) in a fixed
order):

| Component | Owns |
| --- | --- |
| [Safety supervisor](safety-supervisor.md) | Mode, fault reason, per-axis permits; every safety decision |
| [Trajectory executor](trajectory-executor.md) | Uploaded trajectory buffer; interpolated az/el target |
| [Setpoint sources](setpoint-sources.md) | Manual control, focus control, shapers (rate/accel caps, blocked directions) |
| [Axis](axis.md) ×3 | Multi-turn axis angle, controller, servo output |
| [IMU](imu.md) | Filtered tube elevation, plausibility, raw vectors |
| [Control loop](control-loop.md) | Tick order, intent queue, published snapshot set |

**Outside the tick** (bounded steps, never stall the tick):

| Component | Owns |
| --- | --- |
| [Link](link.md) | Framing, link monitor (`LinkState`), sockets, ground station address |
| [Command dispatcher](command-dispatcher.md) | Shape validation, routing each command to its owner |
| [Telemetry](telemetry.md) | Periodic telemetry message from snapshots |
| [Config store](config-store.md) | Parameter table, validated config, persistence |
| [GPS](gps.md) | NMEA parsing, fix, position, UTC |
| [Camera service](camera-service.md) | Live view and capture |
| [Log forwarder](log-forwarder.md) | Log queue to the ground station |
| [OTA](ota.md) | Firmware update session, post-update confirmation |

Below them all: the [hardware interfaces](hardware-interfaces.md), one implementation
per platform and one shared fake for tests.

## One control tick

![One control tick](diagrams/control-tick.svg)

The scheduler reads `Clock` once and calls `tick(now)`. In order, the control loop:

1. Drains queued intents (commands); single-owner ones are answered now.
2. Reads the inputs, including the latest link and OTA snapshots.
3. Runs the supervisor, which also decides mode requests and gates.
4. Applies its decisions: second owners of accepted commands, buffer and focus clears.
5. Picks the setpoint source for the mode.
6. Shapes each target within its permit.
7. Steps each axis.
8. Writes the outputs.
9. Publishes one consistent snapshot set.

No component calls another during the tick; values pass between them through the
control loop. Details in [control loop](control-loop.md).

## Command dispatch

![Command dispatch](diagrams/command-dispatch.svg)

The [dispatcher](command-dispatcher.md) checks each request's shape, then takes one
of two paths:

- **Immediate:** requests that don't touch control state are answered at once from
  snapshots or by their owner, stamped with the dispatcher's `now`.
- **Queued:** everything else becomes an `Intent`. The control loop drains it at the
  start of the next tick, and the owner's `IntentResult`, stamped with that tick's
  `now`, is the response. That timestamp is the "handling time" the ground station's
  time sync relies on ([05](../05-pointing-and-time.md#time)).

### Command owners

The owner of a command is the component whose state it changes; the owner alone
decides accept or reject. When a command needs a mode check, the supervisor answers
first and the second owner is asked only if it allows the command.

| Command | Path | Owner |
| --- | --- | --- |
| `Hello`, `Ping` | immediate | dispatcher (versions, `now`) |
| `SetTelemetryRate` | immediate | [telemetry](telemetry.md) |
| `TrajectoryAppend` | queued | [trajectory executor](trajectory-executor.md) |
| `TrajectoryStart`, `TrajectoryAbort` | queued | [supervisor](safety-supervisor.md) (Start also needs a non-empty buffer) |
| `ManualMove` | queued | supervisor (mode) → manual control ([setpoint sources](setpoint-sources.md)) |
| `Focus` | queued | supervisor gate → focus control ([setpoint sources](setpoint-sources.md)) |
| `CameraConfig`, `LiveView`, `Capture` | immediate | [camera service](camera-service.md) |
| `ConfigGet` | immediate | [config store](config-store.md) |
| `ConfigSet`, `ConfigReset` | validated and staged by the config store → queued (control loop applies) → committed on the result | config store |
| `ConfigSave` | queued | supervisor gate → config store writes on the result |
| `ClearFault` | queued | supervisor |
| `OtaBegin` | queued | supervisor gate (Hold → Updating) → [OTA](ota.md) |

## Operating modes

![Operating modes](diagrams/modes.svg)

| Mode | az/el | Focus |
| --- | --- | --- |
| Hold | outputs off | moves allowed, gated by switches |
| Manual | manual control | moves allowed |
| Trajectory | trajectory executor | moves allowed |
| Fault | outputs off | outputs off |
| Updating | outputs off | outputs off |

- Any fault stops the whole telescope until `ClearFault` (D24).
- The horizon limit is enforced at runtime: elevation stops at the limit, and azimuth
  continues (D25). Downward elevation is also blocked while the IMU is implausible.
- `ManualMove` during a trajectory is refused with `abort trajectory first` (D27).

The full transition table is in the [safety supervisor](safety-supervisor.md#transitions).

## Testability rules

Every contract follows these rules so that no part of the core can only be tested on
hardware:

1. **Pure step, thin shell.** A component's logic is a deterministic function of its
   state, its inputs, and `now`. I/O sits in shells that contain no decisions.
2. **Time is an argument.** Components never read `Clock`; the scheduler passes
   `now`. Tests script time exactly.
3. **Values between components.** Components exchange snapshots, intents, and results
   by value, never references to each other. Each component is tested alone with
   plain values. The same rule defines the only hand-offs a multi-core execution
   model would need: intents in, snapshots out, and snapshots of outside components
   read in ([control loop](control-loop.md#what-it-requires-of-the-scheduler)).
4. **Hardware only through interfaces.** Each interface has one shared fake in
   `host/test`.
5. **Config by value.** Components receive their `ConfigSection` through
   `apply(section)`; nothing reads a global config.

Each component doc ends with a **Testing** section in three parts:

- **Unit:** what the host unit tests cover.
- **SIL only:** the thin shells covered by end-to-end tests against `telescope-sim`
  ([06](../06-testing-and-simulation.md)).
- **Bench only:** what only real hardware can test. Outside `platform_esp32` drivers
  this is always "nothing".

## Shared names

Plain-data structs carry the `_t` suffix ([style guide](../../cpp-style-guide.md)).

| Name | Meaning |
| --- | --- |
| `Mode` | `Hold`, `Manual`, `Trajectory`, `Fault`, `Updating` |
| `FaultReason` | why Fault was entered: `FeedbackLost{axis}`, `ImuImplausible`, `LimitSwitchStuck{axis}` |
| `Permit_t` | `{allowPositive, allowNegative, maxRate, maxAccel}` per axis, or "outputs off" |
| `SupervisorInputs` / `SupervisorOutputs_t` | the supervisor's step input and output bundles |
| `AxisSnapshot_t` | `{angle, epoch, setpoint, output, feedbackOk, limitLow, limitHigh}`; `epoch` counts lost turn counts |
| `TrajectoryPoint_t` | `{t, az, el}`: telescope clock µs, axis angles in degrees |
| `TrajectorySnapshot_t` | `{id, buffered, index, timeToEnd}` |
| `ImuSnapshot_t` | `{accelG, magUT, tubeElevationDeg, plausible}` |
| `LinkState` | `Connected`, `Silent`, `Disconnected` |
| `Intent` / `IntentResult` | typed command for an owner; the owner's `ok` or `rejected{reason}` |
| `ConfigSection` | one component's slice of the config, passed via `apply(section)` |
| `now` | telescope monotonic time, µs since boot |

## Documents

- [Hardware interfaces](hardware-interfaces.md)
- Control tick: [control loop](control-loop.md),
  [safety supervisor](safety-supervisor.md),
  [trajectory executor](trajectory-executor.md),
  [setpoint sources](setpoint-sources.md), [axis](axis.md), [IMU](imu.md)
- Command path: [link](link.md), [command dispatcher](command-dispatcher.md),
  [telemetry](telemetry.md)
- Services: [config store](config-store.md), [GPS](gps.md),
  [camera service](camera-service.md), [log forwarder](log-forwarder.md),
  [OTA](ota.md)
