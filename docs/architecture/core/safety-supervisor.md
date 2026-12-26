# Safety Supervisor

Part of the [application core](00-overview.md).

## Responsibility

Owns the operating mode and makes every safety decision on the telescope. Once per
control tick it takes the current sensor and component state plus any pending mode
requests, and decides the mode, the fault reason, and a **permit** for each axis.
Other components only apply its outputs.

It does not move anything, read hardware, or know about the sky. Elevation safety
never depends on the ground station's mount model.

## Owned state

- `Mode`: `Hold`, `Manual`, `Trajectory`, `Fault`, `Updating`. Boots in `Hold`.
- `FaultReason` while in `Fault` (first cause wins; later causes are not recorded
  over it, except that a refused `ClearFault` re-latches it to the cause active then,
  so telemetry shows what still blocks clearing).
- Timers: how long the IMU has been implausible.
- Horizon latch (for hysteresis).
- Its `ConfigSection`: horizon limit and hysteresis band, slew-rate and acceleration
  caps per axis, IMU implausible timeout, trajectory settle timeout. The [config store](config-store.md) guarantees each value is
  within its compiled-in hard bounds (out-of-bounds config is rejected).

## Contract

**Step:** `step(now, SupervisorInputs) → SupervisorOutputs_t`, called once per tick by
the [control loop](control-loop.md) (step 3), after inputs are read. Mode requests and
gate checks drained in step 1 are decided here, with this tick's inputs. Within a step:

1. Find the active fault condition. In Hold, Manual, or Trajectory, one enters Fault.
2. Automatic transitions: link loss, update ended, trajectory end.
3. Requests, in queue order, each against the mode the previous one left. A request in
   the same tick as a new fault is decided in Fault (refused).
4. Permits, from the final mode.

**Inputs** (`SupervisorInputs`):

| Input | Source |
| --- | --- |
| `feedbackOk` per axis | [axis](axis.md) `measure` (this tick, step 2) |
| Limit switches: focus low/high, elevation low/high | `DigitalInput`, read by the control loop |
| `tubeElevation`, `plausible` | `ImuSnapshot_t` from [IMU](imu.md) |
| `LinkState` | link monitor ([link](link.md)) |
| Buffer empty, `endReached`, time of last point | [trajectory executor](trajectory-executor.md) |
| Focus target active | [focus control](setpoint-sources.md) |
| `settled` per az/el axis | [shaper](setpoint-sources.md) |
| Update active | [OTA](ota.md) snapshot |
| Mode-request intents | intent queue, drained by the control loop |

Mode-request intents: `StartTrajectory`, `AbortTrajectory`, `EnterManual`,
`StopManual`, `ClearFault`, `BeginUpdate`. Gate checks (answered without changing
mode): `ConfigSave`, focus moves. Both kinds reach the supervisor as a
`SupervisorRequest`; at most `MAX_REQUESTS_PER_STEP` (8, the intent-queue capacity) per
step. When an intent also has a second owner (manual
control, focus control, config store, OTA), the supervisor's acceptance is passed to
the control loop, which calls that owner in step 4; see
[control loop](control-loop.md).

**Outputs** (`SupervisorOutputs_t`):

| Output | Consumer |
| --- | --- |
| `mode` | control loop (setpoint source selection), telemetry |
| `faultReason` | telemetry |
| `permits[az, el, focus]` (`Permit_t`) | [setpoint sources](setpoint-sources.md) (shaper), [axis](axis.md) |
| `horizonLimited` | telemetry |
| `clearTrajectory`, `clearFocus` (on the transitions listed below) | control loop → executor, focus control |
| `RequestResult` per request, in queue order: accepted, or a `RejectReason` | control loop → second owner, or the command dispatcher as the response |

**Snapshot:** `mode`, `faultReason`, `horizonLimited`, permits.

### Transitions

Sign convention: positive elevation is up (away from the horizon).

| From | Trigger | Guard | To | Refusal reason |
| --- | --- | --- | --- | --- |
| Hold | `StartTrajectory` | buffer not empty | Trajectory | `trajectory empty` |
| Hold | `EnterManual` | — | Manual | — |
| Manual | `EnterManual` | — | Manual (new target) | — |
| Trajectory | `EnterManual` | never | — | `abort trajectory first` |
| Manual | `StartTrajectory` | buffer not empty | Trajectory | `trajectory empty` |
| Manual | `StopManual` | — | Hold | — |
| Manual | manual go-to reaches target, or its elevation stays blocked | — | Manual (az/el stopped) | — |
| Manual | `LinkState` not `Connected` | — | Hold | — |
| Trajectory | `AbortTrajectory` | — | Hold (buffer cleared) | — |
| Trajectory | `endReached` | az and el `settled`, or settle timeout after the last point | Hold | — |
| Trajectory | `LinkState` not `Connected` | — | Trajectory (continues to buffer end) | — |
| Hold | `BeginUpdate` | — | Updating | — |
| Hold, Manual, Fault, Updating | `AbortTrajectory` | — | unchanged (buffer cleared) | — |
| Manual, Trajectory, Fault | `BeginUpdate` | never | — | `stop motion first` / `clear fault first` |
| Updating | no update active or `LinkState` not `Connected` | — | Hold | — |
| Hold, Manual, Trajectory | fault condition (below) | — | Fault | — |
| Fault | `ClearFault` | no fault condition active now | Hold | `fault active` (`faultReason` re-latched to the active cause) |
| any but Updating | `ClearFault` | not in Fault | unchanged | `not in fault` |

A successful OTA ends in a reboot, not a transition. Leaving Trajectory (any cause)
and entering Fault or Updating clear the trajectory buffer; entering Fault or Updating
also clears the focus target, so nothing moves again without a new command. A
`StartTrajectory` in the tick that clears the buffer (an `AbortTrajectory` queued before it,
or the running trajectory ending) finds it empty and is refused. Intents not listed for a mode
(e.g. `StopManual` in Hold) are rejected with `not in <mode>`. Fault conditions
are not evaluated in Updating (outputs are already off). `ClearFault` in Updating gets
`not in <mode>`.

Refusal reasons are values of the core `RejectReason` enum (`core/reject_reason.hpp`),
shared with the other owners that decide requests (such as the
[trajectory executor](trajectory-executor.md)). It mirrors the wire enum in
`proto/command.proto`; the command dispatcher maps one to the other.
`not in <mode>`, `in <mode>`, and `updating` are all `WRONG_MODE`; the others map by name
(`trajectory empty` → `TRAJECTORY_EMPTY`, `fault active` → `FAULT_ACTIVE`, ...).

**Gates** (no mode change):

| Request | Allowed in | Refusal reason |
| --- | --- | --- |
| `ConfigSave` | Hold or Fault, with no focus target active | `axes moving` / `updating` |
| Focus move | Hold, Manual, Trajectory | `in <mode>` |

### Permits

| Mode | az | el | focus |
| --- | --- | --- | --- |
| Hold | outputs off | outputs off | gated by switches |
| Manual, Trajectory | caps | caps, horizon rule | gated by switches |
| Fault, Updating | outputs off | outputs off | outputs off |

- **Caps:** `maxRate`, `maxAccel` from config, never above the hard bounds.
- **Switch gate:** low switch active → `allowNegative = false`; high switch active →
  `allowPositive = false`. Applies to focus and elevation in every mode.
- **Horizon rule:** `tubeElevation ≤ horizon limit` → elevation
  `allowNegative = false` and `horizonLimited` set. It is released only above the
  limit plus the hysteresis band, so IMU noise at the limit does not toggle it.
  While the IMU is not `plausible`, the rule is applied as if at the limit (downward
  elevation blocked at once); the implausible timeout only decides when this becomes
  a Fault, and `horizonLimited` is set too. Azimuth is unaffected.
- "Outputs off" is a permit with both directions false and an `off` marker; the
  [axis](axis.md) calls `PwmOutput::stop()`.

## Invariants

- Exactly one mode at a time; every mode change happens inside `step`.
- In Fault and Updating, every permit is "outputs off".
- A permit never allows motion past an active limit switch, and never allows
  downward elevation at or below the horizon limit, in any mode. The horizon limit
  is a soft floor, not an exact one: azimuth motion on a tilted base, filter lag, and
  coasting can carry the tube a little below it. The configured limit includes a
  margin for that (Methodology, D32); the elevation limit switches protect the
  mechanism regardless.
- `maxRate` / `maxAccel` never exceed the compiled-in hard bounds (the config
  store rejects any config that would, so the supervisor does not clamp them again).
- **Fault conditions** (any one is a fault, which stops the whole telescope). When
  several start in the same tick, the first in this order is latched (axes in the order
  az, el, focus):
  - `feedbackOk == false` on any axis (`FeedbackLost{axis}`);
  - IMU `plausible == false` for longer than the timeout (`ImuImplausible`);
  - both limit switches of one axis active at once (`LimitSwitchStuck{axis}`).
- Fault is left only by `ClearFault`, and only when no fault condition is active.
- Downward elevation is never allowed while tube elevation is unknown (IMU not
  plausible).
- A trajectory always ends: by settling, or by the settle timeout.
- Link loss stops manual motion at once. A running trajectory continues to its
  buffer end, then Hold.
- **Horizon during a trajectory:** the [executor](trajectory-executor.md) keeps
  advancing in time; elevation is held by the permit while azimuth continues; once
  the permit clears, the [shaper](setpoint-sources.md) moves elevation back to the
  setpoint within `maxRate` / `maxAccel` (no catch-up burst).

## Variation points

- **Fault granularity.** Whole-telescope fault today (D24). Per-axis faults would add
  per-axis fault state and permits; the permit-per-axis output already allows it
  without changing consumers.
- **New fault conditions** (motor stall, over-current): add an input and a row; the
  output shape does not change.
- **New modes** (e.g. a calibration spin for the magnetometer): add rows to the
  transition table and a permit row.
- **Horizon source.** Today the accelerometer's tube elevation. A better orientation
  estimate replaces the `ImuSnapshot_t` input, not the rule.

## Methodology

- Pure state machine: same state, inputs, and `now` always give the same outputs.
  No I/O, no clock reads, no references to other components.
- Transition table and permit table are written as data-like code, so code review can
  compare them to this document: requests are a `switch` on the request with one case
  per row, listing the modes each accepts; automatic transitions and permits are a
  `switch` on mode.
- Fault reason is latched on entry; `ClearFault` re-evaluates the conditions in the
  same step, and re-latches the reason to the active cause if it is refused.
- Horizon margin (D32): the configured limit = the lowest tube elevation wanted +
  an allowance for base tilt (azimuth motion can lower the tube by up to the tilt) +
  stopping distance (IMU filter lag and coast at max elevation rate). Azimuth is
  never blocked by the horizon rule, so a trajectory never stalls on it.
- Debouncing: switches are used as read (mechanical switches with hardware
  filtering assumed). IMU plausibility uses the timeout above. Whether switches need
  a software debounce is open until the hardware is built.

## Testing

**Unit** (`host/test/safety_supervisor_test.cpp`): a table-driven test with one row per
mode and request (40 rows: the transition and gate tables plus `not in <mode>` for every
request not listed), asserting mode, `RequestResult`, and clear flags. Further cases:

- each fault condition from each of Hold, Manual, Trajectory, and the fault reason
  latched; none in Updating; the latch order when several start at once;
- `ClearFault` with the cause still active → stays in Fault, refused `fault active`, and
  the reason re-latched to the active cause; with no cause → Hold in the same step;
- requests decided in queue order, and a request in the tick a fault starts refused;
- permits per mode, and the switch gate on elevation and focus;
- IMU implausible just below / just above the timeout (scripted `now`); downward
  elevation blocked from the first implausible tick;
- horizon: elevation permit blocks negative motion at the limit, stays blocked inside
  the hysteresis band, clears above it; azimuth permit unchanged;
- trajectory end by settling and by settle timeout (unreachable last point);
- link loss: Manual → Hold (`Silent` or `Disconnected`), Trajectory continues to its
  end, Updating → Hold; update no longer active → Hold;
- `apply`: new caps and horizon limit on the next step, mode kept;
- clear flags on leaving Trajectory and entering Fault/Updating;
- `ConfigSave` refused in Hold while a focus target is active.

No fakes needed: inputs are plain values.

**SIL only:** limit switch and link drop scenarios end to end
([06](../06-testing-and-simulation.md)).

**Bench only:** stopping distance at the horizon (downward at max elevation rate)
and an azimuth sweep near the limit with a tilted base; together they set the
horizon margin.
