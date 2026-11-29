# Setpoint Sources

Part of the [application core](00-overview.md).

Covers the small components that produce axis targets other than the
[trajectory executor](trajectory-executor.md), and the shaper that every target
passes through.

## Responsibility

- **Manual control:** az/el target from `ManualMove`, either a rate (degrees per
  second per axis) or a go-to (axis angles).
- **Focus control:** focus target from `Focus`, either a go-to (axis angle) or a jog
  (a relative go-to: current position + delta). Positional only (D13), so a future
  autofocus on the ground needs no firmware change.
- **Hold:** no source. Az/el targets are none, and the axes turn their outputs off.
- **Shaper** (one per axis): turns any target into a setpoint that respects the
  axis's `Permit_t`: rate cap, acceleration cap, and blocked directions.

None of them decides the mode or reads hardware.

## Owned state

- Manual control: current manual target (rate or go-to), or none.
- Focus control: current focus target, or none.
- Shaper, per axis: shaped position and velocity, or "idle" when its target is none.
- `ConfigSection`: go-to settle tolerance per axis, focus default speed.

## Contract

**Operations:**

- Manual control: `set(target)` on an accepted `EnterManual`; `clear()` on
  `StopManual` or on leaving Manual; `target(now, shaped) → {az, el} | none`. A rate
  target integrates from the current shaped position. A go-to returns none once its
  shaper reports settled, so the outputs stop and the mode stays Manual.
- Focus control: `set(target, measured) → IntentResult` (a jog is resolved against
  the measured angle here); `target() → focus | none`. None once settled.
  `clear()` on entering Fault or Updating (supervisor `clearFocus`).
- Shaper: `shape(now, target | none, permit, measured) → setpoint | none` and a
  `settled` flag.

**Inputs:**

| Input | Source |
| --- | --- |
| `ManualMove`, `Focus` intents | [command dispatcher](command-dispatcher.md) via the intent queue, after the [supervisor](safety-supervisor.md) gate |
| Mode | supervisor; selects the source per [control loop](control-loop.md) step 5 |
| `Permit_t` per axis | supervisor |
| Measured angle | [axis](axis.md) `measure` (this tick, step 2) |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Shaped setpoint, or none | [axis](axis.md) |
| `settled` per axis | supervisor (trajectory end), manual and focus control (go-to done) |
| `IntentResult` | dispatcher |

**Snapshot:** manual target kind and value; focus target; per-axis shaped velocity
and `settled`.

## Invariants

- Shaped velocity never exceeds `maxRate`, and its change per tick never exceeds
  `maxAccel`, both from the permit.
- A blocked direction (permit) holds the shaped position: velocity in that direction
  is set to zero at once. This is the only case where the acceleration cap is
  bypassed, because stopping is always safe.
- When a shaper goes from idle to active, it starts at the **measured** angle with
  zero velocity. Leaving Hold (outputs off, the axis may have drifted) therefore never
  causes a jump.
- **Horizon during a trajectory:** the elevation shaper holds while
  `allowNegative` is false; when the permit clears, it moves toward the executor's
  current setpoint within the caps. There is no catch-up burst beyond `maxRate`.
- A target of none makes the shaper idle and its output none.
- Manual and focus targets never survive Fault or Updating: manual control is cleared
  on leaving Manual, focus control on entering Fault or Updating. After `ClearFault` or
  a failed OTA, nothing moves until a new command.
- `settled` means: the target is a fixed position, the shaped position equals it, and
  the measured angle is within the settle tolerance.

## Variation points

- **Motion profile:** trapezoidal (rate + acceleration caps) today. S-curve (jerk
  limit) changes only the shaper.
- **New sources** (e.g. a calibration spin for the magnetometer, a hand controller):
  a new source plus a row in the control loop's source selection. The shaper and
  axis are unchanged.
- **Autofocus:** stays on the ground station; uses `Focus` go-to as it is.

## Methodology

- The shaper is a pure function of its state, the target, the permit, and `now`
  (time step from the previous tick's `now`).
- For a go-to the shaper decelerates to stop at the target (trapezoidal profile).
  For a moving target (trajectory, manual rate) it tracks the target with the same
  caps.
- Manual rate commands have no deadman timer on board: link loss already ends Manual
  ([supervisor](safety-supervisor.md)).

## Testing

**Unit:** pure tests with scripted `now` and permits:

- rate and acceleration caps hold for large steps in the target;
- blocked direction stops at once; unblocked direction still moves;
- idle → active starts at the measured angle (simulated drift in Hold);
- horizon block then release: elevation rejoins the moving target within caps;
- go-to settles and reports `settled`; manual and focus go-to then return none;
- jog resolves to measured + delta;
- focus `clear()` leaves no target (no motion after Fault → Hold).

**SIL only:** manual moves and focus jogs into a limit switch from the ground station
([06](../06-testing-and-simulation.md)).

**Bench only:** nothing.
