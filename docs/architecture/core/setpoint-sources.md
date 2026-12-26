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
- Shaper, per axis: shaped position and velocity, or "idle" when its target is none;
  the previous tick's target and `now`.
- `ConfigSection`: go-to settle tolerance per axis (`ShaperConfig_t`; at or above that
  axis's hold band, which is as close as the servo settles). Focus speed comes from
  the supervisor's focus caps in its permit, like every other axis.

## Contract

**Operations:**

- Manual control: `set(target)` (rate or go-to) on an accepted `EnterManual`;
  `clear()` on `StopManual` or on leaving Manual;
  `target(now, position, settled, elPermit) → {az, el} | none`. `position` is each axis's
  previous shaped position, or its measured angle while that shaper is idle;
  `settled` is the previous tick's az and el shapers both settled. A rate target is
  `position + rate·dt` (dt since the previous call, 0 on the first), so it stays one
  tick ahead of the axis and never runs away while a direction is blocked. A go-to
  returns none once settled, so the outputs stop and the mode stays Manual. When the
  elevation permit blocks the direction toward the target for 1 s (a limit switch or the
  horizon), the go-to takes the elevation it stopped at as its target: azimuth still
  finishes, the go-to then ends and the servos are unpowered, and elevation does not move
  again when the block clears. A shorter block, such as an IMU dropout, only pauses it: an
  IMU implausible for longer faults first (default 0.5 s).
- Focus control: `set(move, measured)` (a jog is resolved against the measured angle
  here, once); `target(settled, permit, measured) → focus | none`. None once settled,
  or once this tick's focus permit blocks the direction from the measured angle toward
  the target (a limit switch): a move into a switch never settles, so it ends there,
  on any tick including the first, and the servo is unpowered. The response was already
  `ok`; telemetry shows the active switch. A released switch does not restart it. `clear()` on
  entering Fault or Updating (supervisor `clearFocus`). It has no refusal of its own:
  the supervisor's focus-move gate is the only check, so the response is always `ok`
  after the gate.
- Go-to completion (manual and focus) ignores the `settled` flag on the first call
  after `set`, because that flag describes the previous target.
- Shaper: `shape(now, target | none, permit, measured) → ShaperOutput_t` (shaped
  setpoint `Setpoint_t {position, velocity}` or none, and `settled`); `apply(config)`.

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
| Shaped setpoint (`Setpoint_t`: position and velocity), or none | [axis](axis.md), which feeds the velocity forward |
| `settled` per axis | supervisor (trajectory end), manual and focus control (go-to done) |

**Snapshot:** manual target kind and value; focus target; per-axis shaped velocity
and `settled`.

## Invariants

- Shaped velocity never exceeds `maxRate`, and its change per tick never exceeds
  `maxAccel`, both from the permit.
- Caps lowered mid-move (a config change) never cause a jump or an overshoot: the shaper
  decelerates to a lower `maxRate`, and a lower `maxAccel` applies once it is at rest,
  because braking with it from the present speed could run past the target.
- A blocked direction (permit) holds the shaped position: velocity in that direction
  is set to zero at once. This is the only case where the acceleration cap is
  bypassed, because stopping is always safe.
- When a shaper goes from idle to active, it starts at the **measured** angle with
  zero velocity. Leaving Hold (outputs off, the axis may have drifted) therefore never
  causes a jump.
- **Horizon during a trajectory:** the elevation shaper holds while
  `allowNegative` is false; when the permit clears, it moves toward the executor's
  current setpoint within the caps. There is no catch-up burst beyond `maxRate`.
- A target of none, or an "outputs off" permit, makes the shaper idle and its output
  none. It restarts from the measured angle when both are back, since an unpowered axis
  may have drifted.
- Manual and focus targets never survive Fault or Updating: manual control is cleared
  on leaving Manual, focus control on entering Fault or Updating. After `ClearFault` or
  a failed OTA, nothing moves until a new command.
- `settled` means: the shaped position equals the target with zero shaped velocity
  (so the target is not moving), and the measured angle is within the settle
  tolerance.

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
- Each tick the wanted velocity is the target's velocity (its change since the previous
  tick) plus the braking speed: the fastest speed, relative to the target, that still
  stops on it at `maxAccel`, solved for the discrete step
  (v²/2a + v·dt/2 = distance). It is capped at `maxRate`, then limited to a change of
  `maxAccel`·dt. When a step would reach the target and the landing speed is within
  the acceleration limit, the position lands exactly on it. A fixed target is reached
  with no overshoot, and a moving one is tracked with no lag (a pure braking curve
  would lag by v²/2a: 0.05° at 1°/s and 10°/s²).
- Manual rate commands have no deadman timer on board: link loss already ends Manual
  ([supervisor](safety-supervisor.md)).

## Testing

**Unit:** pure tests with scripted `now` and permits (shaper:
`host/test/shaper_test.cpp`):

- rate and acceleration caps hold for large steps in the target; a go-to lands
  exactly on the target with no overshoot, in the trapezoidal time; a short go-to
  peaks below the rate cap;
- a moving target is tracked with no lag; a lowered rate cap is reached by decelerating; the time
  step comes from the previous call;
- "outputs off" goes idle;
- blocked direction stops at once; unblocked direction still moves;
- idle → active starts at the measured angle (simulated drift in Hold);
- horizon block then release: elevation rejoins the moving target within caps;
- go-to settles and reports `settled`; manual and focus go-to then return none; a
  stale `settled` from the previous move is ignored on the first tick
  (`host/test/manual_control_test.cpp`, `focus_control_test.cpp`);
- manual rate: starts at the position, stays one tick ahead; with a real shaper it
  reaches the rate within the acceleration cap, and a blocked direction leaves no
  catch-up burst when it clears;
- jog resolves to measured + delta, once;
- a focus move blocked by its switch ends (also on the first tick, toward a pressed
  switch) and does not restart when the switch is released; a move away from a pressed
  switch continues (`focus_control_test.cpp`; in the loop, `control_loop_test.cpp`: the
  servo stops and `ConfigSave` is accepted);
- a manual go-to with elevation blocked for the timeout ends once azimuth has settled, and
  does not restart when the block clears; a shorter block only pauses it
  (`manual_control_test.cpp`; in the loop, `control_loop_test.cpp`);
- manual and focus `clear()` leave no target (no motion after Fault → Hold).

**SIL only:** manual moves and focus jogs into a limit switch from the ground station
([06](../06-testing-and-simulation.md)).

**Bench only:** the servo bench's `goto` and `track` run through the shaper
(`telescope/bench/servo/README.md`, check 7): how far the real axis trails the shaped
setpoint at the rate cap, and how long `settled` takes with the hold band.
