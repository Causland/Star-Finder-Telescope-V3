# Axis

Part of the [application core](00-overview.md).

Three instances: azimuth, elevation, focus.

## Responsibility

Measures one axis and drives its servo. Turns the Feedback 360's duty cycle into a
continuous multi-turn **axis angle**, closes the loop from shaped setpoint to angle,
applies the supervisor's permit, and writes the servo pulse.

It does not decide whether it may move (the permit says) or what a lost signal means
for the telescope (it only reports `feedbackOk`; the
[supervisor](safety-supervisor.md) decides).

Built from three pure parts and a thin shell:

- **Unwrapper:** duty cycle → shaft angle → multi-turn axis angle.
- **Controller (PID):** angle error → speed command.
- **Output map:** speed command → pulse width.
- **Shell:** two calls per tick. `measure` reads `PulseCapture` and runs the
  unwrapper; `actuate` runs the controller and output map, applies the permit, and
  writes `PwmOutput`.

## Owned state

- Unwrapper: last shaft angle, turn count, last sample time, and `epoch` (how many
  times the turn count was lost since boot).
- Controller: integral term, previous measurement and its time, and filtered measured rate.
- Hold: whether the axis is holding at the setpoint, and the previous tick's error.
- `ConfigSection`: PID gains, integral limit, and derivative filter time constant,
  gear ratio, direction sign, feedback duty range (calibration) and valid period
  range, PWM center, deadband, and max pulse offset, servo speed curve (shaft speed just
  past the deadband and at max offset, measured on the bench), feedback stale timeout,
  max shaft speed (servo datasheet, with margin), hold band.
  The direction sign makes positive axis angle mean up for elevation (the
  supervisor's horizon rule relies on it) and outward for focus.
- Gear ratio, direction sign, and duty calibration define the angle reference, so they
  are **reboot-only** keys: changing them live would move the axis angle with no
  `epoch` change. `apply` keeps the values the axis was constructed with.
- The config store's bounds must guarantee `deadband ≤ max pulse offset ≤ PWM center`,
  `duty min < duty max`, and `hold band ≥ 0`; the axis does not re-check them.

## Contract

**Steps**, both called by the [control loop](control-loop.md):

- `measure(now) → AxisSnapshot_t` in step 2: unwraps the newest sample → angle and
  `feedbackOk`, so the supervisor and shapers see this tick's measurement.
- `actuate(now, Setpoint_t {position, velocity} | none, permit) → AxisSnapshot_t` in
  step 7; writes
  `PwmOutput` in step 8.

**Inputs:**

| Input | Source |
| --- | --- |
| Shaped setpoint (position and velocity) or none | [shaper](setpoint-sources.md) |
| `Permit_t` | [supervisor](safety-supervisor.md) |
| Feedback sample | `PulseCapture` |
| `now` | control loop |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Pulse width or `stop()` | `PwmOutput` |
| `AxisSnapshot_t {angle, epoch, setpoint, output, feedbackOk, limitLow, limitHigh}` | supervisor (`feedbackOk`), shaper (measured angle), telemetry, ground station mount model (`epoch`) |

The limit fields in the snapshot are copied from the switch inputs by the control
loop, so telemetry reads one per-axis record.

## Invariants

- The angle is unwrapped on every tick in every mode, including Hold and Fault, so
  the axis angle stays correct while the outputs are off.
- `feedbackOk == false` when:
  - no sample, or the newest sample is older than the stale timeout;
  - the period is outside its valid range, or the duty cycle is 0 or 1 (no
    signal). A duty cycle slightly outside the calibrated range is normal near the
    0°/360° wrap and clamps to the end of the turn;
  - the turn count is **ambiguous**: the time between the newest sample and the last
    unwrapped one × max shaft speed is 180° or more. Two readings within one turn
    cannot show a whole turn in between, so the time gap decides, not the angle
    change. Normal ticks keep the gap far below this; a stalled tick, an NVS save, or
    a feedback dropout may not.
- **Lost turn count.** On an ambiguous gap the unwrapper keeps its turn count,
  re-seeds from the newest shaft angle, and increments `epoch`. The axis angle may
  now be off by whole servo turns. `feedbackOk` is false for that tick, so the
  supervisor faults (`FeedbackLost`). The ground station sees the new `epoch` and
  re-calibrates that axis (IMU reading or a 1-star sync) before pointing again.
  Safety never relies on the axis angle (limit switches and accelerometer), so this
  is a pointing problem only.
- Setpoint none or an "outputs off" permit → `PwmOutput::stop()`, and the controller
  is reset (integrator cleared).
- A blocked direction in the permit → a command in that direction becomes zero speed
  (center pulse) and the controller is reset, so it does not wind up while held. The
  other direction still works.
- **Hold band.** Once the error reaches zero or changes sign within the hold band, the
  axis holds: center pulse, controller reset, until the error grows past the band. A
  hold band of 0 turns this off. Hold never starts before the target is reached, so a
  move smaller than the band is still carried out. Hold only applies while the setpoint
  moves slower than the servo's minimum speed (no feedforward): with feedforward the
  error sits near zero during a move, and holding would stutter it.
- The pulse never exceeds center ± max pulse offset.

## Variation points

- **Feedback sensor.** Another encoder changes the unwrapper only; the axis angle
  contract stays.
- **Controller.** Velocity feedforward plus PID today; another control law changes the
  controller part only.
- **Actuator.** A stepper or a different servo changes the output map and
  `PwmOutput` implementation.

## Methodology

- Unwrapper: shaft angle from the duty cycle using the calibrated range (Feedback 360
  datasheet: about 2.9 % to 97.1 %). The duty cycle falls as a pulse above center
  turns the shaft, so the map is inverted to keep "pulse above center" and "angle
  rises" the same direction. A change bigger than 180° between samples is a
  wrap; it moves the turn count by one. Axis angle = direction sign × (turns × 360° + shaft
  angle) / gear ratio, relative to power-on. The controller works in axis degrees; the
  direction sign is applied again when its command becomes a pulse.
- Controller: velocity feedforward plus PID on angle error, with integrator clamping
  (anti-windup).
  - Feedforward: the setpoint velocity × gear ratio is a wanted shaft speed, turned into
    a speed command through the servo's speed curve, the inverse of the output map:
    command = (|speed| − min speed) / (max speed − min speed). The bench servo's speed
    rises linearly from ≈ 45°/s just past the deadband to ≈ 710°/s at max offset, so this
    is right at every speed, where a single gain would be right at one speed only.
    Below the minimum speed it is 0: the servo cannot turn that slowly, and the hold
    band's bursts track instead.
  - Derivative: on the setpoint velocity minus the filtered measured rate. A setpoint
    step gives no kick, and a moving setpoint is not damped (derivative on measurement
    alone dragged against every move: −kD × 90°/s at cruise).
  - Without feedforward the bench shaft trailed the setpoint by ≈ 12° at 90°/s and ≈ 3°
    at 30°/s (shaft); the PID corrects only what the speed curve misses.
- Output map: speed command in [−1, 1] → center ± deadband ± scaled offset, so small
  commands get past the servo's deadband.
- Hold band: past its deadband the Feedback 360 starts at about 45°/s at the shaft and
  cannot go slower (bench, 2026-11-29), so every small correction overshoots: without a
  hold band the axis hunts about ±2° (shaft) around the target, whatever the gains.
  Holding once the target is reached stops the hunting. Tracking becomes short bursts,
  since sidereal rate at the shaft is far below that minimum speed: each burst catches
  up with the setpoint, then the axis holds until it trails by the band (bench: a 3°
  shaft band at 0.3°/s gave a 0.1 s burst every 10–15 s, error −3° to +0.7°). Set the
  band just above the hunting amplitude, in axis degrees (shaft degrees ÷ gear ratio).
- Gains and limits come from the [config store](config-store.md) through
  `apply(section)` and take effect on the next tick; the reboot-only keys above take
  effect at the next boot.

## Testing

**Unit:** each pure part alone, then the shell with `PulseCapture` and `PwmOutput`
fakes:

- unwrapper: wraps both ways, multi-turn, stale sample, out-of-range period or duty,
  duty just outside calibration clamps, feedback returning after a dropout →
  ambiguous;
  a gap long enough for a full turn between two samples with the same shaft angle →
  `feedbackOk` false and `epoch` incremented; a short gap with a large angle change
  is a normal wrap;
- controller: step response sign and saturation, anti-windup, reset on none;
- output map: deadband, center, clamp;
- output map inverse (speed command): zero at or below the minimum speed and without a
  speed curve, linear along it, full command past the maximum, NaN → 0;
- controller derivative: none when moving with the setpoint, pushes toward the setpoint
  velocity;
- shell: feedforward through the speed curve with the gear ratio and direction sign;
  none below the servo's minimum speed; a moving setpoint never holds; a blocked
  direction blocks it;
  gear ratio and direction sign; permit off → `stop()`; blocked direction →
  center pulse without integrator windup; Hold keeps unwrapping; `apply` keeps the
  angle reference; hold band: a move inside the band still drives, reaching or
  crossing the target holds, holds while the setpoint stays within the band, leaves
  past it, no windup while held, a stop forgets the hold.

**SIL only:** closed-loop behavior against the simulated servo (overshoot, settling)
for tuning.

**Bench only:** nothing in this component. MCPWM output and capture accuracy belong to
the `platform_esp32` drivers.
