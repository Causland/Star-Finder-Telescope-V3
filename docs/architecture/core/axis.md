# Axis

Part of the [application core](00-overview.md).

Three instances: azimuth, elevation, focus.

## Responsibility

Measures one axis and drives its servo. Turns the Feedback 360's duty cycle into a
continuous multi-turn **axis angle**, closes the loop from shaped setpoint to angle,
applies the supervisor's permit, and writes the servo pulse.

It does not decide whether it may move (the permit says) or what a lost signal means
for the telescope (it only reports `feedback_ok`; the
[supervisor](safety-supervisor.md) decides).

Built from three pure parts and a thin shell:

- **Unwrapper:** duty cycle → shaft angle → multi-turn axis angle.
- **Controller (PID):** angle error → speed command.
- **Output map:** speed command → pulse width.
- **Shell:** reads `PulseCapture`, calls the three parts, applies the permit, writes
  `PwmOutput`.

## Owned state

- Unwrapper: last shaft angle, turn count, last sample time.
- Controller: integrator and previous error.
- `ConfigSection`: PID gains, gear ratio, direction sign, feedback duty range
  (calibration), PWM center, deadband, and max pulse offset, feedback stale timeout.
  The direction sign makes positive axis angle mean up for elevation (the
  supervisor's horizon rule relies on it) and outward for focus.

## Contract

**Step:** `step(now, setpoint | none, permit) → AxisSnapshot`, called by the
[control loop](control-loop.md) (step 7); writes `PwmOutput` in step 8.

**Inputs:**

| Input | Source |
| --- | --- |
| Shaped setpoint or none | [shaper](setpoint-sources.md) |
| `Permit` | [supervisor](safety-supervisor.md) |
| Feedback sample | `PulseCapture` |
| `now` | control loop |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Pulse width or `stop()` | `PwmOutput` |
| `AxisSnapshot {angle, setpoint, output, feedback_ok, limit_low, limit_high}` | supervisor (`feedback_ok`), shaper (measured angle), telemetry |

The limit fields in the snapshot are copied from the switch inputs by the control
loop, so telemetry reads one per-axis record.

## Invariants

- The angle is unwrapped on every tick in every mode, including Hold and Fault, so
  the axis angle stays correct while the outputs are off.
- `feedback_ok == false` when:
  - no sample, or the newest sample is older than the stale timeout;
  - the duty cycle or period is outside the calibrated range;
  - the shaft moved more than half a turn since the last sample. Wrap counting is
    only unambiguous below that, so the tick rate must keep shaft motion per sample
    under 180° at max speed.
- Setpoint none or an "outputs off" permit → `PwmOutput::stop()`, and the controller
  is reset (integrator cleared).
- A blocked direction in the permit → a command in that direction becomes zero speed
  (center pulse). The other direction still works.
- The pulse never exceeds center ± max pulse offset.

## Variation points

- **Feedback sensor.** Another encoder changes the unwrapper only; the axis angle
  contract stays.
- **Controller.** PID today; adding velocity feedforward from the shaper, or another
  control law, changes the controller part only.
- **Actuator.** A stepper or a different servo changes the output map and
  `PwmOutput` implementation.

## Methodology

- Unwrapper: shaft angle from the duty cycle using the calibrated range (Feedback 360
  datasheet: about 2.9 % to 97.1 %). A change bigger than 180° between samples is a
  wrap; it moves the turn count by one. Axis angle = (turns × 360° + shaft angle) /
  gear ratio, relative to power-on.
- Controller: proposed PID on angle error with integrator clamping (anti-windup) and
  derivative on measurement. Velocity feedforward from the shaper is a likely early
  addition; the form is decided when tuning.
- Output map: speed command in [−1, 1] → center ± deadband ± scaled offset, so small
  commands get past the servo's deadband.
- Gains and calibration come from the [config store](config-store.md) through
  `apply(section)` and take effect on the next tick.

## Testing

**Unit:** each pure part alone, then the shell with `PulseCapture` and `PwmOutput`
fakes:

- unwrapper: wraps both ways, multi-turn, gear ratio, stale sample, out-of-range duty,
  jump over half a turn;
- controller: step response sign and saturation, anti-windup, reset on none;
- output map: deadband, center, clamp;
- shell: permit off → `stop()`; blocked direction → center pulse; Hold keeps
  unwrapping.

**SIL only:** closed-loop behavior against the simulated servo (overshoot, settling)
for tuning.

**Bench only:** nothing in this component. MCPWM capture and LEDC accuracy belong to
the `platform_esp32` drivers.
