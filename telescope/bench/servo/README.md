# Servo Bench

A standalone ESP-IDF app that drives one Parallax Feedback 360 through the firmware's
real drivers (`McpwmPwmOutput`, `McpwmPulseCapture`), `core::Shaper`, and `core::Axis`. Use it to check
the servo assumptions in [axis.md](../../../docs/architecture/core/axis.md) before the
telescope is assembled. It is not part of the firmware image.

## Wiring

| Feedback 360 wire | Connect to |
| --- | --- |
| White (control) | ESP32 GPIO 18 |
| Yellow (feedback) | ESP32 GPIO 19 |
| Red (power) | Separate 5–6 V supply, at least 1 A |
| Black (ground) | That supply's ground **and** an ESP32 GND pin |

- Do not power the servo from the ESP32's 3.3 V pin.
- Check the feedback line's voltage in the Feedback 360 datasheet before wiring it. If
  it is above 3.3 V, put a divider between it and GPIO 19.
- Pins are constants at the top of `main/main.cpp`. Avoid strapping pins 0, 2, 5, 12, 15.
- Nothing on the shaft but a horn: the closed-loop check spins it several turns.

## Build and run

From this directory, in an ESP-IDF shell:

```bash
idf.py -B build build flash monitor
```

Type `help` at the `bench>` prompt. Every command replaces the previous one, and the
servo stops and the controller and shaper reset between commands. Exit the monitor with `Ctrl+]`.

| Command | Does |
| --- | --- |
| `stop` | No pulses (servo unpowered) |
| `pulse <us>` | Open loop: a fixed pulse width |
| `sweep <from> <to> <step> <dwell_ms>` | Open loop: stepped pulse widths; prints `sweep,<pulse_us>,<speed_dps>,<ok>` per step |
| `goto <deg>` | Closed loop through `core::Shaper` and `core::Axis` to a shaft angle since power-on; prints `settled,<ms>` once settled |
| `track <dps>` | Closed loop: the target moves from the current angle at a constant rate, through the shaper |
| `hold <deg>` | Hold band (default `3`); `0` turns hold off |
| `caps <dps> <dps2>` | Shaper rate and acceleration caps (default `90 180`); a running `goto`/`track` restarts from the current angle with them |
| `gains <kp> <ki> <kd>` | PID gains (default `0.01 0 0.0005`) |
| `stream <hz>` | CSV rows at up to 100 Hz; `0` stops |
| `status` | CSV header and one row |

CSV columns: `t_ms, high_us, period_us, duty, angle_deg, feedback_ok, epoch,
setpoint_deg, pulse_us, shaped_dps, settled`. `setpoint_deg` is the shaped setpoint;
`settled` uses a 3° tolerance (the default hold band). To save a run, copy it from the monitor, or run
`idf.py monitor | tee run.csv` and filter lines that start with a digit.

## Checks

Run them in order: checks 5 and 6 close the loop, and are only safe once check 1 passes.

1. **Direction.** `stream 10`, then `pulse 1600`. The **duty column should fall** and
   `angle_deg` should rise. If the duty rises instead, the inverted map in
   `ShaftUnwrapper::shaftDeg` is backwards: do not run check 5; report it so the map
   is flipped. Repeat with `pulse 1400`: everything reverses. `stop`.
2. **Feedback calibration.** `stream 100`, `pulse 1545` (slow), let it make a few turns,
   `stop`. In the CSV, the lowest and highest `duty` values are the real `dutyMin` and
   `dutyMax`; the range of `period_us` sets `periodMinUs`/`periodMaxUs`. Note how far
   readings go past the datasheet 0.029 / 0.971 near the wrap.
3. **Deadband and speed curve.** `sweep 1500 1720 5 1500`, then `sweep 1500 1280 5 1500`.
   - The first pulse with non-zero speed on each side gives `deadbandUs` (and shows
     whether `centerUs` really is 1500).
   - Speed at 1720/1280 gives `maxShaftSpeedDps` (configure it above the measured
     value, with margin).
   - Above the deadband, speed should rise roughly linearly with pulse width: the output
     map assumes it.
4. **Feedback health.** `stream 100`, `pulse 1550`. `feedback_ok` should stay 1 and
   `period_us` steady (≈ 1100). Pull the yellow wire for a second and reconnect it:
   `feedback_ok` goes 0 while it is out, and `epoch` rises by one when it returns
   (the turn count is ambiguous after the gap). `stop`.
5. **Closed loop** (only after check 1). `stream 50`, then `goto 90`, `goto 0`,
   `goto 720`, `goto 0`.
   - The angle should stop within the 3° hold band of the target, with `pulse_us` at
     center (1506) and the shaft still.
   - With `hold 0`, `pulse_us` keeps flipping between ≈ 1470 and ≈ 1540 instead, and
     the angle hunts ±2° about every 0.25 s. Gains do not remove this: past its
     deadband the servo starts at about 45°/s, so every correction overshoots.
   - Keep `ki` at 0. `gains 0.02 0.05 0` winds up into a ±40° oscillation.
6. **Tracking.** `stream 100`, `track 0.3` (a plausible shaft rate for sidereal
   tracking through the gears) for 30 s, then `stop`. The shaft should stay still,
   then catch up in a short burst whenever `setpoint_deg − angle_deg` reaches the band.
7. **Shaper.** `stream 50`, then `goto 360`. `setpoint_deg` should ramp: `shaped_dps`
   rises by 3.6 per row (180°/s² at 50 rows/s) to 90, holds, and ramps down, landing on
   360 with `shaped_dps` 0. Expect `settled,<ms>` at about 4.5 s (360/90 + 90/180) plus
   however long the angle takes to come within 3°. Note how far `angle_deg` trails
   `setpoint_deg` at 90°/s. Then `caps 30 60`, `goto 0`: same shape, slower, about 12.5 s.

## Measured (2026-11-29, one Feedback 360)

| Value | Measured | Bench config |
| --- | --- | --- |
| Duty range | 0.0295–0.9713 | 0.029 / 0.971 (datasheet) |
| Feedback period | 1116–1117 µs | 950–1250 µs |
| No motion | 1478–1534 µs | center 1506, deadband 30 |
| Slowest motion | ≈ 45°/s just past the deadband | — |
| Speed slope | ≈ 3.5 °/s per µs | — |
| Max speed | ≈ 680°/s at ±210 µs | max offset 220, max speed 900 |
| Gains | 0.01 / 0 / 0.0005: 1–4° overshoot on 90° and 720° moves | default |
| Hunting without hold | ±2° every ≈ 0.25 s, whatever the gains | — |
| Hold band 3° | Still at the target, final error ≤ 1.5° | default |
| Tracking 0.3°/s | 0.1 s burst every 10–15 s, error −3.0° to +0.7° | — |
| Tracking 5°/s | ≈ 1.3 bursts/s, error −3.3° to +1.0° | — |

Update the axis defaults from this table once the config store exists. Angles here are
shaft degrees; the axis config takes the hold band in axis degrees (÷ gear ratio).

## Measured: shaper (2026-11-30, same servo, check 7)

Default gains and 3° hold band; settle tolerance 3°.

| Run | Shaped profile | Real shaft |
| --- | --- | --- |
| `goto 360`, caps 90/180 | Peak 90.0°/s and 180°/s²; never past the target; lands at 4.48 s, `settled,4519` | Trails the setpoint by 12.1° on average (13.1° max) while cruising; stops at 361.06° (1.37° peak overshoot), pulse at center |
| `goto -360`, caps 30/60 | Peak 30.0°/s and 60°/s²; never past the target; lands at 12.50 s, `settled,12519` | Trails by 3.2° on average (5.8° max); stops at −361.06° (1.06° overshoot) |
| `track 5`, caps 90/180 | Starts at the measured angle (no jump); briefly 6.9°/s while closing the gap, then exactly 5.000°/s with no lag; `settled` never set | 1.3 hold-band bursts/s; setpoint − angle −0.8° to +3.3° |

The trailing during moves came from the axis's low-gain PD controller, whose derivative
also dragged against every move. Velocity feedforward fixed it (below).

### With velocity feedforward (2026-11-30)

Speed curve `minSpeedDps` 45, `maxSpeedDps` 710; derivative on the setpoint velocity minus
the measured rate. Same runs; the shaped profile is unchanged.

| Run | Shaft trails setpoint (mean / max) | Stop | Before feedforward |
| --- | --- | --- | --- |
| `goto 360`, caps 90/180 | 1.2° / 3.0° | 360.37° (0.68° peak overshoot) | 12.1° / 13.1°; 361.06° |
| `goto -360`, caps 30/60 | 1.9° / 4.7° | −359.66° (no overshoot) | 3.2° / 5.8°; −361.06° |
| `track 5` | error −1.4° to +3.3°, 11 bursts in 9 s | — | −0.8° to +3.3°, 12 bursts |

30°/s and 5°/s are below the servo's 45°/s minimum, so they get no feedforward; their
gain comes from the derivative change, and tracking still runs on hold-band bursts.
`settled` reads 1 on the first tick of `track` (the target has not moved yet).
