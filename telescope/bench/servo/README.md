# Servo Bench

A standalone ESP-IDF app that drives one Parallax Feedback 360 through the firmware's
real drivers (`McpwmPwmOutput`, `McpwmPulseCapture`) and `core::Axis`. Use it to check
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
servo stops and the controller resets between commands. Exit the monitor with `Ctrl+]`.

| Command | Does |
| --- | --- |
| `stop` | No pulses (servo unpowered) |
| `pulse <us>` | Open loop: a fixed pulse width |
| `sweep <from> <to> <step> <dwell_ms>` | Open loop: stepped pulse widths; prints `sweep,<pulse_us>,<speed_dps>,<ok>` per step |
| `goto <deg>` | Closed loop through `core::Axis` to a shaft angle since power-on |
| `gains <kp> <ki> <kd>` | PID gains (default `0.01 0 0.0005`) |
| `stream <hz>` | CSV rows at up to 100 Hz; `0` stops |
| `status` | CSV header and one row |

CSV columns: `t_ms, high_us, period_us, duty, angle_deg, feedback_ok, epoch,
setpoint_deg, pulse_us`. To save a run, copy it from the monitor, or run
`idf.py monitor | tee run.csv` and filter lines that start with a digit.

## Checks

Run them in order: check 5 closes the loop, and is only safe once check 1 passes.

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
   - The angle should get within about 2° of the target with little overshoot.
   - At the target, `pulse_us` keeps flipping between ≈ 1470 and ≈ 1540, and the angle
     hunts ±2° about every 0.25 s. Gains do not remove this: past its deadband the
     servo starts at about 45°/s, so every correction overshoots (see Measured).
   - Keep `ki` at 0. `gains 0.02 0.05 0` winds up into a ±40° oscillation.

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

Closed-loop settling error is limited to ±2° (shaft) by that 45°/s minimum speed, not by
the gains. Update the axis defaults from this table once the config store exists.
