# Control-Loop Bench

A standalone ESP-IDF app that runs `core::ControlLoop` at 100 Hz on the ESP32. Azimuth
and elevation are real Parallax Feedback 360s through the firmware's drivers. Focus is a
**virtual servo**: software that moves a simulated shaft along the measured speed curve
and reports it as Feedback 360 duty. Without it the supervisor would see no feedback on
that axis and fault at once. The elevation limit switches are real; focus's read open.
A magnetometer on I2C is read by the `mag` command; it does not feed the loop yet. Link
state, tube elevation, and IMU plausibility are console settings. It is not part of the
firmware image.

It runs on the same runtime as the firmware (`esp32::Runtime`): the control loop on
core 1, the Wi-Fi access point and TCP command link on core 0. The serial console and
a network client therefore drive the same loop.

Use it to check that the tick runs commands, modes, trajectories, and faults on real
hardware, at the real rate, with the real servo's response.

## Wiring

| Servo | Control (white) | Feedback (yellow) |
| --- | --- | --- |
| Azimuth | GPIO 18 | GPIO 19 |
| Elevation | GPIO 25 | GPIO 26 |

Both servos are powered from their own 5–6 V supply, as for the
[servo bench](../servo/README.md#wiring). The supply's ground must also go to ESP32 GND:
without it the feedback inputs read noise (both axes fault at boot) and a servo can spin
on its floating control line. Elevation reuses the azimuth servo's measured configuration.

| Elevation limit switch | Wiring |
| --- | --- |
| Low | GPIO 32 to GND |
| High | GPIO 33 to GND |

Normally-open, no external resistor (internal pull-up; pressed reads low). An unwired
switch reads open. A jumper from the pin to GND stands in for a held switch.

Magnetometer (GY-271 board with a QMC5883P): VCC to 3V3, GND to GND, SDA to GPIO 21,
SCL to GPIO 22; DRDY unconnected; no external pull-ups (the bus enables the internal
ones). Without it the bench still runs: boot prints
`magnetometer: no QMC5883P at 0x2C (...)` and `mag` prints `mag,none`.

## Build and run

Prerequisite: `telescope/sdkconfig.local` with the Wi-Fi credentials, as for the firmware
(see [../../README.md](../../README.md)); the build fails without it.

From this directory, in an ESP-IDF shell:

```bash
idf.py -B build build flash monitor
```

To drive it over Wi-Fi, join the bench's access point and, from `telescope/`, run
`python3 tools/link_client.py --motion`. The matching `result,<tag>,...` lines print on
the console; network requests use tags below 0x80000000.

Console commands are intents: each prints `sent,<tag>,<what>`, with tags from 0x80000001
up (local tags, never sent to the network), and the tick that decides it prints
`result,<tag>,ok` or `result,<tag>,<reason>`. `sent` is `busy` if the runtime's intent
queue is full. Mode changes print
`mode,<mode>,<fault cause>`. Angles are shaft degrees (gear ratio 1). Caps: az 90°/s
and 180°/s², el and focus 30°/s and 60°/s².

| Command | Does |
| --- | --- |
| `goto <az> [el]` | Manual go-to; ends with outputs off, still in Manual |
| `rate <az_dps> [el_dps]` | Manual rate move |
| `stop` | StopManual: back to Hold |
| `track <az_dps> <s> [step_s]` | Upload points from the current az at a rate, starting in 2 s, one every `step_s` (default 1); then start. While one runs, a new `track` splices into it |
| `point <az> <el> <in_s>` | One-point trajectory (a go-to by time); ends in Hold once settled |
| `abort` | AbortTrajectory |
| `clear` | ClearFault |
| `focus <deg>`, `jog <deg>` | Focus go-to or jog (virtual axis) |
| `tube <deg>` | Tube elevation the IMU reports (default 45; horizon at 10, release at 12) |
| `imu ok\|bad` | IMU plausibility; `bad` for over 0.5 s faults |
| `link auto\|up\|silent\|down` | Link state the supervisor sees: `auto` (default) follows the real Wi-Fi link, the rest override it. With no client, `auto` means disconnected, so Manual drops to Hold; use `link up` for console-only runs |
| `stream <hz>`, `status` | CSV rows |
| `mag [count] [hz]` | Read the magnetometer `count` times (1–1000, default 1) at `hz` (1–50, default 10): `mag,x_ut,y_ut,z_ut,norm_ut` in the chip's axes, or `mag,none` (absent, I2C error, overflow, or the sensor lost its configuration and is being reconfigured). Runs on the console |

CSV columns: `t_ms, mode, az_deg, az_sp, az_dps, az_pulse, az_ok, el_deg, el_sp,
el_pulse, el_ok, el_low, el_high, el_perm, focus_deg, focus_sp, buffered, to_end_ms, tick_us`. `*_sp` is
the shaped setpoint (empty while idle); `*_pulse` is the pulse sent (empty while
stopped); `el_low` and `el_high` are the limit switches (1 = pressed); `el_perm` is the supervisor's elevation permit: `off` (no pulses), or the
directions allowed (`+`, `-`, `+-`, or `0` for none); `tick_us` is how long the tick
took.

## Checks

Without a Wi-Fi client, run `link up` first.

1. **Hold.** After boot: `status` shows `hold`, no `az_pulse`, `tick_us` well under
   10 000.
2. **Manual.** `stream 20`, `goto 180`: `mode,manual`, az ramps at 90°/s and settles;
   `az_sp` goes empty once settled, and the mode stays `manual`. `rate 20` then
   `stop`: `mode,hold`, pulses stop.
3. **Trajectory.** `track 10 20`: 21 points, `mode,trajectory`; az follows 10°/s
   from 2 s after the command; `to_end_ms` counts down; after the last point and
   settling, `mode,hold` and `buffered` 0. Then `point 0 0 5`: a timed go-to that
   ends in Hold.
4. **Splice.** `track 10 30`, wait 10 s, `track -10 20`: the second upload replaces
   the future (D26) with no jump in `az_sp`. Its `start` returns `wrong_mode` (a
   trajectory is already running), which is expected. The new points start from the az
   at the command, so the old path runs on for the 2 s lead and then turns back.
5. **Refusals.** During a trajectory, `goto 0` → `result,<tag>,abort_trajectory_first`.
   In Hold, `stop` → `wrong_mode`; `clear` → `not_in_fault`.
6. **Feedback fault.** `rate 30`, then pull the yellow wire: `mode,fault,feedback_lost_az`
   in the same row the angle stops updating, and pulses stop. `clear` while it is out →
   `fault_active`; reconnect, `clear` → `mode,hold`.
7. **Link loss.** `link up`, `rate 30`, `link down`: `mode,hold`. `link up`. With no client, `link auto` gives the same `hold`.
8. **Horizon.** `rate 0 -10` (el down), `tube 9`: `el_sp` stops moving down at once
   while az is free, and `el_perm` is `+`; `tube 13` releases it. Elevation is a real
   servo, so this gates real motion.
9. **Focus.** `focus 90`, `jog -45`: the virtual focus axis moves in Hold and settles.
10. **Elevation.** `tube 45`, `imu ok`, `stream 20`, `goto 0 90`: `mode,manual`, `el_sp`
    ramps at no more than 30°/s, `el_deg` settles within 3° of 90 with `el_ok` 1, and az
    holds still. `goto 0 0` settles back. `rate 30 -15` for 5 s, then `stop`: both axes
    move, then `mode,hold` with `el_perm` `off`; no `feedback_lost`. `tube 9`,
    `rate 0 -10`: `el_perm` `+`, and `el_sp` does not decrease.
11. **Limit switches.** `tube 45`, `imu ok`, `stream 100`. Hold the low switch:
    `el_low` 1, `el_perm` `+`; `rate 0 -10` leaves `el_sp` still, `rate 0 10` rises.
    The high switch mirrors it with `-`. Tap one switch: no run shorter than a tick.
    Press both: `mode,fault,limit_switch_stuck`; `clear` while held →
    `fault_active`; released, `clear` → `hold`. Unplug a switch and press it: it reads 0.
12. **Magnetometer.** Unwired: the boot line above, `status` still ticks, `mag` →
    `mag,none`. Wired, flat and ≥ 30 cm from the servos: `mag 20 10` reads 25–65 µT,
    steady to within 1 µT. Turned through a full turn about the vertical: the field along
    the vertical stays within ±3 µT and the rest traces a circle. SDA pulled during
    `mag 100 10`: `mag,none`, no hang, readings resume on replug. A strong magnet at the
    chip: `mag,none` (overflow), never a clipped value.

## Measured (2026-12-06, real elevation)

Check 10, with the second Feedback 360 on elevation and the azimuth servo's configuration:

| Step | Result |
| --- | --- |
| `goto 0 90` | `el_sp` at 30°/s; peak 93.44° (3.4° overshoot), settles at 90.64°; `el_ok` 1 throughout; az at 0.00 |
| `goto 0 0` | Settles at −0.70° |
| `rate 30 -15`, `stop` | Az 0 → 145°, el −0.7 → −70°; `hold` with `el_perm` `off`; no fault. Elevation coasted ≈ 23° in 0.4 s unpowered after `stop`: at 15°/s it is held below the servo's ≈ 45°/s slowest speed, so it runs in bursts at the deadband edge (pulses 1464–1475 µs) |
| `tube 9`, `rate 0 -10` | `el_perm` `+`; `el_sp` constant at −94.49° |

Longest tick: 589 µs, with streaming at 20 Hz. No hunting at rest beyond the hold band,
so elevation keeps the azimuth servo's configuration.

Check 11, one microswitch moved between GPIO 32 and 33, and a jumper to GND as the second:

| Step | Result |
| --- | --- |
| Low held | `el_low` 1, `el_perm` `+`; `rate 0 -10`: `el_sp` held at −13.30°; `rate 0 10`: −13.3 → 7.4° |
| High held | `el_high` 1, `el_perm` `-`; `rate 0 10`: `el_sp` held at 7.35°; `rate 0 -10`: 7.4 → −10.5° |
| Bounce | 12 taps of 120–210 ms at 100 Hz; no run shorter than one tick, so no bounce seen |
| Both pressed | `fault,limit_switch_stuck` in the first row with both at 1; `clear` held → `fault_active`; released, `clear` → `hold` |
| Wire unplugged | Pressed: `el_low` stayed 0 for 16 s (normally-open failure mode) |

Check 12, GY-271 with a QMC5883P (2026-12-09):

| Step | Result |
| --- | --- |
| Absent | Boot: `magnetometer: no QMC5883L at 0x0D (ESP_ERR_NOT_FOUND)` (the first driver's address); loop ticking; `mag,none` |
| Still | 57.6 µT; per-axis standard deviation 0.10–0.17 µT, largest step between readings 0.64 µT |
| Full turn | Board on edge (silkscreen Y up), turned in 21 s: 48.7 µT along the turn axis, within ±2.3 µT; the rest a 19.8 µT-radius circle. The axis was mostly the chip's x: the silkscreen arrows do not match the chip |
| SDA pulled | `mag,none` from the pull; the command finished on time (10 s); readings valid again after replug, with no reset. Each failed read logs an `i2c.common` warning from the bus reset |
| Servo at 10 cm | Az servo at 90°/s vs stopped: mean shift 1.03 µT, noise 0.10 → 0.64 µT per axis |
| Magnet | Strongest available magnet at the chip: 184 µT peak (141 µT on one axis), below the overflow limit (800 µT at ±8 G; 200 µT per axis at ±2 G, also tried). Overflow not exercised on hardware |

## Measured (2026-12-03, one Feedback 360 on az; el and focus virtual)

These results predate the shared runtime: the bench then ran its own control task, and
`link` defaulted to up. Rerun the checks (with `link up`) before relying on them.

| Check | Result |
| --- | --- |
| 1. Hold | `hold`, no pulse; tick 190–240 µs |
| 2. Manual | `goto 180`: ramps to 90°/s, settles at 181.15°, `az_sp` empty, still `manual`. `rate 20`, `stop`: `hold`, pulses stop (shaft coasts ≈ 8° unpowered) |
| 3. Trajectory | `track 10 20`: az within ≈ 3° (hold band) of the setpoint at 10°/s; buffer drains 21 → 1; `hold` 0.5 s after the last point. `point 0 20 5`: −441° at the 90°/s cap, lands at 0.00, `hold` |
| 4. Splice | Append accepted mid-run; setpoint never faster than 67°/s (no jump); `to_end_ms` jumps once to the new end |
| 5. Refusals | `goto` in Trajectory → `abort_trajectory_first`; `stop` in Hold → `wrong_mode`; `clear` in Hold → `not_in_fault` |
| 6. Feedback fault | At 30°/s, wire pulled: the first row with `az_ok` 0 is already `fault,feedback_lost_az` with no pulse (same tick). `clear` with the wire out → `fault_active`. Reconnecting bounced `az_ok` 1→0→1 for 0.3 s (contact bounce); `clear` once steady → `hold`. The shaft coasted ≈ 4° unpowered |
| 7. Link loss | `link down` in Manual → `hold` in the next row |
| 8. Horizon | `tube 9`: el setpoint holds at −0.36° while az moves on at 20°/s; `tube 13`: el resumes |
| 9. Focus | `focus 90` settles at 88.94°; `jog -45` resolves to 43.94° and settles at 45.51° |
| IMU | `imu bad`: `fault,imu_implausible` after 0.5 s; `imu ok`, `clear` → `hold` |

Longest tick seen: 444 µs of the 10 ms period, with streaming on.
