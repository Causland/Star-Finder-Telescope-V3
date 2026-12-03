# Control-Loop Bench

A standalone ESP-IDF app that runs `core::ControlLoop` at 100 Hz on the ESP32. Azimuth
is a real Parallax Feedback 360 through the firmware's drivers. Elevation and focus are
**virtual servos**: software that moves a simulated shaft along the measured speed curve
and reports it as Feedback 360 duty. Without them the supervisor would see no feedback
on those axes and fault at once. Limit switches read open; link state, tube elevation,
and IMU plausibility are console settings. It is not part of the firmware image.

Use it to check that the tick runs commands, modes, trajectories, and faults on real
hardware, at the real rate, with the real servo's response.

## Wiring

As the [servo bench](../servo/README.md#wiring): control (white) on GPIO 18, feedback
(yellow) on GPIO 19, servo powered from its own 5–6 V supply with a common ground.

## Build and run

From this directory, in an ESP-IDF shell:

```bash
idf.py -B build build flash monitor
```

Commands are intents: each prints `sent,<tag>,<what>`, and the tick that decides it
prints `result,<tag>,ok` or `result,<tag>,<reason>`. Mode changes print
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
| `link up\|silent\|down` | Link state the supervisor sees |
| `stream <hz>`, `status` | CSV rows |

CSV columns: `t_ms, mode, az_deg, az_sp, az_dps, az_pulse, az_ok, el_deg, el_sp,
focus_deg, focus_sp, buffered, to_end_ms, tick_us`. `*_sp` is the shaped setpoint
(empty while idle); `tick_us` is how long the tick took.

## Checks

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
7. **Link loss.** `rate 30`, `link down`: `mode,hold`. `link up`.
8. **Horizon.** `rate 0 -10` (el down), `tube 9`: `el_sp` stops moving down at once
   while az is free; `tube 13` releases it.
9. **Focus.** `focus 90`, `jog -45`: the virtual focus axis moves in Hold and settles.

## Measured (2026-12-03, one Feedback 360 on az; el and focus virtual)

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
