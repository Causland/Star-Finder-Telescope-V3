# 07 — Hardware

Placeholder. Electronics and mount design are worked out later; this records what the
software architecture assumes.

| Component | Part | Interface to ESP32 | Used for |
| --- | --- | --- | --- |
| Azimuth servo | Parallax Feedback 360 | PWM out (MCPWM generator), feedback in (MCPWM capture) | Azimuth axis via gear train |
| Elevation servo | Parallax Feedback 360 | PWM out, feedback in | Elevation axis via gear train |
| Focus servo | Parallax Feedback 360 | PWM out, feedback in | Focus knob, direct drive |
| Focus limit switches (×2) | TBD | GPIO in | Bound focus travel |
| Elevation limit switches (×2) | TBD | GPIO in | Mechanical ends of elevation travel |
| GPS | BN-180 | UART | Location, UTC |
| IMU | TBD (magnetometer + accelerometer) | I2C | Rough mount orientation (new in V3) |
| Camera | ArduCAM (OV2640) | SPI (data/FIFO) + I2C (sensor regs) | Live view, stills |
| Controller | ESP32 | — | Firmware, Wi-Fi access point |

Provisional pins in `telescope/main/main.cpp` (all three servos on MCPWM group 0, one
shared capture timer; switches wired to ground, internal pull-up):

| Signal | GPIO |
| --- | --- |
| Azimuth control / feedback | 18 / 19 |
| Elevation control / feedback | 25 / 26 |
| Focus control / feedback | 27 / 13 |
| Elevation limit low / high | 32 / 33 |
| Focus limit low / high | 4 / 5 |

Provisional, to revisit before the mount is wired:

- GPIO 5 is a strapping pin; a switch held closed at boot only affects SDIO timing, which
  this design does not use.
- Normally-open switches to ground with active-low logic are not fail-safe: a broken wire
  reads as "never pressed". Consider normally-closed switches.
- On the control bench (2026-12-06), a microswitch read at 100 Hz showed no bounce: 12
  taps of 120–210 ms each, no run shorter than one 10 ms tick. A disconnected switch read
  "never pressed" when pressed, as above.

Assumptions the software relies on:

- Gear ratio of each axis is known and fixed (set in the telescope config).
- Feedback 360 duty cycle maps linearly to shaft angle within one turn.
- IMU is mounted rigidly to the tube (accelerometer gives tube elevation) and as far
  from motors as practical (magnetometer accuracy).
- All electronics are on the upper (rotating) assembly and move with the telescope.
  The azimuth gear drives against the base, so azimuth rotation is unlimited (no
  cable wrap).
- Elevation limit switches sit at the mechanical ends of travel; the horizon limit
  is a configured angle checked against the accelerometer.
- The Feedback 360 measures the servo shaft, not the axis, so gear backlash is
  invisible to the axis controller. Acceptable for degree-level pointing. If PID
  hunting or settling error shows up, options are a configured backlash offset or
  always finishing a move from the same direction (planner side).

Open hardware questions (later): IMU part selection and placement (including distance
from the elevation servo, which moves relative to the tube), elevation limit switch
mounting, power budget, connector/wiring layout, enclosure.
