# 07 — Hardware

Placeholder. Electronics and mount design are worked out later; this records what the
software architecture assumes.

| Component | Part | Interface to ESP32 | Used for |
| --- | --- | --- | --- |
| Azimuth servo | Parallax Feedback 360 | PWM out (LEDC), feedback in (MCPWM capture) | Azimuth axis via gear train |
| Elevation servo | Parallax Feedback 360 | PWM out, feedback in | Elevation axis via gear train |
| Focus servo | Parallax Feedback 360 | PWM out, feedback in | Focus knob, direct drive |
| Focus limit switches (×2) | TBD | GPIO in | Bound focus travel |
| GPS | BN-180 | UART | Location, UTC |
| IMU | TBD (magnetometer + accelerometer) | I2C | Rough mount orientation (new in V3) |
| Camera | ArduCAM (OV2640) | SPI (data/FIFO) + I2C (sensor regs) | Live view, stills |
| Controller | ESP32 | — | Firmware, Wi-Fi access point |

Assumptions the software relies on:

- Gear ratio of each axis is known and fixed (set in the telescope config).
- Feedback 360 duty cycle maps linearly to shaft angle within one turn.
- IMU is mounted rigidly to the tube (accelerometer gives tube elevation) and as far
  from motors as practical (magnetometer accuracy).
- All electronics are on the upper (rotating) assembly and move with the telescope.
  The azimuth gear drives against the base, so azimuth rotation is unlimited (no
  cable wrap).
- Elevation soft limits are known per build.

Open hardware questions (later): IMU part selection and placement, power budget,
connector/wiring layout, enclosure.
