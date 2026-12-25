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
| IMU | MPU-6050 (accelerometer) + QMC5883P (magnetometer) | I2C | Rough mount orientation (new in V3) |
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
| I2C SDA / SCL | 21 / 22 |
| GPS receive (UART2, from the receiver's TX) | 16 |
| Camera SPI SCK / MOSI / MISO / CS (SPI2, 8 MHz) | 14 / 23 / 34 / 15 |

The camera's sensor registers are on the IMU's I2C bus (address 0x30).

Provisional, to revisit before the mount is wired:

- GPIO 5 is a strapping pin; a switch held closed at boot only affects SDIO timing, which
  this design does not use.
- GPIO 16 is wired to the PSRAM on ESP32-WROVER modules, so the GPS needs another pin
  there. The firmware does not use PSRAM.
- GPIO 15 (camera CS) is a strapping pin: held low at boot it only silences the ROM's boot
  messages. GPIO 34 is input only and has no pull-up, which suits the camera's data out.
- The ArduCAM's FIFO size is `CONFIG_TELESCOPE_CAMERA_FIFO_BYTES`: 384 KB by default (Mini
  2MP); set 8388608 for the Mini 2MP Plus. A photo that does not fit fails.
- The camera driver assumes that the board feeds the OV2640 a 24 MHz clock
  (`sensorClockHz` in `main.cpp`). Exposure times scale with it; confirm it on the bench
  from the frame period. The driver has not run on hardware yet.
- The GPS is receive-only: nothing is sent to the BN-180, which runs at its defaults
  (9600 baud, one fix per second).
- Normally-open switches to ground with active-low logic are not fail-safe: a broken wire
  reads as "never pressed". Consider normally-closed switches.
- The magnetometer is a GY-271 board carrying a QMC5883P (I2C 0x2C). The board's
  silkscreen axis arrows do not match the chip's axes: with the silkscreen Y pointing up,
  the field turned about the chip's x axis. `CONFIG_TELESCOPE_IMU_MAG_AXES` therefore
  names the chip's own axes.
- The accelerometer is a GY-521 board carrying an MPU-6050 (I2C 0x68, AD0 and INT
  unconnected) on the same bus. Its gyroscopes are not used.
- Both IMU mounting strings are still the identity default. They must be set for the real
  mounting, on the [control bench](../../telescope/bench/control/README.md) (check 13),
  before the horizon limit can be trusted.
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

Open hardware questions (later): IMU placement (including distance from the elevation
servo, which moves relative to the tube; on the bench, a Feedback 360 spinning at 10 cm
shifted the magnetometer reading by ≈ 1 µT and raised its noise ≈ 4×), elevation limit switch
mounting, power budget, connector/wiring layout, enclosure.
