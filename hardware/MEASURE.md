# What to measure

Made by `hardware/cad/measure.py` from `hardware/cad/measurements.toml`. Do not edit it by hand.

The mount is designed from the sizes below, which are guesses or come from the V2 models. Sizes
read from the CAD models of the parts were drawn from measurements, and are not listed. For each one, measure the real part, change the value in `measurements.toml` and set its source to
`"measured"`. Then run `.venv/bin/python measure.py`, `./check.sh` and `.venv/bin/python export.py`
in `hardware/cad/`. Parts that still depend on a size in this list are exported with
`UNMEASURED` in their names.

You need calipers (mm) and a kitchen scale (grams).

| Measure | Name | Now | From |
| --- | --- | --- | --- |
| Telescope with eyepiece, without camera, on a kitchen scale | `mass_tube` | 700 | guess |
| Camera with its printed mount | `mass_camera` | 40 | guess |
| One servo with its horn | `mass_servo` | 40 | guess |
| Battery | `mass_battery` | 100 | guess |
| ESP32 board | `mass_esp32` | 10 | guess |

## Count from the kits

Correct `KIT` in `hardware/cad/fasteners.py` if a count is lower than it says.

- [ ] 685 bearings (5 × 11 × 5 mm): 6 needed
- [ ] 624 bearings (4 × 13 × 5 mm): 8 needed
- [ ] M3 socket head screws of each length
- [ ] Brass inserts, M3
- [ ] Hold a magnet near the screws: do they stick? Steel ones must not go on the IMU platform.
