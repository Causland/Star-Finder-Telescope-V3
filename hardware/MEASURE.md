# What to measure

Made by `hardware/cad/measure.py` from `hardware/cad/measurements.toml`. Do not edit it by hand.

The mount is designed from the sizes below, which come from CAD models of the parts, the V2
models, or are guesses. For each one, measure the real part, change the value in `measurements.toml` and set its source to
`"measured"`. Then run `.venv/bin/python measure.py`, `./check.sh` and `.venv/bin/python export.py`
in `hardware/cad/`. Parts that still depend on a size in this list are exported with
`UNMEASURED` in their names.

You need calipers (mm) and a kitchen scale (grams).

| Measure | Name | Now | From |
| --- | --- | --- | --- |
| Calipers across the blue tube, at both ends | `tube_od` | 53.85 | cad |
| Length from the focuser's black rim to the wide black part at the lens, including the black band | `tube_straight_len` | 181.23 | cad |
| Black band over the front end of the blue tube, next to the lens: its length along the tube | `tube_band_len` | 21.08 | cad |
| Diameter of that black band | `tube_band_od` | 58.29 | cad |
| Calipers across the widest black part at the lens | `tube_front_od` | 66.37 | cad |
| Length of the black part in front of the blue tube | `tube_front_len` | 70.28 | cad |
| Black focuser housing, the wide rim that touches the blue tube | `focus_rim_od` | 54.86 | cad |
| Black focuser housing, the thinner barrel behind the rim | `focus_barrel_od` | 31.37 | cad |
| Rear end of the blue tube to the rear end of the black focuser housing | `focus_barrel_len` | 56.51 | cad |
| Rear end of the blue tube back to the center of the focus knob shaft | `knob_behind_tube` | 31.34 | cad |
| Bottom of the blue tube up to the center of the knob shaft, subtracted from half of tube_od | `knob_below_axis` | 19.74 | cad |
| Diameter of the focus knob | `knob_od` | 29.21 | cad |
| Tube center line to the inner face of the focus knob, sideways | `knob_side` | 26.98 | cad |
| Thickness of the focus knob | `knob_len` | 13.08 | cad |
| Tube center line to the face of the focus servo's horn, with V2's coupling fitted | `focus_horn_side` | 31.95 | cad |
| V2's printed coupler between the focus servo's horn and the pinion's threaded end: its diameter | `focus_coupler_od` | 20.76 | cad |
| That coupler's length along the pinion | `focus_coupler_len` | 5.08 | cad |
| How far the silver draw tube moves between its two ends | `focus_travel` | 45.7 | cad |
| Rear end of the blue tube to the back of the camera eyepiece, focuser at the middle | `rear_len` | 303.42 | cad |
| Widest part of the silver draw tube | `drawtube_od` | 32 | cad |
| Raised ring at the rear end of the silver draw tube, which pushes the focus switches' rollers: its diameter | `drawtube_ridge_od` | 29.97 | cad |
| Silver draw tube: from the front edge of that raised ring to the draw tube's rear end | `drawtube_ridge_len` | 28.86 | cad |
| Widest part of the long black eyepiece | `eyepiece_od` | 33.53 | cad |
| Tube center line to the top of the camera | `camera_height` | 90.6 | cad |
| Calipers across the stand pipe, near its top | `pipe_od` | 48.26 | cad |
| Inside diameter of the stand pipe | `pipe_id` | 40.01 | cad |
| Servo case length, without the mounting ears | `servo_len` | 40.15 | cad |
| Servo case width | `servo_width` | 20.15 | cad |
| Bottom of the case to the top of the round horn | `servo_height` | 45.25 | cad |
| Length over the mounting ears | `servo_flange_len` | 54.52 | cad |
| Upper face of the ears to the top of the round horn | `servo_flange_to_horn` | 13.7 | cad |
| Thickness of the ears | `servo_flange_t` | 2.5 | cad |
| Center of the case (long side) to the center of the output shaft | `servo_axis_offset` | 10.06 | cad |
| Mounting holes, center to center, long way | `servo_hole_pitch_len` | 49.5 | cad |
| Mounting holes, center to center, short way | `servo_hole_pitch_width` | 10 | cad |
| Diameter of the mounting holes in the ears; the servo moves by its play to set the gears | `servo_hole_dia` | 4.5 | cad |
| Diameter of the round horn | `servo_horn_od` | 20.8 | cad |
| Diameter of the circle through the horn's small holes | `servo_horn_screw_circle` | 14.2 | cad |
| M3 insert, outside diameter over the knurls | `insert_m3_od` | 4.6 | guess |
| M3 insert, length | `insert_m3_len` | 5.7 | guess |
| ESP32 board, long side | `esp32_len` | 51.5 | guess |
| ESP32 board, short side | `esp32_width` | 28.2 | guess |
| ESP32 board, bottom of the pins to the top of the module | `esp32_height` | 13.2 | guess |
| Battery, long side | `battery_len` | 102 | cad |
| Battery, middle side | `battery_width` | 44 | cad |
| Battery, thickness | `battery_height` | 16.12 | cad |
| GY-521 mounting holes, center to center | `imu_accel_hole_pitch` | 15 | guess |
| GY-271 mounting holes, center to center | `imu_mag_hole_pitch` | 13 | guess |
| Limit switch body, long side | `switch_len` | 20 | cad |
| Limit switch body, thickness | `switch_width` | 6.34 | cad |
| Limit switch body, height without lever and pins | `switch_height` | 10.2 | cad |
| Limit switch mounting holes, center to center | `switch_hole_pitch` | 9.5 | cad |
| Limit switch mounting hole diameter | `switch_hole_dia` | 2.5 | cad |
| Limit switch mounting holes to the face the lever is on | `switch_hole_from_top` | 7.91 | cad |
| Limit switch mounting holes to the outer end of the lever or roller at the moment it clicks | `switch_trip` | 14.5 | guess |
| Limit switch, along its long side: from the middle between the mounting holes to the middle of the roller | `switch_roller_back` | 9.91 | cad |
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
