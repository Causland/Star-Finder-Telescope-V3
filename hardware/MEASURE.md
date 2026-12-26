# What to measure

Made by `hardware/cad/measure.py` from `hardware/cad/measurements.toml`. Do not edit it by hand.

The mount is designed from the sizes below, which come from the V2 models or are guesses. For
each one, measure the real part, change the value in `measurements.toml` and set its source to
`"measured"`. Then run `.venv/bin/python measure.py`, `./check.sh` and `.venv/bin/python export.py`
in `hardware/cad/`. Parts that still depend on a size in this list are exported with
`UNMEASURED` in their names.

You need calipers (mm) and a kitchen scale (grams).

| Measure | Name | Now | From |
| --- | --- | --- | --- |
| Calipers across the blue tube, at both ends | `tube_od` | 53.8 | v2 |
| Length from the focuser's black rim to the wide black part at the lens, including the black band | `tube_straight_len` | 181.4 | v2 |
| Black band over the front end of the blue tube, next to the lens: its length along the tube | `tube_band_len` | 21 | v2 |
| Diameter of that black band | `tube_band_od` | 58.4 | v2 |
| Calipers across the widest black part at the lens | `tube_front_od` | 66.3 | v2 |
| Length of the black part in front of the blue tube | `tube_front_len` | 73 | v2 |
| Diameter of the two factory screw holes | `hole_dia` | 4.3 | v2 |
| Center to center of the two factory holes | `hole_spacing` | 27.9 | v2 |
| Rear end of the blue tube to the center of the nearest factory hole | `hole_from_tube_rear` | 39.9 | v2 |
| Rear end of the blue tube to the point where the telescope, without camera, balances on a finger | `tube_balance` | 53.8 | guess |
| Black focuser housing, the wide rim that touches the blue tube | `focus_rim_od` | 54.9 | v2 |
| Black focuser housing, the thinner barrel behind the rim | `focus_barrel_od` | 31.5 | v2 |
| Rear end of the blue tube to the rear end of the black focuser housing | `focus_barrel_len` | 56.5 | v2 |
| Tube center line to the top of the block on the focuser that the switches sit on | `focus_block_top` | 24 | guess |
| Rear end of the blue tube back to the center of the focus knob shaft | `knob_behind_tube` | 31.3 | v2 |
| Bottom of the blue tube up to the center of the knob shaft, subtracted from half of tube_od | `knob_below_axis` | 19.8 | v2 |
| Diameter of the focus knob | `knob_od` | 29.2 | v2 |
| Tube center line to the inner face of the focus knob, sideways | `knob_side` | 27 | v2 |
| Thickness of the focus knob | `knob_len` | 19 | v2 |
| Tube center line to the face of the focus servo's horn, with V2's coupling fitted | `focus_horn_side` | 32 | v2 |
| How far the silver draw tube moves between its two ends | `focus_travel` | 45 | guess |
| Rear end of the blue tube to the back of the camera eyepiece, focuser at the middle | `rear_len` | 326 | v2 |
| Widest part of the silver draw tube | `drawtube_od` | 30 | v2 |
| Widest part of the long black eyepiece | `eyepiece_od` | 33.5 | v2 |
| Tube center line to the top of the camera | `camera_height` | 91 | v2 |
| Calipers across the stand pipe, near its top | `pipe_od` | 48.3 | v2 |
| Inside diameter of the stand pipe | `pipe_id` | 40.1 | v2 |
| Servo case length, without the mounting ears | `servo_len` | 40.5 | guess |
| Servo case width | `servo_width` | 20.8 | v2 |
| Bottom of the case to the top of the round horn | `servo_height` | 45.6 | v2 |
| Length over the mounting ears | `servo_flange_len` | 54.4 | v2 |
| Upper face of the ears to the top of the round horn | `servo_flange_to_horn` | 17 | guess |
| Thickness of the ears | `servo_flange_t` | 2.5 | guess |
| Center of the case (long side) to the center of the output shaft | `servo_axis_offset` | 10.1 | v2 |
| Mounting holes, center to center, long way | `servo_hole_pitch_len` | 49.5 | guess |
| Mounting holes, center to center, short way | `servo_hole_pitch_width` | 10 | guess |
| Diameter of the round horn | `servo_horn_od` | 21 | guess |
| Diameter of the circle through the horn's small holes | `servo_horn_screw_circle` | 14 | guess |
| M3 insert, outside diameter over the knurls | `insert_m3_od` | 4.6 | guess |
| M3 insert, length | `insert_m3_len` | 5.7 | guess |
| M4 insert, outside diameter over the knurls | `insert_m4_od` | 5.6 | guess |
| M4 insert, length | `insert_m4_len` | 8 | guess |
| M5 insert, outside diameter over the knurls | `insert_m5_od` | 6.4 | guess |
| M5 insert, length | `insert_m5_len` | 9.5 | guess |
| ESP32 board, long side | `esp32_len` | 55 | guess |
| ESP32 board, short side | `esp32_width` | 28 | guess |
| ESP32 board, bottom of the pins to the top of the module | `esp32_height` | 14 | guess |
| Battery, long side | `battery_len` | 102 | v2 |
| Battery, middle side | `battery_width` | 44 | v2 |
| Battery, thickness | `battery_height` | 16.5 | v2 |
| GY-521 board, long side | `imu_accel_len` | 21 | guess |
| GY-521 board, short side | `imu_accel_width` | 16 | guess |
| GY-521 mounting holes, center to center | `imu_accel_hole_pitch` | 15 | guess |
| GY-271 board, long side | `imu_mag_len` | 18 | guess |
| GY-271 board, short side | `imu_mag_width` | 13 | guess |
| GY-271 mounting holes, center to center | `imu_mag_hole_pitch` | 13 | guess |
| BN-180 board, long side | `gps_len` | 20 | guess |
| BN-180 board, short side | `gps_width` | 18 | guess |
| Limit switch body, long side | `switch_len` | 20 | guess |
| Limit switch body, thickness | `switch_width` | 6.4 | guess |
| Limit switch body, height without lever and pins | `switch_height` | 10.3 | guess |
| Limit switch mounting holes, center to center | `switch_hole_pitch` | 9.5 | guess |
| Limit switch mounting hole diameter | `switch_hole_dia` | 2.4 | guess |
| Limit switch mounting holes to the face the lever is on | `switch_hole_from_top` | 7.4 | guess |
| Limit switch mounting holes to the outer end of the lever or roller at the moment it clicks | `switch_trip` | 14.5 | guess |
| Telescope with eyepiece, without camera, on a kitchen scale | `mass_tube` | 700 | guess |
| Camera with its printed mount | `mass_camera` | 40 | guess |
| One servo with its horn | `mass_servo` | 40 | guess |
| Battery | `mass_battery` | 100 | guess |
| ESP32 board | `mass_esp32` | 10 | guess |
| Weight in the channel at the front of the tray, for example a roll of 40 US nickels; nothing magnetic | `mass_ballast` | 200 | guess |

## Count from the kits

Correct `KIT` in `hardware/cad/fasteners.py` if a count is lower than it says.

- [ ] 685 bearings (5 × 11 × 5 mm): 6 needed
- [ ] 624 bearings (4 × 13 × 5 mm): 8 needed
- [ ] M3 socket head screws of each length
- [ ] Brass inserts, M3
- [ ] Hold a magnet near the screws: do they stick? Steel ones must not go on the IMU platform.
