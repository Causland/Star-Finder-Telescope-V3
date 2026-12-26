# Assembly guide

Made by `hardware/cad/guide.py` from the CAD model. Do not edit it by hand: the words are in
`hardware/cad/guide_text.py` and the order of the steps in `hardware/cad/steps.py`.

> [!WARNING]
> This was checked on the computer model only. Nobody has built it yet, and many sizes are not
> measured ([MEASURE.md](MEASURE.md)). Print and try the `coupon_*` parts first.

**In every picture:** gray is already there, orange is printed, blue is bought, red is a screw, nut
or insert, and green was put together in an earlier step. Dashed lines show where things go.
"Front" is where the lens points when the telescope is level. "Left" and "right" are seen from
behind, looking toward the lens.

## Before you start

**Tools:** a cross-head screwdriver with a shaft at least 10 cm long, a small one for the M2
screws, a 2.5 mm hex key with a long arm, a soldering iron, a file, superglue and thread lock.

- **Inserts:** put the brass insert on its hole and press it in slowly with the soldering iron at
  about 230 °C, until it is level with the plastic. Let it cool before you use it.
- **Nuts in open pockets:** press the nut in and hold it with a tiny drop of superglue on one
  edge. Keep the glue out of the thread. If a nut is hard to press in, pull it in with its screw.
- **Bearings:** press on the outer ring only. If a bearing does not go in by hand, file the hole.
- **Holes printed over air** (screw heads under `turntable` and `base`) sag a little. Clean them
  with a file so that the heads sit flat.
- **Screws in plastic:** stop when they are snug.

## What each piece is for

![The whole mount](assembly/overview.png)

![The whole mount](assembly/overview-2.png)

| | Piece | What it does |
| --- | --- | --- |
| 1 | Telescope | Collects the light. V2's telescope, unchanged |
| 2 | Camera | Takes the pictures at the eyepiece, which points up |
| 3 | Front ring | Holds the tube, with the sensors on top |
| 4 | Rear ring | Holds the tube and the focus servo |
| 5 | Accelerometer and magnetometer | Tell how far the telescope is tilted and where north is |
| 6 | Rail | Slides in the cradle to balance the telescope |
| 7 | Cradle | Carries the rail and tilts on two axle screws |
| 8 | Big elevation gear | Turned by a small gear to tilt the telescope |
| 9 | Fork | Two arms that carry the telescope |
| 10 | Elevation servo | Tilts the telescope up and down |
| 11 | Azimuth servo | Turns the telescope left and right |
| 12 | Focus servo | Turns the focus knob |
| 13 | Focus switches' holder | Its two switches end the focus travel |
| 14 | Turntable | Everything above turns with it |
| 15 | Electronics tray | Battery and controller; coins in front as a counterweight |
| 16 | Base | Stands still: the track and the gear for turning |
| 17 | Stand | V2's stand, unchanged |

### Printed pieces

| | Name | Copies | What it is for | Step |
| --- | --- | --- | --- | --- |
| ![ring_front](assembly/part-ring-front.png) | `ring_front` | 1 | Lower half of the front ring. | 7 |
| ![cap_imu](assembly/part-cap-imu.png) | `cap_imu` | 1 | Upper half of the front ring, with the platform for the two sensor boards. | 13 |
| ![ring_rear](assembly/part-ring-rear.png) | `ring_rear` | 1 | Lower half of the rear ring, with the arm for the focus servo. | 7 |
| ![cap](assembly/part-cap.png) | `cap` | 1 | Upper half of the rear ring. | 15 |
| ![switch_rail](assembly/part-switch-rail.png) | `switch_rail` | 1 | Holds the two focus switches over the draw tube. They slide in its slot. | 14 |
| ![rail](assembly/part-rail.png) | `rail` | 1 | Joins the two rings. Slide it to balance the telescope. | 8 |
| ![cradle](assembly/part-cradle.png) | `cradle` | 1 | U-shaped part that tilts. The rail slides through its bottom. | 6 |
| ![tube_liner](assembly/part-tube-liner.png) | `tube_liner` | 4 | Soft sleeve between the rings and the tube: grips it without scratches. | 15 |
| ![turntable](assembly/part-turntable.png) | `turntable` | 1 | Round plate that turns on eight rollers and carries the fork and the electronics. | 3 |
| ![azimuth_ring](assembly/part-azimuth-ring.png) | `azimuth_ring` | 1 | Track that the rollers run on, with the big azimuth gear inside. Stands still. | 1 |
| ![base](assembly/part-base.png) | `base` | 1 | Floor of the mount. Its collar clamps on the stand pipe. | 1 |
| ![center_post](assembly/part-center-post.png) | `center_post` | 1 | Carries the middle of the turntable. Its height sets how hard the rollers press. | 2 |
| ![center_spacer](assembly/part-center-spacer.png) | `center_spacer` | 2 | Fills the space between the two center bearings; the second one keeps the center screw's head off the bearing's outer ring. | 3, 11 |
| ![pinion](assembly/part-pinion.png) | `pinion` | 2 | Small gear on a servo. Six turns of it make one turn of the axis. | 3, 5 |
| ![arm_left](assembly/part-arm-left.png) | `arm_left` | 1 | Left side of the fork, with two bearings for the axle. | 4 |
| ![arm_right](assembly/part-arm-right.png) | `arm_right` | 1 | Right side of the fork. Also holds the elevation servo, two limit switches, the friction pad and the slot that ends the travel. | 5 |
| ![brace](assembly/part-brace.png) | `brace` | 1 | Ties the two arms together so that they do not wobble. | 9 |
| ![sector](assembly/part-sector.png) | `sector` | 1 | Big elevation gear. Its raised ends press the limit switches. | 6 |
| ![axle_spacer](assembly/part-axle-spacer.png) | `axle_spacer` | 1 | Fills the space between the cradle and the left arm. | 9 |
| ![bearing_spacer](assembly/part-bearing-spacer.png) | `bearing_spacer` | 4 | Lets you tighten the axle screws without squeezing the bearings. | 4, 5, 9 |
| ![friction_pad](assembly/part-friction-pad.png) | `friction_pad` | 1 | Soft pad that holds the telescope in place when the power is off. | 5 |
| ![tray](assembly/part-tray.png) | `tray` | 1 | Holds the battery, the ESP32, the GPS and the counterweight. | 12 |

### Bought pieces

| Piece | How many | What it is for |
| --- | --- | --- |
| Parallax Feedback 360 servo | 3 | Azimuth, elevation and focus motors |
| Limit switch (KW12-3) | 4 | Two end the elevation travel, two the focus travel |
| 685 bearing, 5 × 11 × 5 | 6 | Two in each arm, two in the turntable's center |
| 624 bearing, 4 × 13 × 5 | 8 | Rollers under the turntable's edge |
| Accelerometer (GY-521) | 1 | Measures how far the telescope is tilted |
| Magnetometer (GY-271) | 1 | Finds north |
| GPS (BN-180) | 1 | Finds the place and the time |
| ESP32 board | 1 | The controller |
| Battery | 1 | Power |
| Roll of 40 US nickels | 1 | 200 g counterweight. Coins, not steel: steel disturbs the compass |
| Screws, nuts, inserts | see each step | `export.py` prints the totals |

## Step 1: Base and gear ring

![Step 1](assembly/base.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `azimuth_ring` |  |
| 2 | 6 × M3 insert | soldering iron |
| 3 | `base` |  |
| 4 | 6 × M3x10 socket | 2.5 mm hex key |
| 5 | 1 × M5 nut |  |

1. Turn `azimuth_ring` over, melt in the six inserts and screw `base` to it.
2. Press the M5 nut into the pocket in the middle of the base's underside and glue it. It must not
   fall into the stand later.

## Step 2: Base on the stand

![Step 2](assembly/stand.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | the stand |  |
| 2 | 3 × M5 nut |  |
| 3 | 3 × M5x30, each with a washer | screwdriver |
| 4 | `center_post` |  |

1. Push the base onto the stand until the pipe touches its floor.
2. Put the three nuts into the pockets on the collar's ear. Tighten the three screws a little at a
   time.
3. Set `center_post` in the shallow round seat, narrow end up.

**Check:** the base does not turn on the pipe when you twist it by hand.

## Step 3: Turntable

![Step 3](assembly/turntable.png)

![Step 3](assembly/turntable-2.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `turntable` |  |
| 2 | 4 × M3 insert | soldering iron |
| 3 | 8 × 624 bearing |  |
| 4 | 8 × M4 nut |  |
| 5 | 8 × M4x20 | screwdriver |
| 6 | 1 × 685 bearing |  |
| 7 | 1 × `center_spacer` |  |
| 8 | 1 × 685 bearing |  |
| 9 | azimuth servo |  |
| 10 | 4 × M3 nut |  |
| 11 | 4 × M3x12 socket, each with a washer | 2.5 mm hex key |
| 12 | `pinion` |  |

1. Melt the four inserts into the top.
2. For each roller, slide a nut into its slot from below, hold the bearing in its opening and put
   the screw in from the edge. The bearing must spin freely.
3. Press in one center bearing, turn the plate over, drop in `center_spacer` and press in the other.
4. Glue the four nuts into the pockets on the underside. Put the servo in from the top and leave its
   screws a little loose: you set the gears in step 11.
5. Screw the pinion to the servo's horn from below, with four of the servo's own horn screws.

## Step 4: Left arm

![Step 4](assembly/arm-left.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `arm_left` |  |
| 2 | 1 × 685 bearing |  |
| 3 | 1 × `bearing_spacer` |  |
| 4 | 1 × 685 bearing |  |

1. Press in the inner bearing from the flat inside of the arm.
2. Drop `bearing_spacer` in from the outside and press in the outer bearing.

**Check:** both bearings turn easily and the hole through them is straight.

## Step 5: Right arm

![Step 5](assembly/arm-right.png)

![Step 5](assembly/arm-right-2.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `arm_right` |  |
| 2 | 1 × M3 insert | soldering iron |
| 3 | 1 × 685 bearing |  |
| 4 | 1 × `bearing_spacer` |  |
| 5 | 1 × 685 bearing |  |
| 6 | elevation servo |  |
| 7 | 4 × M3 nut |  |
| 8 | 4 × M3x20 socket, each with a washer | 2.5 mm hex key |
| 9 | `pinion` |  |
| 10 | 1 × `friction_pad` |  |
| 11 | 1 × M3x16 socket | 2.5 mm hex key |
| 12 | limit switch, low end |  |
| 13 | limit switch, high end |  |
| 14 | 4 × M2x12 | small screwdriver |

1. Melt the insert into the small hole on the outside.
2. Put in the two bearings and the spacer, as in the left arm.
3. Glue the four nuts into the pockets on the inside. Put the servo in from the outside and leave its
   screws a little loose: you set the gears in step 9.
4. Screw the pinion to the horn from the inside, with four of the servo's own horn screws.
5. Push the friction pad into its round pocket and turn the friction screw in a few turns only.
6. Solder wires to the two switches, then screw them into their seats. The screws cut their own
   thread: turn them slowly. The levers point at the gear.

## Step 6: Cradle and big gear

![Step 6](assembly/cradle.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `cradle` |  |
| 2 | 4 × M3 insert | soldering iron |
| 3 | 2 × M5 nut |  |
| 4 | 2 × M4 nut |  |
| 5 | `sector` |  |
| 6 | 4 × M3x10 | screwdriver |
| 7 | 1 × M5x20 | screwdriver |
| 8 | 2 × M4x10 | screwdriver |

1. Melt the four inserts into the right side.
2. Glue the two M5 nuts into the pockets inside the cheeks.
3. Push the two M4 nuts into the tunnel from its ends, one from each, and drop them into their
   pockets.
4. Screw on the big gear.
5. Turn in the stop screw from the inside of the right cheek. The screwdriver goes through the big
   hole in the left cheek. This screw cuts its own thread, so turn it slowly, until its head is level
   with the cheek.
6. Start the two rail clamp screws from below. Their ends must stay below the tunnel.

**Do the stop screw now.** You cannot reach it when the telescope is in.

## Step 7: Lower ring halves

![Step 7](assembly/rings.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `ring_front` |  |
| 2 | `ring_rear` |  |
| 3 | 2 × M3 insert | soldering iron |
| 4 | 4 × M4 nut |  |
| 5 | 4 × M4 nut |  |
| 6 | 4 × M3 nut |  |

Everything here is hard to reach later, so do it on the table.

1. Melt the two inserts into the arm of `ring_rear`.
2. Glue two nuts into the bottom of each ring, from the inside.
3. Glue two nuts under the ears of each ring, from below.
4. Glue the four M3 nuts into the pockets behind the focus servo's plate.

## Step 8: Rail and rings on the cradle

![Step 8](assembly/rail.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `rail` |  |
| 2 | lower ring halves, from step 7 |  |
| 3 | 2 × M4x25, each with a washer | screwdriver |
| 4 | 2 × M4x25, each with a washer | screwdriver |

1. Slide the rail through the cradle. The end with the two long slots goes to the front.
2. Put the rings on, the one with the servo plate at the rear and its plate to the left. Leave the
   front ring's screws a little loose until step 15.
3. Tighten the rear ring's screws.

**Check:** the screws' ends do not stick out inside the rings.

## Step 9: Fork around the cradle

![Step 9](assembly/fork.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `axle_spacer` |  |
| 2 | left arm, from step 4 |  |
| 3 | right arm, from step 5 |  |
| 4 | 2 × `bearing_spacer` |  |
| 5 | 2 × M5x40 | screwdriver |
| 6 | `brace` |  |
| 7 | 4 × M4 nut |  |
| 8 | 4 × M4x30 | screwdriver |

1. Put `axle_spacer` on the left side of the cradle and hold it with a finger.
2. Move the left arm in from the left and the right arm in from the right. On the right, the stop
   screw's end goes into the curved slot and the small gear's teeth between the big gear's.
3. Put a `bearing_spacer` on each axle screw, not a washer, and turn the screws into the nuts in the
   cradle. Use a small drop of thread lock on the metal. Tighten them until the arms have no play and
   the cradle still tilts freely.
4. Slide the four nuts into the brace, put it between the arms and tighten its screws.
5. Set the gears: push the elevation servo toward the big gear, back it off by the thickness of a
   sheet of paper, and tighten its four screws.

**Check:** the cradle tilts from stop to stop without a hard spot, and each switch clicks before the
stop. It is easier with a second pair of hands.

## Step 10: Fork on the turntable

![Step 10](assembly/fork-on-turntable.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | 4 × M6 nut, 2 × M5 nut |  |
| 2 | turntable, from step 3 |  |
| 3 | 4 × M6x20, 2 × M5x20 | screwdriver |

1. Slide the six nuts into the feet from the outside.
2. Lay the fork on its back, hold the turntable against the feet and put in the six screws from below:
   the two M6 and the one M5 of each arm.
3. Tighten them in turns.

The azimuth servo is at the rear, under the cradle.

## Step 11: Turntable on the base

![Step 11](assembly/on-the-base.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | base on the stand, from step 2 |  |
| 2 | 1 × `center_spacer` |  |
| 3 | 1 × M5x40 | screwdriver |

1. Lower everything onto the base. Turn it a little until the small gear's teeth go between the ring's.
2. Tilt the cradle up so that you can reach the middle. Tighten the friction screw a little to hold
   it there.
3. Put the second `center_spacer` on the center screw, not a washer, and turn the screw into the nut in
   the base, with a small drop of thread lock.
4. Tighten it until the turntable no longer rocks and still turns easily.
5. Set the gears: move the azimuth servo until the teeth touch, back it off by the thickness of a sheet
   of paper, and tighten its four screws.

If it still rocks when the screw is tight, print `center_post` a little shorter. If it turns hard,
print it a little taller.

## Step 12: Electronics tray

![Step 12](assembly/tray.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `tray` |  |
| 2 | 4 × M3x10 | screwdriver |

1. Slide the tray under the brace from the front.
2. Put in the four screws from above. The two front ones are at the bottom of the coins' channel.

## Step 13: Compass and level sensor

![Step 13](assembly/imu.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `cap_imu` |  |
| 2 | 2 × M3 insert | soldering iron |
| 3 | 2 × M3 insert | soldering iron |
| 4 | accelerometer board (left) and magnetometer board (right) |  |
| 5 | 2 × M3x8 **brass or nylon** screw | screwdriver |
| 6 | 2 × M3x8 **brass or nylon** screw | screwdriver |

1. Melt in the four inserts.
2. Screw the accelerometer to the left and the magnetometer to the right, parts up.

**Only brass or nylon screws here.** Steel disturbs the compass. Never put a magnet on the mount.

## Step 14: Focus switches

![Step 14](assembly/focus-switches.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | `switch_rail` |  |
| 2 | 1 × limit switch |  |
| 3 | 1 × limit switch |  |
| 4 | 4 × M2x12 | small screwdriver |
| 5 | 4 × M2 nut |  |

1. Solder wires to the two switches.
2. Screw them on so that they can still slide in the slot. You set their places in step 16.

## Step 15: Telescope in the rings

![Step 15](assembly/telescope.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | 2 × `tube_liner` |  |
| 2 | the telescope, with eyepiece and camera |  |
| 3 | 2 × `tube_liner` |  |
| 4 | compass and level sensor, from step 13 |  |
| 5 | `cap` |  |
| 6 | 4 × M4x25, each with a washer | screwdriver |

1. Tilt the mount level. Lay the lower liners in the rings.
2. Lay the telescope in, eyepiece to the rear and pointing up. Slide the front ring against the black
   band behind the lens, then tighten its two screws under the rail.
3. Put on the upper liners and the two caps, the one with the sensors in front.
4. Tighten the four cap screws in turns. A small gap stays between the halves.

**Hold the telescope until all four cap screws are in.**

## Step 16: Focus servo and switches

![Step 16](assembly/focus.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | focus servo, with V2's coupling |  |
| 2 | 4 × M3x12 socket, each with a washer | 2.5 mm hex key |
| 3 | focus switches, from step 14 |  |
| 4 | 2 × M3x10 socket | 2.5 mm hex key |

1. Put V2's coupling on the focus knob's shaft and push the servo in from the left until its horn meets
   the coupling. Put in the four screws.
2. Screw the switch holder on. The hex key for the rear screw goes through the hole in its top.
3. Turn the focus knob to each end by hand. Slide each switch so that it clicks just before the end,
   and tighten it.

## Step 17: Battery, ESP32 and counterweight

![Step 17](assembly/electronics.png)

| | Add | Tool |
| --- | --- | --- |
| 1 | roll of 40 US nickels |  |
| 2 | battery |  |
| 3 | ESP32 board |  |

1. Lay the coins in the front channel.
2. Slide in the battery and the ESP32 from the left, the USB port facing out. Close the battery's end
   with a strap through the two slots.
3. Stick the GPS on the flat place next to the ESP32.
4. Lead the cables from the telescope through the hole in the left arm. Leave a loop at the axle that is
   long enough for the whole tilt.

## Adjust it

Do this in order, with the camera on and the power off.

1. **Balance.** Loosen the friction screw and the two rail clamp screws under the cradle; hold the
   telescope. Slide it until it stays level by itself, then tighten the clamp screws. Tilt it up to
   reach them. A telescope lighter than about 670 g may run out of rail.
2. **Friction.** Tighten the friction screw on the right arm until the telescope stays put at 0°, 40°
   and 80°, and no further.
3. **Travel.** Tilt by hand from stop to stop. The switches must click before the stops, at about −7°
   and 82°. Nothing may touch, cables included.
4. **Turn.** Turn the mount once around by hand. It must feel the same all the way.
5. **Firmware.** Set `gear_ratio` to 6 for azimuth and elevation. The default is 1, which makes the
   telescope move six times too little.

## If something has to come off again

| To reach | Take off first |
| --- | --- |
| Either gear's spacing, the center screw, the axle screws | Nothing; tilt the telescope if it is in the way |
| The stop screw | The telescope |
| Azimuth pinion, rollers | The telescope and the center screw; then lift the turntable off the base |
| Elevation switches, friction pad, elevation pinion | The same, then the right arm: its foot, brace and axle screws |
