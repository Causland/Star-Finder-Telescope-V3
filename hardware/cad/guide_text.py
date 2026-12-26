"""The words of the assembly guide, and where the viewer stands in its pictures."""

INTRO = """\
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
"""

PIECE_NAMES = {
    "telescope": "the telescope, with eyepiece and camera",
    "rollers": "8 × 624 bearing",
    "stand pipe": "the stand",
    "azimuth servo": "azimuth servo",
    "elevation servo": "elevation servo",
    "focus servo": "focus servo, with V2's coupling",
    "azimuth pinion": "`pinion`",
    "elevation pinion": "`pinion`",
    "imu": "accelerometer board (left) and magnetometer board (right)",
    "switch low": "limit switch, low end",
    "switch high": "limit switch, high end",
    "limit switch": "limit switch",
    "685": "685 bearing",
    "esp32": "ESP32 board",
    "battery": "battery",
    "ballast": "roll of 40 US nickels",
    "M3x8 brass": "M3x8 **brass or nylon** screw",
}

# Names in the assembly, then what the guide calls them and what they do.
OVERVIEW = [
    (("tube", "front", "focuser", "drawtube", "eyepiece", "knob"),
     ("Telescope", "Collects the light. V2's telescope, unchanged")),
    (("camera",), ("Camera", "Takes the pictures at the eyepiece, which points up")),
    (("cap_imu", "ring_front"), ("Front ring", "Holds the tube, with the sensors on top")),
    (("ring_rear", "cap"), ("Rear ring", "Holds the tube and the focus servo")),
    (("imu",), ("Accelerometer and magnetometer",
                "Tell how far the telescope is tilted and where north is")),
    (("rail",), ("Rail", "Slides in the cradle to balance the telescope")),
    (("cradle",), ("Cradle", "Carries the rail and tilts on two axle screws")),
    (("sector",), ("Big elevation gear", "Turned by a small gear to tilt the telescope")),
    (("arm_left", "arm_right"), ("Fork", "Two arms that carry the telescope")),
    (("elevation servo",), ("Elevation servo", "Tilts the telescope up and down")),
    (("azimuth servo",), ("Azimuth servo", "Turns the telescope left and right")),
    (("focus servo",), ("Focus servo", "Turns the focus knob")),
    (("switch_rail",), ("Focus switches' holder", "Its two switches end the focus travel")),
    (("turntable",), ("Turntable", "Everything above turns with it")),
    (("tray", "battery", "esp32", "ballast"),
     ("Electronics tray", "Battery and controller; coins in front as a counterweight")),
    (("base", "azimuth_ring"), ("Base", "Stands still: the track and the gear for turning")),
    (("stand pipe",), ("Stand", "V2's stand, unchanged")),
]

PURPOSE = {
    "base": "Floor of the mount. Its collar clamps on the stand pipe.",
    "azimuth_ring": "Track that the rollers run on, with the big azimuth gear inside. Stands still.",
    "center_post": "Carries the middle of the turntable. Its height sets how hard the rollers press.",
    "center_spacer": "Fills the space between the two center bearings; the second one keeps the center "
                     "screw's head off the bearing's outer ring.",
    "turntable": "Round plate that turns on eight rollers and carries the fork and the electronics.",
    "pinion": "Small gear on a servo. Six turns of it make one turn of the axis.",
    "arm_left": "Left side of the fork, with two bearings for the axle.",
    "arm_right": "Right side of the fork. Also holds the elevation servo, two limit switches, the "
                 "friction pad and the slot that ends the travel.",
    "brace": "Ties the two arms together so that they do not wobble.",
    "bearing_spacer": "Lets you tighten the axle screws without squeezing the bearings.",
    "axle_spacer": "Fills the space between the cradle and the left arm.",
    "cradle": "U-shaped part that tilts. The rail slides through its bottom.",
    "sector": "Big elevation gear. Its raised ends press the limit switches.",
    "friction_pad": "Soft pad that holds the telescope in place when the power is off.",
    "rail": "Joins the two rings. Slide it to balance the telescope.",
    "ring_front": "Lower half of the front ring.",
    "cap_imu": "Upper half of the front ring, with the platform for the two sensor boards.",
    "ring_rear": "Lower half of the rear ring, with the arm for the focus servo.",
    "cap": "Upper half of the rear ring.",
    "tube_liner": "Soft sleeve between the rings and the tube: grips it without scratches.",
    "switch_rail": "Holds the two focus switches over the draw tube. They slide in its slot.",
    "tray": "Holds the battery, the ESP32, the GPS and the counterweight.",
}

BOUGHT = [
    ("Parallax Feedback 360 servo", 3, "Azimuth, elevation and focus motors"),
    ("Limit switch (KW12-3)", 4, "Two end the elevation travel, two the focus travel"),
    ("685 bearing, 5 × 11 × 5", 6, "Two in each arm, two in the turntable's center"),
    ("624 bearing, 4 × 13 × 5", 8, "Rollers under the turntable's edge"),
    ("Accelerometer (GY-521)", 1, "Measures how far the telescope is tilted"),
    ("Magnetometer (GY-271)", 1, "Finds north"),
    ("GPS (BN-180)", 1, "Finds the place and the time"),
    ("ESP32 board", 1, "The controller"),
    ("Battery", 1, "Power"),
    ("Roll of 40 US nickels", 1, "200 g counterweight. Coins, not steel: steel disturbs the compass"),
    ("Screws, nuts, inserts", "see each step", "`export.py` prints the totals"),
]

STEP_TEXT = {
    "base": """
1. Turn `azimuth_ring` over, melt in the six inserts and screw `base` to it.
2. Press the M5 nut into the pocket in the middle of the base's underside and glue it. It must not
   fall into the stand later.
""",
    "stand": """
1. Push the base onto the stand until the pipe touches its floor.
2. Put the three nuts into the pockets on the collar's ear. Tighten the three screws a little at a
   time.
3. Set `center_post` in the shallow round seat, narrow end up.

**Check:** the base does not turn on the pipe when you twist it by hand.
""",
    "turntable": """
1. Melt the four inserts into the top.
2. For each roller, slide a nut into its slot from below, hold the bearing in its opening and put
   the screw in from the edge. The bearing must spin freely.
3. Press in one center bearing, turn the plate over, drop in `center_spacer` and press in the other.
4. Glue the four nuts into the pockets on the underside. Put the servo in from the top and leave its
   screws a little loose: you set the gears in step {on the base}.
5. Screw the pinion to the servo's horn from below, with four of the servo's own horn screws.
""",
    "arm left": """
1. Press in the inner bearing from the flat inside of the arm.
2. Drop `bearing_spacer` in from the outside and press in the outer bearing.

**Check:** both bearings turn easily and the hole through them is straight.
""",
    "arm right": """
1. Melt the insert into the small hole on the outside.
2. Put in the two bearings and the spacer, as in the left arm.
3. Glue the four nuts into the pockets on the inside. Put the servo in from the outside and leave its
   screws a little loose: you set the gears in step {fork}.
4. Screw the pinion to the horn from the inside, with four of the servo's own horn screws.
5. Push the friction pad into its round pocket and turn the friction screw in a few turns only.
6. Solder wires to the two switches, then screw them into their seats. The screws cut their own
   thread: turn them slowly. The levers point at the gear.
""",
    "cradle": """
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
""",
    "rings": """
Everything here is hard to reach later, so do it on the table.

1. Melt the two inserts into the arm of `ring_rear`.
2. Glue two nuts into the bottom of each ring, from the inside.
3. Glue two nuts under the ears of each ring, from below.
4. Glue the four M3 nuts into the pockets behind the focus servo's plate.
""",
    "rail": """
1. Slide the rail through the cradle. The end with the two long slots goes to the front.
2. Put the rings on, the one with the servo plate at the rear and its plate to the left. Leave the
   front ring's screws a little loose until step {telescope}.
3. Tighten the rear ring's screws.

**Check:** the screws' ends do not stick out inside the rings.
""",
    "fork": """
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
""",
    "fork on turntable": """
1. Slide the six nuts into the feet from the outside.
2. Lay the fork on its back, hold the turntable against the feet and put in the six screws from below:
   the two M6 and the one M5 of each arm.
3. Tighten them in turns.

The azimuth servo is at the rear, under the cradle.
""",
    "on the base": """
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
""",
    "tray": """
1. Slide the tray under the brace from the front.
2. Put in the four screws from above. The two front ones are at the bottom of the coins' channel.
""",
    "imu": """
1. Melt in the four inserts.
2. Screw the accelerometer to the left and the magnetometer to the right, parts up.

**Only brass or nylon screws here.** Steel disturbs the compass. Never put a magnet on the mount.
""",
    "focus switches": """
1. Solder wires to the two switches.
2. Screw them on so that they can still slide in the slot. You set their places in step {focus}.
""",
    "telescope": """
1. Tilt the mount level. Lay the lower liners in the rings.
2. Lay the telescope in, eyepiece to the rear and pointing up. Slide the front ring against the black
   band behind the lens, then tighten its two screws under the rail.
3. Put on the upper liners and the two caps, the one with the sensors in front.
4. Tighten the four cap screws in turns. A small gap stays between the halves.

**Hold the telescope until all four cap screws are in.**
""",
    "focus": """
1. Put V2's coupling on the focus knob's shaft and push the servo in from the left until its horn meets
   the coupling. Put in the four screws.
2. Screw the switch holder on. The hex key for the rear screw goes through the hole in its top.
3. Turn the focus knob to each end by hand. Slide each switch so that it clicks just before the end,
   and tighten it.
""",
    "electronics": """
1. Lay the coins in the front channel.
2. Slide in the battery and the ESP32 from the left, the USB port facing out. Close the battery's end
   with a strap through the two slots.
3. Stick the GPS on the flat place next to the ESP32.
4. Lead the cables from the telescope through the hole in the left arm. Leave a loop at the axle that is
   long enough for the whole tilt.
""",
}

CLOSING = """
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
"""

# How far some things are drawn from their place, where the usual distance would mislead.
SPREAD = {("cradle", "stop pin"): 34, ("base", "center nut"): 64}

# Where the viewer stands: azimuth (0 is in front, 90 on the left) and elevation. Steps can have
# more than one picture.
VIEWS = {
    "overview": ((125, 22), (-140, 22)),
    "base": (30, -35), "stand": (30, 20), "turntable": ((35, 30), (35, -35)),
    "arm left": (120, 20), "arm right": ((60, 20), (-60, 20)),
    "cradle": (40, 25), "rings": (140, 25), "rail": (50, -20), "fork": (40, 25),
    "fork on turntable": (40, -20), "on the base": (40, 25), "tray": (40, 40), "imu": (40, 35),
    "focus switches": (-60, 30), "telescope": (50, 25), "focus": (130, 30),
    "electronics": (50, 35),
}
