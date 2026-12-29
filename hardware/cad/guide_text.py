"""The words of the assembly booklet, how its pictures are cut up, and where the viewer stands.

The booklet's font has no multiplication sign and no minus sign: write "4x" and "-7".
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Panel:
    """One picture: the next `adds` of a step, or something to do with what is there."""
    adds: int
    words: str
    icons: str = ""  # any of: driver, small driver, hex, iron, glue, lock, people, stop
    show: str = ""  # pieces to point out when nothing is added
    spot: tuple[float, float, float] | None = None  # point at this place instead (mount frame)
    whole: bool = False  # show the whole mount, not only what is pointed out


PANELS: dict[str, tuple[Panel, ...]] = {
    "base": (
        Panel(2, "Melt in the 4 inserts.", "iron"),
        Panel(2, "Screw the base on.", "driver"),
        Panel(1, "Glue the nut into its pocket. No glue in the thread!", "glue"),
    ),
    "stand": (
        Panel(1, "Push the base onto the stand until it stops."),
        Panel(2, "Tighten a little at a time, in turns.", "driver"),
        Panel(1, "Narrow end up, over the hole. The center screw will hold it."),
    ),
    "turntable": (
        Panel(3, "Melt in the 7 inserts.", "iron"),
        Panel(2, "Hold each roller in its opening."),
        Panel(1, "All 4 rollers must spin freely.", "driver"),
        Panel(1, "Press the bearing in from above, down to its seat."),
        Panel(2, "Leave the screws a little loose for now.", "hex"),
        Panel(1, "Use 4 of the servo's own small screws.", "small driver"),
    ),
    "arm left": (
        Panel(2, "Press the bearing in from the inside."),
    ),
    "arm right": (
        Panel(2, "Melt in the 4 inserts.", "iron"),
        Panel(1, "Press the bearing in from the inside."),
        Panel(2, "Leave the screws a little loose for now.", "hex"),
        Panel(1, "Use 4 of the servo's own small screws.", "small driver"),
        Panel(3, "Solder wires to the switches first. Turn the screws slowly.", "small driver"),
    ),
    "cradle": (
        Panel(2, "Melt in the 4 inserts.", "iron"),
        Panel(1, "Glue the nuts into the pockets.", "glue"),
        Panel(1, "In through the tunnel's ends, then down into the pockets."),
        Panel(2, "Screw the big gear on.", "driver"),
        Panel(1, "Only a few turns. Keep the tunnel free.", "driver"),
    ),
    "rings": (
        Panel(3, "Melt in the 4 inserts.", "iron"),
        Panel(1, "Glue the nuts in, from above.", "glue"),
        Panel(1, "Glue the nuts in, from below.", "glue"),
    ),
    "rail": (
        Panel(1, "The long slots go to the front."),
        Panel(2, "Leave the front screws a little loose for now.", "driver"),
        Panel(1, "Tighten the rear screws.", "driver"),
    ),
    "fork": (
        Panel(1, "The bearing sits against the cradle.", "people"),
        Panel(1, "The round peg goes into the curved slot, tooth between teeth.", "people"),
        Panel(2, "Printed spacers, NOT washers. Tilt must stay easy.", "driver lock stop"),
        Panel(3, "Nuts into the brace first.", "driver"),
        Panel(0, "Push the servo to the big gear. Back off by one sheet of paper. Tighten.", "hex",
              "elevation servo*"),
        Panel(0, "Tilt it by hand. Each switch must click before the stop.", "stop", "switch *"),
    ),
    "fork on turntable": (
        Panel(1, "Slide the nuts in from the sides."),
        Panel(1, "Lay the fork on its back. The servo goes to the rear.", "people"),
        Panel(1, "Tighten in turns.", "driver"),
    ),
    "on the base": (
        Panel(1, "Set it on the base. Turn it a little until the teeth fit.", "people"),
        Panel(2, "Printed spacer, NOT a washer. Tighten until nothing rocks and it still turns.",
              "driver lock stop"),
        Panel(0, "Push the servo to the ring's teeth. Back off by one sheet of paper. Tighten.",
              "hex", "azimuth servo*"),
    ),
    "tray": (
        Panel(1, "Slide it in under the brace."),
        Panel(1, "One in front, two behind.", "driver"),
    ),
    "imu": (
        Panel(2, "Melt in the 2 inserts.", "iron"),
        Panel(2, "Tape the compass into its pocket, pins outward. Screw the level sensor down with "
              "BRASS or NYLON screws only. No steel, no magnets.", "driver stop"),
    ),
    "focus switches": (
        Panel(3, "Solder wires to the switches first."),
        Panel(1, "Put the screws through."),
        Panel(1, "Leave them loose enough to slide.", "small driver"),
    ),
    "telescope": (
        Panel(0, "Stick 1 mm felt tape inside all 4 ring halves: these 2 and the 2 upper ones.", "",
              "ring_*"),
        Panel(1, "Eyepiece up. Front ring against the black band.", "people"),
        Panel(2, "The sensors go to the front, the switches to the rear."),
        Panel(1, "HOLD the telescope until all 4 screws are in.", "driver people stop"),
        Panel(0, "Now tighten the 2 front screws under the rail.", "driver", "front ring screw *"),
    ),
    "focus": (
        Panel(2, "Screw V2's coupler onto the horn first. Push the servo in until the coupler "
              "meets the pinion, then turn the focus knob: it pulls the servo in.", "hex"),
        Panel(0, "Turn the knob to each end. Set each switch to click just before it.",
              "small driver", "focus switch *"),
    ),
    "electronics": (
        Panel(0, "Pull a strap through the groove in the floor.", "", "tray", (50, 41, 17)),
        Panel(2, "USB port facing out. Close the strap over both."),
        Panel(0, "Stick the GPS in the free place beside the ESP32.", "", "tray", (88, -32, 17)),
        Panel(0, "Cables go through the hole in this arm. Leave a loop for the whole tilt.",
              "stop", "arm_left", (-67, 67.5, 131)),
    ),
    "adjust": (
        Panel(0, "HOLD the telescope. Slide the rail until it stays put at every angle, "
                 "then tighten these.",
              "driver people stop", "rail clamp screw *"),
        Panel(0, "Tilt and turn it all the way by hand. Nothing may touch, cables included.", "",
              "turntable", whole=True),
        Panel(0, "Set gear_ratio to 6 for azimuth and elevation in the firmware.", "stop", "esp32"),
    ),
}

FRONT, UNDER = (40, 25), (40, -28)
# Where the viewer can stand in each step: azimuth (0 is in front, 90 on the left), elevation.
# Each picture takes the place that shows its new pieces best.
VIEWS = {
    "base": ((30, 25), (30, -35)), "stand": ((30, 20),), "turntable": ((35, 30), (35, -35)),
    "arm left": ((-120, 20), (60, 20)), "arm right": ((60, 20), (-60, 20)),
    "cradle": (FRONT, (-60, 25), UNDER), "rings": ((140, 25), (-130, 25), (140, -25)),
    "rail": ((50, 22), (50, -22)), "fork": (FRONT, (-50, 22)), "fork on turntable": (UNDER,),
    "on the base": (FRONT,), "tray": ((40, 40),), "imu": ((40, 35),),
    "focus switches": ((-60, 30), (120, -10)), "telescope": ((50, 25), (50, -25)),
    "focus": ((130, 30),), "electronics": ((50, 35), (130, 25)),
    "adjust": ((50, 25), (160, -30), (-100, 30)),
}
OVERVIEW_VIEWS = ((125, 22), (-140, 22))
PART_VIEWS = {"base": (30, -40), "arm_left": (-120, 20), "arm_right": (60, 20), "rail": (50, 22),
              "ring_rear": (140, 25), "tray": (40, 40), "cap": (140, 25)}

WARNING = ("Checked on the computer model only. Nobody has built it yet. Measure the real parts "
           "(MEASURE.md) and try the coupon prints first.")

# Icon, name, how to use it.
TOOLS = (
    ("driver", "Screwdriver", "Cross-head, shaft 10 cm or longer"),
    ("small driver", "Small screwdriver", "For M2 screws"),
    ("hex", "Hex key 2.5 mm", "With a long arm"),
    ("iron", "Soldering iron", "About 230 °C. Press the insert in slowly until it is level"),
    ("glue", "Superglue", "One tiny drop on the nut's edge, never in the thread"),
    ("lock", "Thread lock", "One small drop, on metal only"),
    ("people", "Second person", "Easier with two"),
    ("turn", "Turn it", "The picture now shows it from another side"),
    ("stop", "Careful", "Read the words before you go on"),
)

TIPS = (
    "Screws in plastic: stop when they are snug.",
    "Bearings: press on the outer ring only. Too tight? File the hole, do not hammer.",
    "A screw or nut does not go in? Clean its hole with a drill or file: holes print a little small.",
    "Never put a magnet on the mount.",
    "Also needed: 1 mm felt or rubber tape with a sticky back, and a hook-and-loop strap, "
    "14 mm wide or less.",
)

# Names in the assembly, then what the booklet calls them and what they do.
OVERVIEW = (
    (("tube", "front", "focuser", "drawtube", "eyepiece", "knob", "camera"),
     "Telescope", "V2's, with the camera on its eyepiece"),
    (("cap_imu", "ring_front"), "Front ring", "holds the tube"),
    (("ring_rear", "cap"), "Rear ring", "holds the tube, the focus servo and the focus switches"),
    (("imu",), "Level sensor and compass", "tell where it points"),
    (("rail",), "Rail", "slides to balance the telescope"),
    (("cradle",), "Cradle", "tilts, and carries the rail"),
    (("sector",), "Big gear", "tilts the cradle"),
    (("arm_left", "arm_right"), "Fork", "carries the cradle"),
    (("elevation servo",), "Elevation servo", "moves up and down"),
    (("azimuth servo",), "Azimuth servo", "moves left and right"),
    (("focus servo",), "Focus servo", "turns the focus knob"),
    (("turntable",), "Turntable", "everything above turns with it"),
    (("tray", "battery", "esp32"), "Electronics tray", "battery, ESP32, GPS"),
    (("base", "azimuth_ring"), "Base", "stands still"),
    (("stand pipe",), "Stand", "V2's, unchanged"),
)

PURPOSE = {
    "base": "Floor of the mount. Clamps on the stand.",
    "azimuth_ring": "Track for the rollers, with the big azimuth gear inside.",
    "center_post": "Carries the middle of the turntable. Its height sets the pressure on the rollers.",
    "turntable": "Turns on 4 rollers. Carries the fork and the electronics.",
    "pinion": "Small gear on a servo. 6 turns make 1 turn of the axis.",
    "arm_left": "Left side of the fork.",
    "arm_right": "Right side of the fork. Holds the elevation servo and 2 switches.",
    "brace": "Ties the arms together against wobble.",
    "bearing_spacer": "Keeps the axle and center screws' heads off the bearings.",
    "cradle": "Tilts. The rail slides through it.",
    "sector": "Big elevation gear. Its ends press the switches, its peg ends the travel.",
    "rail": "Joins the two rings. Slides to balance the telescope.",
    "ring_front": "Lower half of the front ring.",
    "cap_imu": "Upper half of the front ring, with a platform for the 2 sensors.",
    "ring_rear": "Lower half of the rear ring. Holds the focus servo.",
    "cap": "Upper half of the rear ring. Holds the 2 focus switches.",
    "tray": "Holds battery, ESP32 and GPS.",
}

# What the parts boxes call things that are not printed.
SHORT_NAMES = {
    "telescope": "telescope", "rollers": "624 bearing", "685": "685 bearing", "stand pipe": "stand",
    "azimuth servo": "servo", "elevation servo": "servo", "focus servo": "servo",
    "azimuth pinion": "pinion", "elevation pinion": "pinion", "imu": "sensors",
    "switch low": "switch", "switch high": "switch", "limit switch": "switch", "esp32": "ESP32",
    "battery": "battery", "M3x8 brass": "M3x8 brass",
}

# What the other bought parts are for.
BOUGHT = (
    ("servo", 3, "Feedback 360. Motors for azimuth, elevation and focus."),
    ("switch", 4, "KW12-3. 2 end the tilt, 2 end the focus travel."),
    ("685 bearing", 3, "5 x 11 x 5 mm. Tilt axle and turntable center."),
    ("624 bearing", 4, "4 x 13 x 5 mm. Rollers under the turntable."),
    ("sensors", 2, "GY-521 (left) measures the tilt, GY-271 (right) finds north."),
    ("ESP32", 1, "The controller. The GPS (BN-180) sits beside it."),
    ("battery", 1, "The power."),
)
