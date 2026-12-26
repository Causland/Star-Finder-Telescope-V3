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
        Panel(2, "Melt in the 6 inserts.", "iron"),
        Panel(2, "Screw the base on.", "hex"),
        Panel(1, "Glue the nut into its pocket. No glue in the thread!", "glue"),
    ),
    "stand": (
        Panel(1, "Push the base onto the stand until it stops."),
        Panel(2, "Tighten a little at a time, in turns.", "driver"),
        Panel(1, "Narrow end up, over the hole. The center screw will hold it."),
    ),
    "turntable": (
        Panel(2, "Melt in the 4 inserts.", "iron"),
        Panel(2, "Hold each roller in its opening."),
        Panel(1, "All 8 rollers must spin freely.", "driver"),
        Panel(1, "Press the first bearing in from below."),
        Panel(2, "Spacer, then the second bearing."),
        Panel(1, "Glue the nuts into their pockets.", "glue"),
        Panel(2, "Leave the screws a little loose for now.", "hex"),
        Panel(1, "Use 4 of the servo's own small screws.", "small driver"),
    ),
    "arm left": (
        Panel(2, "Press the bearing in from the inside."),
        Panel(2, "Spacer, then the second bearing."),
    ),
    "arm right": (
        Panel(2, "Melt in the insert.", "iron"),
        Panel(1, "Press the bearing in from the inside."),
        Panel(2, "Spacer, then the second bearing."),
        Panel(1, "Glue the nuts into their pockets.", "glue"),
        Panel(2, "Leave the screws a little loose for now.", "hex"),
        Panel(1, "Use 4 of the servo's own small screws.", "small driver"),
        Panel(2, "Turn the screw in only a few turns.", "hex"),
        Panel(3, "Solder wires to the switches first. Turn the screws slowly.", "small driver"),
    ),
    "cradle": (
        Panel(2, "Melt in the 4 inserts.", "iron"),
        Panel(1, "Glue the nuts into the pockets.", "glue"),
        Panel(1, "In through the tunnel's ends, then down into the pockets."),
        Panel(2, "Screw the big gear on.", "driver"),
        Panel(1, "From the INSIDE. The driver goes through the big hole. "
                 "Stop when the head is level.", "driver stop"),
        Panel(1, "Only a few turns. Keep the tunnel free.", "driver"),
    ),
    "rings": (
        Panel(3, "Melt in the 2 inserts.", "iron"),
        Panel(1, "Glue the nuts in, from above.", "glue"),
        Panel(1, "Glue the nuts in, from below.", "glue"),
        Panel(1, "Glue the nuts in, from behind.", "glue"),
    ),
    "rail": (
        Panel(1, "The long slots go to the front."),
        Panel(2, "Leave the front screws a little loose for now.", "driver"),
        Panel(1, "Tighten the rear screws.", "driver"),
    ),
    "fork": (
        Panel(1, "Hold it with a finger."),
        Panel(1, "Left arm against the spacer.", "people"),
        Panel(1, "The stop screw goes into the curved slot, tooth between teeth.", "people"),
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
        Panel(1, "The 2 front screws go down in the coin channel.", "driver"),
    ),
    "imu": (
        Panel(3, "Melt in the 4 inserts.", "iron"),
        Panel(3, "BRASS or NYLON screws only. No steel, no magnets.", "driver stop"),
    ),
    "focus switches": (
        Panel(3, "Solder wires to the switches first."),
        Panel(1, "Put the screws through."),
        Panel(1, "Leave them loose enough to slide.", "small driver"),
    ),
    "telescope": (
        Panel(1, "Lay the soft liners in."),
        Panel(1, "Eyepiece up. Front ring against the black band.", "people"),
        Panel(1, "Soft liners on top."),
        Panel(2, "The sensors go to the front."),
        Panel(1, "HOLD the telescope until all 4 screws are in.", "driver people stop"),
        Panel(0, "Now tighten the 2 front screws under the rail.", "driver", "front ring screw *"),
    ),
    "focus": (
        Panel(2, "First put V2's coupling on the focus knob's shaft.", "hex"),
        Panel(2, "The hex key goes through the hole.", "hex"),
        Panel(0, "Turn the knob to each end. Set each switch to click just before it.",
              "small driver", "focus switch *"),
    ),
    "electronics": (
        Panel(1, "A roll of 40 US nickels. No steel."),
        Panel(2, "USB port facing out. Strap the battery in."),
        Panel(0, "Stick the GPS on the flat place beside the ESP32.", "", "tray", (48, -37, 37)),
        Panel(0, "Cables go through the hole in this arm. Leave a loop for the whole tilt.",
              "stop", "arm_left", (-67, 67.5, 131)),
    ),
    "adjust": (
        Panel(0, "HOLD the telescope. Slide the rail until it stays level, then tighten these.",
              "driver people stop", "rail clamp screw *"),
        Panel(0, "Tighten until the telescope stays put at every angle. No further.", "hex",
              "friction screw"),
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
              "ring_rear": (140, 25), "tray": (40, 40), "switch_rail": (120, 25)}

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
)

# Names in the assembly, then what the booklet calls them and what they do.
OVERVIEW = (
    (("tube", "front", "focuser", "drawtube", "eyepiece", "knob", "camera"),
     "Telescope", "V2's, with the camera on its eyepiece"),
    (("cap_imu", "ring_front"), "Front ring", "holds the tube"),
    (("ring_rear", "cap"), "Rear ring", "holds the tube and the focus servo"),
    (("imu",), "Level sensor and compass", "tell where it points"),
    (("rail",), "Rail", "slides to balance the telescope"),
    (("cradle",), "Cradle", "tilts, and carries the rail"),
    (("sector",), "Big gear", "tilts the cradle"),
    (("arm_left", "arm_right"), "Fork", "carries the cradle"),
    (("elevation servo",), "Elevation servo", "moves up and down"),
    (("azimuth servo",), "Azimuth servo", "moves left and right"),
    (("focus servo",), "Focus servo", "turns the focus knob"),
    (("switch_rail",), "Focus switches", "end the focus travel"),
    (("turntable",), "Turntable", "everything above turns with it"),
    (("tray", "battery", "esp32", "ballast"), "Electronics tray", "battery, ESP32, counterweight"),
    (("base", "azimuth_ring"), "Base", "stands still"),
    (("stand pipe",), "Stand", "V2's, unchanged"),
)

PURPOSE = {
    "base": "Floor of the mount. Clamps on the stand.",
    "azimuth_ring": "Track for the rollers, with the big azimuth gear inside.",
    "center_post": "Carries the middle of the turntable. Its height sets the pressure on the rollers.",
    "center_spacer": "One between the center bearings, one under the center screw's head.",
    "turntable": "Turns on 8 rollers. Carries the fork and the electronics.",
    "pinion": "Small gear on a servo. 6 turns make 1 turn of the axis.",
    "arm_left": "Left side of the fork.",
    "arm_right": "Right side of the fork. Holds the elevation servo, 2 switches and the friction pad.",
    "brace": "Ties the arms together against wobble.",
    "bearing_spacer": "Keeps the axle screws from squeezing the bearings.",
    "axle_spacer": "Fills the gap between cradle and left arm.",
    "cradle": "Tilts. The rail slides through it.",
    "sector": "Big elevation gear. Its ends press the switches.",
    "friction_pad": "Soft pad. Holds the telescope when the power is off.",
    "rail": "Joins the two rings. Slides to balance the telescope.",
    "ring_front": "Lower half of the front ring.",
    "cap_imu": "Upper half of the front ring, with a platform for the 2 sensors.",
    "ring_rear": "Lower half of the rear ring. Holds the focus servo.",
    "cap": "Upper half of the rear ring.",
    "tube_liner": "Soft sleeve. Grips the tube without scratches.",
    "switch_rail": "Holds the 2 focus switches.",
    "tray": "Holds battery, ESP32, GPS and counterweight.",
}

# What the parts boxes call things that are not printed.
SHORT_NAMES = {
    "telescope": "telescope", "rollers": "624 bearing", "685": "685 bearing", "stand pipe": "stand",
    "azimuth servo": "servo", "elevation servo": "servo", "focus servo": "servo",
    "azimuth pinion": "pinion", "elevation pinion": "pinion", "imu": "sensors",
    "switch low": "switch", "switch high": "switch", "limit switch": "switch", "esp32": "ESP32",
    "battery": "battery", "ballast": "nickels", "M3x8 brass": "M3x8 brass",
}

# What the other bought parts are for.
BOUGHT = (
    ("servo", 3, "Feedback 360. Motors for azimuth, elevation and focus."),
    ("switch", 4, "KW12-3. 2 end the tilt, 2 end the focus travel."),
    ("685 bearing", 6, "5 x 11 x 5 mm. Tilt axle and turntable center."),
    ("624 bearing", 8, "4 x 13 x 5 mm. Rollers under the turntable."),
    ("sensors", 2, "GY-521 (left) measures the tilt, GY-271 (right) finds north."),
    ("ESP32", 1, "The controller. The GPS (BN-180) sits beside it."),
    ("battery", 1, "The power."),
    ("nickels", 40, "200 g counterweight that does not disturb the compass."),
)
