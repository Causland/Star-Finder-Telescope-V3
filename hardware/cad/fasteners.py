"""Screws, nuts, inserts and bearings from the kits, and the solids that cut room for them.

Every cutter has its axis on z and its open end at z = 0, and reaches down.
"""

from math import sqrt

from build123d import Box, Cylinder, GridLocations, Pos, RegularPolygon, Shape, extrude

from params import FIT_BEARING, Params
from shapes import DOWN


CLEARANCE = {"M3": 3.4, "M4": 4.5, "M5": 5.5, "M6": 6.6}
NUT_FLATS = {"M2": 4.0, "M3": 5.5, "M4": 7.0, "M5": 8.0, "M6": 10.0}
NUT_HEIGHT = {"M2": 1.6, "M3": 2.4, "M4": 3.2, "M5": 4.7, "M6": 5.2}
# Diameter, height
HEAD = {"M2": (3.8, 1.6), "M3": (5.6, 3.0), "M4": (8.0, 3.2), "M5": (10.0, 4.0), "M6": (12.0, 5.0)}
WASHER = {"M3": (7.0, 0.5), "M4": (9.0, 0.8), "M5": (10.0, 1.0),
          "M6": (12.0, 1.6)}  # diameter, thickness
LAYER = 0.2  # height of a printed layer
NUT_PLAY = 0.3
HEAD_PLAY = 0.6
FIT_INSERT = -0.2  # added to the insert hole: the coupon's one-dot holes fit best
SERVO_SLIDE = 0.6  # each way, to set the gear spacing; the play in the holes of its ears allows it
SERVO_INSERT_DEPTH = 8.0  # room for the end of an M3x10 through the servo's ears

KIT = {
    # 525-piece screw kit, from its listing
    "M3x20": 25, "M3x14": 25, "M3x10": 25, "M3x6": 25,
    "M4x30": 5, "M4x25": 10, "M4x20": 10, "M4x10": 20,
    "M6x20": 4, "M6 nut": 4, "M6 washer": 5,
    "M5x40": 4, "M5x30": 4, "M5x20": 5, "M5x10": 8,
    "M3 nut": 100, "M4 nut": 45, "M5 nut": 21,
    "M3 washer": 105, "M4 washer": 50, "M5 washer": 25,
    # 120-piece M3 socket head kit, assumed to hold equal numbers of its 8 lengths
    **{f"M3x{length} socket": 15 for length in (6, 8, 10, 12, 16, 20, 25, 30)},
    # Not counted yet: enough for the design is assumed
    "M3 insert": 30, "M4 insert": 30, "M5 insert": 30,
    "685": 6, "624": 8,
}
# Bought for the IMU platform, where steel would disturb the magnetometer.
TO_BUY = {"M3x8 brass": 2,
          "M2x12": 8, "M2 nut": 4}  # hold the four switches; V2's can be used again


def clearance_hole(size: str, depth: float) -> Shape:
    return Cylinder(CLEARANCE[size] / 2, depth, align=DOWN)


def head_recess(size: str, depth: float) -> Shape:
    return Cylinder((HEAD[size][0] + HEAD_PLAY) / 2, depth, align=DOWN)


def head_recess_over_air(size: str, depth: float) -> Shape:
    """Recess for a head on the side that lies on the bed. A `clearance_hole` goes through it.

    Two more layers with straight edges, one across the other, so that the printer can lay
    straight strands from side to side and no strand has to end at the hole.
    """
    wide, hole = HEAD[size][0] + HEAD_PLAY, CLEARANCE[size]
    strip = Box(hole, wide, depth + LAYER, align=DOWN) & head_recess(size, depth + LAYER)
    return head_recess(size, depth) + strip + Box(hole, hole, depth + 2 * LAYER, align=DOWN)


def nut_pocket(size: str, depth: float) -> Shape:
    """Hexagon with its flats facing +y and -y."""
    flats = NUT_FLATS[size] + NUT_PLAY
    return extrude(RegularPolygon(flats / sqrt(3), 6), -depth)


def insert_hole(p: Params, size: str, fit: float = FIT_INSERT, depth: float = 0) -> Shape:
    """Hole a brass insert is melted into, 1 mm deeper than the insert for displaced plastic."""
    od = getattr(p, f"insert_{size.lower()}_od")
    depth = depth or getattr(p, f"insert_{size.lower()}_len") + 1
    return Cylinder((od - 0.4 + fit) / 2, depth, align=DOWN)


def nut_slot(size: str, reach: float) -> Shape:
    """Slot that a nut slides into sideways, toward +y, on the axis of a screw along z."""
    flats = NUT_FLATS[size] + NUT_PLAY
    corners = flats / sqrt(3)
    height = NUT_HEIGHT[size] + 0.4
    return nut_pocket(size, height) + Pos(0, reach / 2, 0) * Box(2 * corners, reach, height,
                                                                align=DOWN)


def bearing_pocket(p: Params, kind: str, depth: float, fit: float = FIT_BEARING) -> Shape:
    return Cylinder((getattr(p, f"b{kind}_od") + fit) / 2, depth, align=DOWN)


def servo_cutout(p: Params, depth: float, slide_x: float = 0, slide_y: float = 0) -> Shape:
    """Opening for the servo's case and holes for its four inserts, output shaft on the z axis.

    The case can slide by `slide_x` or `slide_y` each way, to set the gear spacing.
    """
    play = 0.3
    case = Box(p.servo_len + 2 * (play + slide_x), p.servo_width + 2 * (play + slide_y), depth,
               align=DOWN)
    hole = insert_hole(p, "M3", depth=min(depth, SERVO_INSERT_DEPTH))
    holes = [place * hole
             for place in GridLocations(p.servo_hole_pitch_len, p.servo_hole_pitch_width, 2, 2)]
    return Pos(p.servo_axis_offset, 0, 0) * (case + holes)
