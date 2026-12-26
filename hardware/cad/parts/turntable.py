"""The azimuth axis: turntable, its gear and track, and the base on the stand. Mount frame."""

from functools import cache

from build123d import (Circle, Cylinder, Pos, Rectangle, Rot, Shape, Sketch, SlotCenterToCenter,
                       extrude)

import fasteners
import gears
from params import (ARM_Y0, FIT_SLIDE, FOOT_BOLTS, PLATE_R, PLATE_T, PLATE_TOP, PLATE_Z0,
                    ROLLER_ANGLES, ROLLER_R, Params)
from registry import PrintedPart, register
from shapes import DOWN, UP, at, span

TRACK_R0 = 70.0  # the rollers run between this radius and the edge
FLOOR_GAP = 2.0  # under the pinion
FLOOR_T = 8.0
RING_SCREWS_R = 76.0
RING_SCREW = "M3x10"  # M3x12 would touch the bottom of its hole before it clamps
RING_SCREW_ANGLES = tuple(30 + 60 * i for i in range(6))

SERVO_NUT_DEPTH = 5.6  # short screws, whose ends stay above the track

POST_R = 12.0
POST_SUNK = 0.6
CENTER_SHOULDER = PLATE_T - 10.0  # between the two bearings in the turntable
PRELOAD = 0.1  # the post is this much too short, so that the nut presses the rollers down

COLLAR_LEN = 50.0
COLLAR_SCREWS = (14.0, 28.0, 42.0)  # below the base
COLLAR_WALL = 7.0
COLLAR_GAP = 3.0
COLLAR_EAR_T = 9.0
COLLAR_EAR_LEN = 16.0


def collar_radius(p: Params) -> float:
    return (p.pipe_od + FIT_SLIDE) / 2


def collar_screw_x(p: Params) -> float:
    return collar_radius(p) + COLLAR_WALL + COLLAR_EAR_LEN / 2


def collar_profile(p: Params) -> Sketch:
    """The clamp around the stand pipe from above, cut open toward +x between two ears."""
    inside = collar_radius(p)
    outer = inside + COLLAR_WALL
    ears = Pos(outer + COLLAR_EAR_LEN / 2 - 3) * Rectangle(  # overlaps the ring by 6
        COLLAR_EAR_LEN + 6, 2 * COLLAR_EAR_T + COLLAR_GAP)
    gap = Pos(50) * Rectangle(100, COLLAR_GAP)
    return Circle(outer) + ears - Circle(inside) - gap


def floor_top(p: Params) -> float:
    return gears.ring_z0(p) - FLOOR_GAP


def pipe_stop(p: Params) -> float:
    """Where the end of the stand pipe rests, under the base."""
    return floor_top(p) - FLOOR_T


def post_seat(p: Params) -> float:
    return floor_top(p) - POST_SUNK


def center_nut_z(p: Params) -> float:
    """Face the nut under the base is pulled against."""
    end = PLATE_TOP + CENTER_SHOULDER - 40  # of the M5x40 that comes from the top
    height = fasteners.NUT_HEIGHT["M5"]
    return max(end + height, pipe_stop(p) + height + 0.3)


def _tube(outer: float, inner: float, z0: float, z1: float) -> Shape:
    return Pos(0, 0, z0) * (Cylinder(outer, z1 - z0, align=UP) - Cylinder(inner, z1 - z0, align=UP))


def rollers(p: Params) -> Shape:
    """The eight bearings the turntable rolls on."""
    from vendor import bearing
    wheels = [_roller_place(angle) * Pos(0, 0, ROLLER_R - PLATE_R) * bearing(p, "624")
              for angle in ROLLER_ANGLES]
    return wheels[0] + wheels[1:]


def _roller_place(angle: float):
    """On the turntable's edge, z pointing out along a roller's axis, y toward the track."""
    return Rot(0, 0, angle) * Pos(PLATE_R, 0, 6.5) * Rot(0, 90, 0) * Rot(0, 0, -90)


def _roller_cut(p: Params, angle: float) -> Shape:
    place = _roller_place(angle)
    slot = Rot(0, 0, angle) * span(
        (ROLLER_R - 2.9, ROLLER_R + 2.9), (-p.b624_od / 2 - 0.8, p.b624_od / 2 + 0.8), (0, 20))
    # A raised ring on each side touches only the bearing's inner ring.
    rings = _tube(3.2, 2.25, -PLATE_R + ROLLER_R - 2.9, -PLATE_R + ROLLER_R - 2.5)
    rings += _tube(3.2, 2.25, -PLATE_R + ROLLER_R + 2.5, -PLATE_R + ROLLER_R + 2.9)
    cut = slot - place * rings
    cut += place * fasteners.clearance_hole("M4", 23)
    cut += place * fasteners.head_recess("M4", 2)
    return cut + place * Pos(0, 0, -17) * fasteners.nut_slot("M4", 8)


def _servo_cut(p: Params) -> Shape:
    place = Pos(-gears.C_AZ, 0, PLATE_TOP)
    cut = place * fasteners.servo_cutout(p, PLATE_T, slide_x=0.6)
    horn = SlotCenterToCenter(1.2, p.servo_horn_od + 1.6)
    cut += place * extrude(horn, -PLATE_T)
    for x in (-1, 1):
        for y in (-1, 1):
            nut = at(p.servo_axis_offset + x * p.servo_hole_pitch_len / 2 - gears.C_AZ,
                     y * p.servo_hole_pitch_width / 2, PLATE_Z0, "-z")
            for slide in (-0.6, 0.6):
                cut += nut * Pos(slide, 0, 0) * fasteners.nut_pocket("M3", SERVO_NUT_DEPTH)
    return cut


# Four screws that hold the tray.
TRAY_SCREWS = ((14.0, 27.0), (14.0, -27.0), (77.0, 9.0), (77.0, -9.0))


def cuts(p: Params) -> dict[str, Shape]:
    """Everything that is cut out of the turntable, by name."""
    found = {"servo": _servo_cut(p)}
    middle = (ARM_Y0 + gears.arm_outside(p)) / 2
    for size, places in FOOT_BOLTS.items():
        for x in places:
            for side in (-1, 1):
                up = at(x, side * middle, PLATE_Z0, "-z")
                hole = up * fasteners.clearance_hole(size, PLATE_T)
                hole += up * fasteners.head_recess(size, fasteners.HEAD[size][1] + 1)
                found[f"foot {size} {x:.0f} {side}"] = hole
    for angle in ROLLER_ANGLES:
        found[f"roller {angle}"] = _roller_cut(p, angle)
    for x, y in TRAY_SCREWS:
        found[f"tray {x:.0f} {y:.0f}"] = at(x, y, PLATE_TOP, "+z") * fasteners.insert_hole(p, "M3")
    found["center"] = (at(0, 0, PLATE_TOP, "+z") * fasteners.bearing_pocket(p, "685", p.b685_w)
                       + at(0, 0, PLATE_Z0, "-z") * fasteners.bearing_pocket(p, "685", p.b685_w)
                       + Pos(0, 0, PLATE_TOP) * Cylinder(4.5, PLATE_T, align=DOWN))
    return found


@cache
def turntable(p: Params) -> Shape:
    return Pos(0, 0, PLATE_Z0) * Cylinder(PLATE_R, PLATE_T, align=UP) - [*cuts(p).values()]


def azimuth_ring(p: Params, detail: bool = True) -> Shape:
    """The fixed gear and the track above it. The teeth start on the base, to print flat."""
    bottom = floor_top(p)
    body = _tube(PLATE_R, TRACK_R0, bottom, 0)
    body += Pos(0, 0, bottom) * gears.ring_teeth(p, detail, gears.WIDTH + FLOOR_GAP)
    for angle in RING_SCREW_ANGLES:
        body -= (Rot(0, 0, angle) * at(RING_SCREWS_R, 0, bottom, "-z")
                 * fasteners.insert_hole(p, "M3"))
    return body


def base(p: Params) -> Shape:
    """Floor under the gear, and the clamp around the stand pipe. Prints upside down."""
    top, bottom = floor_top(p), pipe_stop(p)
    body = Pos(0, 0, bottom) * Cylinder(PLATE_R, FLOOR_T, align=UP)
    body += Pos(0, 0, bottom) * extrude(collar_profile(p), -COLLAR_LEN)
    body -= Pos(0, 0, top) * Cylinder(POST_R + 0.15, POST_SUNK, align=DOWN)
    under = at(0, 0, bottom, "-z")
    body -= under * fasteners.clearance_hole("M5", FLOOR_T)
    body -= under * fasteners.nut_pocket("M5", center_nut_z(p) - bottom)
    for angle in RING_SCREW_ANGLES:
        hole = Rot(0, 0, angle) * at(RING_SCREWS_R, 0, bottom, "-z")
        body -= hole * fasteners.clearance_hole("M3", FLOOR_T)
        body -= hole * fasteners.head_recess("M3", 3.4)
    ear = COLLAR_GAP / 2 + COLLAR_EAR_T
    for down in COLLAR_SCREWS:
        body -= (at(collar_screw_x(p), ear, bottom - down, "+y")
                 * fasteners.clearance_hole("M5", 2 * ear))
        body -= at(collar_screw_x(p), -ear, bottom - down, "-y") * fasteners.nut_pocket("M5", 3)
    return body


def center_post(p: Params) -> Shape:
    """Carries the turntable's bearings. Print it a little shorter to press the rollers harder."""
    seat, top = post_seat(p), PLATE_Z0 - PRELOAD
    body = _tube(POST_R, fasteners.CLEARANCE["M5"] / 2, seat, top - 1.3)
    return body + _tube(3.9, fasteners.CLEARANCE["M5"] / 2, seat, top)


def center_spacer(p: Params) -> Shape:
    """Between the inner rings of the turntable's two bearings, and under the screw's head."""
    return _tube(3.9, 2.65, 0, CENTER_SHOULDER)


_LEVELS = ("servo_flange_to_horn",)
_SERVO = ("servo_len", "servo_width", "servo_axis_offset", "servo_hole_pitch_len",
          "servo_hole_pitch_width", "servo_horn_od")

register(PrintedPart("turntable", turntable, _LEVELS + _SERVO + (
    "insert_m3_od", "insert_m3_len", "b624_od", "b685_od", "b685_w"),
    {"624": 8, "M4x20": 8, "M4 nut": 8, "685": 2, "M3 insert": 4,
     "M3x12 socket": 4, "M3 nut": 4, "M3 washer": 4}))
register(PrintedPart("azimuth_ring", azimuth_ring, _LEVELS + ("insert_m3_od", "insert_m3_len"),
                     {"M3 insert": 6}))
register(PrintedPart("base", base, _LEVELS + ("pipe_od",),
                     {"M5x40": 1, f"{RING_SCREW} socket": 6, "M5x30": 3, "M5 nut": 4, "M5 washer": 3},
                     (180, 0, 0)))
register(PrintedPart("center_post", center_post, _LEVELS))
register(PrintedPart("center_spacer", center_spacer, (), quantity=2))
