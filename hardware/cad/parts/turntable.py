"""The azimuth axis: turntable, its gear and track, and the base on the stand. Mount frame."""

from functools import cache

from build123d import (Circle, Cylinder, Pos, Rectangle, Rot, Shape, Sketch, SlotCenterToCenter,
                       extrude)

import fasteners
import finish
import gears
from params import (ARM_Y0, FIT_SLIDE, FOOT_X, PLATE_R, PLATE_T, PLATE_TOP, PLATE_Z0,
                    ROLLER_ANGLES, ROLLER_R, Params)
from parts.fork import SPACER_T
from parts.tube_group import BOSS_R
from registry import PrintedPart, register
from shapes import DOWN, UP, at, span

TRACK_R0 = 70.0  # the rollers run between this radius and the edge
FLOOR_GAP = 2.0  # under the pinion
FLOOR_T = 8.0
RING_SCREWS_R = 76.0
RING_SCREW_ANGLES = tuple(45 + 90 * i for i in range(4))


POST_R = 12.0
CENTER_BEARING_TOP = PLATE_TOP - 2.0  # sunk, so that the center screw reaches its nut
CENTER_HOLE_R = 4.5  # around the post, clear of the bearing's inner ring
PRELOAD = 0.1  # the post is this much too short, so that the nut presses the rollers down

COLLAR_LEN = 50.0
COLLAR_SCREWS = (18.0, 40.0)  # below the base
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
    return finish.round_corners(Circle(outer) + ears, 3) - Circle(inside) - gap


def floor_top(p: Params) -> float:
    return gears.ring_z0(p) - FLOOR_GAP


def pipe_stop(p: Params) -> float:
    """Where the end of the stand pipe rests, under the base."""
    return floor_top(p) - FLOOR_T


def center_nut_z(p: Params) -> float:
    """Face the nut under the base is pulled against."""
    end = CENTER_BEARING_TOP + SPACER_T - 40  # of the M5x40 that comes from the top
    height = fasteners.NUT_HEIGHT["M5"]
    return max(end + height, pipe_stop(p) + height + 0.3)


def _tube(outer: float, inner: float, z0: float, z1: float) -> Shape:
    return Pos(0, 0, z0) * (Cylinder(outer, z1 - z0, align=UP) - Cylinder(inner, z1 - z0, align=UP))


def rollers(p: Params) -> Shape:
    """The four bearings the turntable rolls on."""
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
    cut = place * fasteners.servo_cutout(p, PLATE_T, slide_x=fasteners.SERVO_SLIDE)
    horn = SlotCenterToCenter(2 * fasteners.SERVO_SLIDE, p.servo_horn_od + 1.6)
    return cut + place * extrude(horn, -PLATE_T)


# Three screws that hold the tray.
TRAY_SCREWS = ((14.0, 27.0), (14.0, -27.0), (76.5, -10.0))


def cuts(p: Params) -> dict[str, Shape]:
    """Everything that is cut out of the turntable, by name."""
    found = {"servo": _servo_cut(p)}
    middle = (ARM_Y0 + gears.arm_outside(p)) / 2
    for x in FOOT_X:
        for side in (-1, 1):
            up = at(x, side * middle, PLATE_Z0, "-z")
            hole = up * fasteners.clearance_hole("M6", PLATE_T)
            hole += up * fasteners.head_recess_over_air("M6", fasteners.HEAD["M6"][1] + 1)
            found[f"foot M6 {x:.0f} {side}"] = hole
    for angle in ROLLER_ANGLES:
        found[f"roller {angle}"] = _roller_cut(p, angle)
    for x, y in TRAY_SCREWS:
        found[f"tray {x:.0f} {y:.0f}"] = at(x, y, PLATE_TOP, "+z") * fasteners.insert_hole(p, "M3")
    pocket = PLATE_TOP - CENTER_BEARING_TOP + p.b685_w
    found["center"] = Pos(0, 0, PLATE_TOP) * (
        fasteners.bearing_pocket(p, "685", pocket) + Cylinder(CENTER_HOLE_R, PLATE_T, align=DOWN))
    return found


@cache
def turntable(p: Params) -> Shape:
    plate = finish.soften(Pos(0, 0, PLATE_Z0) * Cylinder(PLATE_R, PLATE_T, align=UP), (0, 0, 0))
    return plate - [*cuts(p).values()]


def azimuth_ring(p: Params, detail: bool = True) -> Shape:
    """The fixed gear and the track above it. The teeth start on the base, to print flat."""
    bottom = floor_top(p)
    # Only the bottom's outer edge: the rollers run on the top.
    body = finish.soften(_tube(PLATE_R, TRACK_R0, bottom, 0), (0, 0, 0),
                         lambda edge: abs(edge.center().Z - bottom) < 1e-6 and edge.radius > TRACK_R0)
    body += Pos(0, 0, bottom) * gears.ring_teeth(p, detail, gears.WIDTH + FLOOR_GAP)
    for angle in RING_SCREW_ANGLES:
        body -= (Rot(0, 0, angle) * at(RING_SCREWS_R, 0, bottom, "-z")
                 * fasteners.insert_hole(p, "M3"))
    return body


def base(p: Params) -> Shape:
    """Floor under the gear, and the clamp around the stand pipe. Prints upside down."""
    bottom = pipe_stop(p)
    body = Pos(0, 0, bottom) * Cylinder(PLATE_R, FLOOR_T, align=UP)
    body = finish.soften(body + Pos(0, 0, bottom) * extrude(collar_profile(p), -COLLAR_LEN),
                         BASE_PRINT)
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
    """Carries the turntable's bearing. Print it a little shorter to press the rollers harder.

    The center screw holds it in place. A seat for it in the base would print over air.
    """
    seat, top = floor_top(p), CENTER_BEARING_TOP - p.b685_w - PRELOAD
    body = _tube(POST_R, fasteners.CLEARANCE["M5"] / 2, seat, PLATE_Z0 - 1.4)
    return body + _tube(BOSS_R, fasteners.CLEARANCE["M5"] / 2, seat, top)


BASE_PRINT = (180, 0, 0)  # upside down
_LEVELS = ("servo_flange_to_horn",)
_SERVO = ("servo_len", "servo_width", "servo_axis_offset", "servo_hole_pitch_len",
          "servo_hole_pitch_width", "servo_horn_od")

register(PrintedPart("turntable", turntable, _LEVELS + _SERVO + (
    "insert_m3_od", "insert_m3_len", "b624_od", "b685_od", "b685_w"),
    {"624": 4, "M4x20": 4, "M4 nut": 4, "685": 1, "M3 insert": 7,
     "M3x10 socket": 4, "M3 washer": 4}))
register(PrintedPart("azimuth_ring", azimuth_ring, _LEVELS + ("insert_m3_od", "insert_m3_len"),
                     {"M3 insert": 4}))
register(PrintedPart("base", base, _LEVELS + ("pipe_od",),
                     {"M5x40": 1, "M3x10": 4, "M5x30": 2, "M5 nut": 3}, BASE_PRINT))
register(PrintedPart("center_post", center_post, _LEVELS + ("b685_w",)))
