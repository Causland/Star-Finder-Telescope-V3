"""The two arms and the elevation drive.

Drawn around the elevation axle: origin where it crosses the tube axis, x forward, z up, with the
turntable 150 mm below. The sector is drawn in the tube frame, which has the same origin.
"""

from functools import cache
from math import cos, degrees, radians, sin

from build123d import (CenterArc, Circle, Cylinder, Location, Plane, Polyline, Pos,
                       RectangleRounded, Rot, Shape, Sketch, SlotCenterToCenter, SlotCurve,
                       extrude, make_face)

import fasteners
import gears
from params import (ARM_Y0, AXLE_ABOVE_PLATE, CHEEK_Y1, EL_CONTACT, FOOT_BOLTS, SETBACK, STOP_HIGH,
                    STOP_LOW, SWITCH_HIGH, SWITCH_LOW, Params)
from parts.tube_group import SECTOR_SCREWS, STOP_PIN
from registry import PrintedPart, register
from shapes import at, hull, span

FOOT = -AXLE_ABOVE_PLATE
SHOULDER_T = 4.0  # between the two bearings in an arm
SHOULDER_R = 4.5  # clear of the bearings' inner rings
BEARING_STACK = 5.0 + SHOULDER_T + 5.0
BOSS_R = 3.9  # touches only the bearing's inner ring
HUB_T = 2.0  # wide part of the boss
FOOT_X0, FOOT_X1 = 43.5, 112.0
FOOT_NUT_Z = 7.0  # plastic under the nuts in the feet

STOP_SLOT_W = 6.0
STOP_SLOT_DEPTH = 7.5
PIN_R = 2.5

SWITCH_R = 28.0  # middle of the switches, from the axle
SWITCH_SUNK = 2.0  # how deep they sit in the arm's inner face
TAB_R0, TAB_R1, TAB_T = 17.0, 41.0, 1.5  # raised ends of the sector that work the switches

PAD_R = 4.5
PAD_AT = 47.2  # friction pad's distance from the axle
PAD_T = 5.0
PAD_POCKET = 6.0

BRACE_X = (76.0, 86.0)  # leaves the azimuth servo's screws and the center screw reachable
BRACE_Z = (-117.0, -91.0)
BRACE_SCREWS_Z = (-111.0, -97.0)


def polar(radius: float, angle: float) -> tuple[float, float]:
    return radius * cos(radians(angle)), radius * sin(radians(angle))


def pad_spot() -> tuple[float, float]:
    return polar(PAD_AT, EL_CONTACT)


def _upright(sketch: Sketch, y0: float, y1: float) -> Shape:
    """A sketch of x and z, as thick as the space between two y values."""
    return at(0, max(y0, y1), 0, "-y") * extrude(sketch, abs(y1 - y0))


def _bearings(p: Params, side: int) -> Shape:
    inner, outer = side * ARM_Y0, side * gears.arm_outside(p)
    inward, outward = ("-y", "+y") if side > 0 else ("+y", "-y")
    second = side * (ARM_Y0 + BEARING_STACK - p.b685_w)
    room = abs(outer - second)
    cut = at(0, inner, 0, inward) * fasteners.bearing_pocket(p, "685", p.b685_w)
    cut += at(0, outer, 0, outward) * fasteners.bearing_pocket(p, "685", room)
    return cut + _upright(Circle(SHOULDER_R), inner, outer)


def _foot_cuts(p: Params, side: int) -> Shape:
    """Screws come up from under the turntable; the nuts slide in from the outside."""
    middle = side * (ARM_Y0 + gears.arm_outside(p)) / 2
    reach = gears.arm_outside(p)
    cuts = []
    for size, places in FOOT_BOLTS.items():
        for x in places:
            up = Pos(x + SETBACK, middle, FOOT)
            cuts.append(up * Rot(180, 0, 0) * fasteners.clearance_hole(size, 16))
            slot = fasteners.nut_slot(size, reach)
            top = FOOT_NUT_Z + fasteners.NUT_HEIGHT[size] + 0.4
            cuts.append(up * Pos(0, 0, top) * Rot(0, 0, 0 if side > 0 else 180) * slot)
    return cuts[0] + cuts[1:]


def _brace_cuts(p: Params, side: int) -> Shape:
    outer = side * gears.arm_outside(p)
    x = sum(BRACE_X) / 2
    cuts = []
    for z in BRACE_SCREWS_Z:
        place = at(x, outer, z, "+y" if side > 0 else "-y")
        cuts += [place * fasteners.clearance_hole("M4", 30), place * fasteners.head_recess_over_air("M4", 4)]
    return cuts[0] + cuts[1:]


def _foot() -> Sketch:
    return make_face(Polyline((FOOT_X0, FOOT), (FOOT_X1, FOOT), (FOOT_X1, FOOT + 14),
                              (FOOT_X0, FOOT + 14), (FOOT_X0, FOOT)))


def arm_left(p: Params) -> Shape:
    """Its rear edge stays forward, clear of the focus servo when the telescope points up."""
    outline = make_face(Polyline((-10, 6), (0, 14), (18, 14), (80, -62), (FOOT_X1, FOOT + 14),
                                 (FOOT_X1, FOOT), (FOOT_X0, FOOT), (41, -62), (-4, -12),
                                 (-10, 6)))
    outline += Circle(12)
    arm = _upright(outline, ARM_Y0, gears.arm_outside(p))
    arm -= _bearings(p, 1) + _foot_cuts(p, 1) + _brace_cuts(p, 1)
    cables = Pos(25, -32) * SlotCenterToCenter(6, 8, rotation=-60)
    return arm - _upright(cables, 0, 100)


def servo_place(p: Params) -> Location:
    """Puts a servo cutter on the outside of the right arm, shaft on the pinion's axis."""
    wheel = Pos(0, gears.SECTOR_Y, 0) * Rot(90, 0, 0)
    outside = gears.arm_outside(p) + gears.SECTOR_Y
    return wheel * Rot(0, 0, EL_CONTACT) * Pos(gears.C_EL, 0, outside) * Rot(0, 0, -90)


def _switch_place(p: Params, low: bool) -> Location:
    """Middle of a switch's mounting holes, on the inner face of the right arm.

    Local x runs outward along the sector's edge at the moment the switch clicks, local y back
    toward that edge, local z out of the arm.
    """
    trip = gears.SECTOR_FROM + SWITCH_LOW if low else gears.SECTOR_TO + SWITCH_HIGH
    away = trip - 90 if low else trip + 90
    x, z = polar(SWITCH_R, trip)
    dx, dz = polar(p.switch_trip, away)
    along, back = polar(1, trip), polar(1, away + 180)
    normal = (0, along[1] * back[0] - along[0] * back[1], 0)
    return Location(Plane(origin=(x + dx, -ARM_Y0 - SWITCH_SUNK, z + dz),
                          x_dir=(along[0], 0, along[1]), z_dir=normal))


def switches(p: Params) -> dict[str, Shape]:
    """The two switches where the arm holds them."""
    from vendor import switch
    found = {}
    for name, low in (("switch low", True), ("switch high", False)):
        place = _switch_place(p, low)
        lift = -1 if place.z_axis.direction.Y < 0 else 1
        body = Pos(0, p.switch_hole_from_top, lift * p.switch_width / 2) * Rot(-90, 0, 0)
        found[name] = place * body * switch(p)
    return found


def stop_slot() -> Sketch:
    """Where the stop pin travels; its ends are the solid stops of the elevation."""
    radius, angle = STOP_PIN
    spare = degrees((STOP_SLOT_W / 2 - PIN_R) / radius)
    start = angle + STOP_LOW + spare
    end = angle + STOP_HIGH - spare
    return SlotCurve(CenterArc((0, 0), radius, start, end - start), STOP_SLOT_W)


@cache
def arm_right(p: Params) -> Shape:
    outer = -gears.arm_outside(p)
    servo = servo_place(p)
    middle = servo * Pos(p.servo_axis_offset, 0, 0)
    center = Pos(middle.position.X, middle.position.Z)
    frame = center * RectangleRounded(p.servo_flange_len + 12, 42, 6, rotation=EL_CONTACT + 90)
    top = [Circle(17)]
    for low in (True, False):
        place = _switch_place(p, low).position
        top.append(Pos(place.X, place.Z) * Circle(14))
    outline = hull(*top) + hull(Circle(32), frame) + hull(frame, _foot())
    arm = _upright(outline, -ARM_Y0, outer)
    arm -= _bearings(p, -1) + _foot_cuts(p, -1) + _brace_cuts(p, -1)

    depth = gears.arm_outside(p) - ARM_Y0
    arm -= servo * fasteners.servo_cutout(p, depth, slide_y=1)
    # Only the horn passes through; the pinion is screwed onto it from the inside.
    horn_room = SlotCenterToCenter(2, p.servo_horn_od + 1.6)
    arm -= servo * extrude(Rot(0, 0, 90) * horn_room, -depth)
    for x in (-1, 1):
        for y in (-1, 1):
            nut = Pos(p.servo_axis_offset + x * p.servo_hole_pitch_len / 2,
                      y * p.servo_hole_pitch_width / 2, -depth)
            for slide in (-1, 1):  # the nut moves with the servo
                arm -= (servo * nut * Pos(0, slide, 0) * Rot(180, 0, 0) * Rot(0, 0, 90)
                        * fasteners.nut_pocket("M3", 3))

    arm -= _upright(stop_slot(), -ARM_Y0, -ARM_Y0 - STOP_SLOT_DEPTH)
    for low in (True, False):
        arm -= _switch_cut(p, low)

    x, z = pad_spot()
    arm -= at(x, -ARM_Y0, z, "+y") * Cylinder(PAD_R + 0.2, 2 * PAD_POCKET)
    arm -= at(x, outer, z, "-y") * fasteners.insert_hole(p, "M3")
    arm -= at(x, outer, z, "-y") * fasteners.clearance_hole("M3", depth)
    return arm


def _switch_cut(p: Params, low: bool) -> Shape:
    """Seat for a switch, open toward the lever and the terminals, and its two screw holes."""
    place = _switch_place(p, low)
    room = span((-p.switch_len / 2 - 0.5, p.switch_len / 2 + 0.5),
                (-14, p.switch_trip), (-SWITCH_SUNK - 1, SWITCH_SUNK + 1))
    slab = _upright(Circle(200), -ARM_Y0 + 5, -ARM_Y0 - SWITCH_SUNK)
    cut = (place * room) & slab
    for side in (-1, 1):  # the screws cut their own thread
        hole = place * Pos(side * p.switch_hole_pitch / 2, 0, 0)
        cut += hole * Cylinder(0.85, 14)
    return cut


def brace(p: Params) -> Shape:
    """Ties the arms together. Nuts slide in from behind."""
    body = span(BRACE_X, (-ARM_Y0, ARM_Y0), BRACE_Z)
    x = sum(BRACE_X) / 2
    for side in (-1, 1):
        for z in BRACE_SCREWS_Z:
            place = at(x, side * ARM_Y0, z, "+y" if side > 0 else "-y")
            body -= place * fasteners.clearance_hole("M4", 20)
            slot = Pos(0, 0, -9) * Rot(0, 0, 90) * fasteners.nut_slot("M4", 20)
            body -= place * slot
    return body


def _axle_boss() -> Shape:
    wide = at(0, gears.SECTOR_Y - gears.WIDTH, 0, "-y") * extrude(Circle(8), HUB_T)
    narrow = _upright(Circle(BOSS_R), gears.SECTOR_Y - gears.WIDTH, -ARM_Y0)
    return wide + narrow


@cache
def sector(p: Params, detail: bool = True) -> Shape:
    """The big elevation gear, screwed to the right side of the cradle."""
    outside = gears.SECTOR_Y - gears.WIDTH
    body = gears.sector_teeth(p, detail) + _upright(Circle(10), gears.SECTOR_Y, outside)
    body += _axle_boss()
    for edge, inward in ((gears.SECTOR_FROM, 1), (gears.SECTOR_TO, -1)):
        first, last = polar(TAB_R0, edge), polar(TAB_R1, edge)
        dx, dz = polar(5, edge + inward * 90)
        tab = make_face(Polyline(first, last, (last[0] + dx, last[1] + dz),
                                 (first[0] + dx, first[1] + dz), first))
        body += _upright(tab, outside, outside - TAB_T)
    body -= at(0, -ARM_Y0, 0, "-y") * fasteners.clearance_hole("M5", 20)
    x, z = polar(*STOP_PIN)
    # The screw cuts its own thread here, which keeps it from backing out toward the tube.
    body -= at(x, outside, z, "-y") * Cylinder(PIN_R - 0.2, 40)
    for x, z in SECTOR_SCREWS:
        body -= at(x, outside, z, "-y") * fasteners.clearance_hole("M3", 20)
        body -= at(x, outside, z, "-y") * fasteners.head_recess("M3", 3.4)
    return body


def axle_spacer(p: Params) -> Shape:
    """Takes the sector's place on the left side."""
    body = _upright(Circle(8), CHEEK_Y1, ARM_Y0 - 1) + _upright(Circle(BOSS_R), CHEEK_Y1, ARM_Y0)
    return body - _upright(Circle(fasteners.CLEARANCE["M5"] / 2), 0, 100)


def bearing_spacer(p: Params) -> Shape:
    """Between the inner rings of two bearings, and under the axle screw's head, where a washer
    would rub on the outer ring."""
    return Cylinder(BOSS_R, SHOULDER_T) - Cylinder(2.65, SHOULDER_T)


def friction_pad(p: Params) -> Shape:
    """Pressed against the sector by a screw, to hold the telescope when the power is off."""
    return Cylinder(PAD_R, PAD_T)


_SERVO = ("servo_len", "servo_width", "servo_flange_len", "servo_flange_to_horn",
          "servo_axis_offset", "servo_hole_pitch_len", "servo_hole_pitch_width",
          "servo_horn_od")
_ARM = {"685": 2, "M5 nut": 2, "M5x20": 1, "M6x20": 2, "M6 nut": 2, "M4x30": 2}

register(PrintedPart("arm_left", arm_left, ("servo_flange_to_horn", "b685_od", "b685_w"), _ARM,
                     (-90, 0, 0)))
register(PrintedPart("arm_right", arm_right, _SERVO + (
    "insert_m3_od", "insert_m3_len", "switch_len", "switch_width", "switch_hole_pitch",
    "switch_hole_from_top", "switch_trip", "b685_od", "b685_w"),
    _ARM | {"M3x20 socket": 4, "M3 nut": 4, "M3 washer": 4, "M2x12": 4, "M3 insert": 1,
            "M3x16 socket": 1}, (90, 0, 0)))
register(PrintedPart("brace", brace, (), {"M4 nut": 4}, (0, 90, 0)))
register(PrintedPart("sector", sector, (), {"M3x10": 4, "M5x20": 1}, (-90, 0, 0)))
register(PrintedPart("axle_spacer", axle_spacer, (), {}, (90, 0, 0)))
register(PrintedPart("bearing_spacer", bearing_spacer, (), quantity=4))
register(PrintedPart("friction_pad", friction_pad, (), material="TPU"))
