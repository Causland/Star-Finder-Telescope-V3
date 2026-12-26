"""The gears of both axes: a 15-tooth pinion on the servo drives 90 teeth, 6:1."""

from functools import cache
from math import cos, radians, sin

from build123d import Cylinder, Polyline, Pos, Rot, Shape, extrude, make_face
from py_gearworks import SpurGear, SpurRingGear

from params import PLATE_TOP, Params
from shapes import UP


MODULE = 1.5
PINION_TEETH = 15
WHEEL_TEETH = 90
WIDTH = 8.0
PLAY = 0.2  # added to the center distance, for printed teeth
C_AZ = MODULE * (WHEEL_TEETH - PINION_TEETH) / 2 - PLAY  # internal gear: closer is looser
C_EL = MODULE * (WHEEL_TEETH + PINION_TEETH) / 2 + PLAY
WHEEL_R = MODULE * WHEEL_TEETH / 2
TIP_R = WHEEL_R + MODULE  # elevation wheel, outside
RING_TIP_R = WHEEL_R - 1.2 * MODULE  # azimuth ring, inside
RING_OUTER_R = 75.0
PINION_TIP_R = 12.7
COLLAR, COLLAR_R = 2.5, 9.0  # keeps the servo's horn off the big gear
SECTOR_FROM, SECTOR_TO = -150.0, -35.0  # direction in the tube frame: 0 forward, -90 down
SECTOR_Y = -40.0  # face next to the cradle


def arm_outside(p: Params) -> float:
    """Outer face of the fork arms, left and right: the servo's ears rest on it."""
    return -SECTOR_Y + WIDTH + COLLAR + p.servo_flange_to_horn


def ring_z0(p: Params) -> float:
    """Bottom of the azimuth ring's teeth, with the servo's ears on top of the turntable."""
    return PLATE_TOP - p.servo_flange_to_horn - COLLAR - WIDTH


@cache
def _tooth_gear(teeth: int) -> Shape:
    return SpurGear(number_of_teeth=teeth, module=MODULE, height=WIDTH).build_part()


@cache
def _tooth_ring(height: float) -> Shape:
    outside = (RING_OUTER_R - WHEEL_R) / MODULE
    return SpurRingGear(number_of_teeth=WHEEL_TEETH, module=MODULE, height=height,
                        outside_ring_coefficient=outside).build_part()


def pinion(p: Params, detail: bool = True) -> Shape:
    """Teeth from z = 0 to 8, then a collar the servo's horn sits on. Fits both axes.

    Four of the servo's own horn screws go in from the z = 0 side.
    """
    teeth = _tooth_gear(PINION_TEETH) if detail else Cylinder(PINION_TIP_R, WIDTH, align=UP)
    length = WIDTH + COLLAR
    body = teeth + Pos(0, 0, WIDTH) * Cylinder(COLLAR_R, COLLAR, align=UP)
    if not detail:
        return body
    body -= Cylinder(3.5, length, align=UP)
    for angle in range(45, 360, 90):
        at = Rot(0, 0, angle) * Pos(p.servo_horn_screw_circle / 2, 0, 0)
        body -= at * (Cylinder(1.2, length, align=UP) + Cylinder(1.9, length - 3, align=UP))
    return body


def wheel(p: Params, detail: bool = True) -> Shape:
    """Full 90-tooth gear, z = 0 to 8."""
    return _tooth_gear(WHEEL_TEETH) if detail else Cylinder(TIP_R, WIDTH, align=UP)


def ring_teeth(p: Params, detail: bool = True, height: float = WIDTH) -> Shape:
    """90-tooth internal gear, standing on z = 0."""
    if detail:
        return _tooth_ring(height)
    return Cylinder(RING_OUTER_R, height, align=UP) - Cylinder(RING_TIP_R, height, align=UP)


def sector_teeth(p: Params, detail: bool = True) -> Shape:
    """The part of the wheel the elevation axis uses, in the tube frame."""
    reach = 2 * TIP_R
    angles = [radians(SECTOR_FROM + i * (SECTOR_TO - SECTOR_FROM) / 8) for i in range(9)]
    outline = [(0, 0), *((reach * cos(a), reach * sin(a)) for a in angles), (0, 0)]
    wedge = extrude(make_face(Polyline(*outline)), WIDTH)
    return Pos(0, SECTOR_Y, 0) * Rot(90, 0, 0) * (wheel(p, detail) & wedge)


def pinion_angle(contact: float, wheel_angle: float, internal: bool) -> float:
    """Pinion rotation that fits its teeth into the wheel's.

    `contact` is the direction from the wheel's center to the pinion's; all in degrees.
    """
    ratio = WHEEL_TEETH / PINION_TEETH
    if internal:
        return contact + ratio * (wheel_angle - contact)
    return contact + 180 + 180 / PINION_TEETH - ratio * (wheel_angle - contact)
