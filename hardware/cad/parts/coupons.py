"""Small prints that show which fits work, before a large part depends on them."""

from build123d import Box, Cylinder, Pos, Rectangle, Rot, Shape, extrude

import fasteners
import gears
from params import Params
from parts.tube_group import EAR_GAP, EAR_Y, ring_profile
from parts.turntable import collar_profile, collar_screw_x
from registry import PrintedPart, register
from shapes import UP

SLICE = 10.0
PIN_R = 3.4


def ring(p: Params) -> Shape:
    """Slice of a tube ring, left closed on one side so that it stays one piece."""
    bridge = Pos(-EAR_Y, 0) * Rectangle(10, EAR_GAP)
    screw = Pos(EAR_Y, 0, SLICE / 2) * Rot(90, 0, 0) * Cylinder(2.25, 40)
    return extrude(ring_profile(p) + bridge, SLICE) - screw


def collar(p: Params) -> Shape:
    screw = Pos(collar_screw_x(p), 0, SLICE / 2) * Rot(90, 0, 0) * Cylinder(2.75, 40)
    return extrude(collar_profile(p), SLICE) - screw


def holes(p: Params) -> Shape:
    """Pockets in three sizes, marked with one, two or three dots from tight to loose.

    Rows from the front: 685, 624, then inserts M3, M4, M5. The nut pockets are at the right end.
    """
    top = 12.0
    plate = Pos(37, 36, 0) * Box(94, 86, top, align=UP)
    rows = [
        *((lambda fit, kind=kind: fasteners.bearing_pocket(p, kind, 6, fit), (0.0, 0.1, 0.2))
          for kind in ("685", "624")),
        *((lambda fit, size=size: fasteners.insert_hole(p, size, fasteners.FIT_INSERT + fit),
           (-0.2, 0.0, 0.2)) for size in ("M3", "M4", "M5")),
    ]
    for row, (cutter, fits) in enumerate(rows):
        for column, fit in enumerate(fits):
            at = Pos(20 * column, 2 + 17 * row, top)
            plate -= at * cutter(fit)
            for dot in range(column + 1):
                plate -= at * Pos(9.0, 3 * dot - 3, 0) * Cylinder(0.75, 1.2)
    for row, size in enumerate(("M3", "M4", "M5")):
        at = Pos(72, 8 + 26 * row, top)
        plate -= at * (fasteners.nut_pocket(size, fasteners.NUT_HEIGHT[size] + 0.5)
                       + fasteners.clearance_hole(size, top))
    return plate


def gears_sample(p: Params) -> Shape:
    """A few fixed teeth of the big gear and a pin for the pinion at the designed distance."""
    reach = Pos(gears.WHEEL_R, 0, 0) * Box(24, 34, gears.WIDTH, align=UP)
    teeth = Pos(0, 0, 4) * (gears.wheel(p) & reach)
    plate = Pos(gears.WHEEL_R + 6, 0, 0) * Box(48, 40, 4.5, align=UP)
    pin = Pos(gears.C_EL, 0, 0) * Cylinder(PIN_R, 4.5 + gears.WIDTH, align=UP)
    return plate + teeth + pin


register(PrintedPart("coupon_ring", ring, ("tube_od",)))
register(PrintedPart("coupon_collar", collar, ("pipe_od",)))
register(PrintedPart("coupon_holes", holes, (
    "insert_m3_od", "insert_m3_len", "insert_m4_od", "insert_m4_len", "insert_m5_od",
    "insert_m5_len", "b685_od", "b624_od")))
register(PrintedPart("coupon_gears", gears_sample, ()))
register(PrintedPart("pinion", gears.pinion, ("servo_horn_screw_circle",), quantity=2))
