"""Open box for the battery and the ESP32 on the front of the turntable. Mount frame.

Simple on purpose: any board and battery of about this size go in, and one strap holds both.
"""

from build123d import Location, Pos, Rot, Shape

import fasteners
import finish
from params import PLATE_TOP, Params
from parts.turntable import TRAY_SCREWS
from registry import PrintedPart, register
from shapes import at, span

WALL = 2.6
WALL_H = 10.0  # above the floor
FLOOR_T = 4.0
PLAY = 0.8  # around the battery and the board
X0 = 23.0  # rear face, just ahead of the fork's feet
FLANGE_X0, FLANGE_Y = 8.0, 33.0  # rear foot for two screws
STRAP = (1.8, 14.0)  # groove for the strap in the floor, under the walls: depth, width
STRAP_Y = 41.0  # beside the flange, over the battery and the board


def _battery_x(p: Params) -> tuple[float, float]:
    return X0 + WALL, X0 + WALL + p.battery_width + PLAY


def _board_x(p: Params) -> tuple[float, float]:
    x0 = _battery_x(p)[1] + WALL
    return x0, x0 + p.esp32_width + PLAY


def _left(p: Params) -> float:
    """The open end; the closed right end mirrors it."""
    return (p.battery_len + PLAY) / 2


def battery_place(p: Params) -> Location:
    return Pos(sum(_battery_x(p)) / 2, 0, PLATE_TOP + FLOOR_T)


def esp32_place(p: Params) -> Location:
    """USB port at the open left end."""
    return (Pos(sum(_board_x(p)) / 2, _left(p) - p.esp32_len / 2, PLATE_TOP + FLOOR_T)
            * Rot(0, 0, -90))


def tray(p: Params) -> Shape:
    left, floor = _left(p), PLATE_TOP + FLOOR_T
    front = _board_x(p)[1] + WALL
    body = span((X0, front), (-left - WALL, left), (PLATE_TOP, floor + WALL_H))
    body = finish.soften(body + span((FLANGE_X0, X0 + 1), (-FLANGE_Y, FLANGE_Y), (PLATE_TOP, floor)),
                         (0, 0, 0))
    for x in (_battery_x(p), _board_x(p)):
        body -= span(x, (-left, left + 1), (floor, floor + WALL_H + 1))
    body -= span((X0 - 1, front + 1), (STRAP_Y - STRAP[1] / 2, STRAP_Y + STRAP[1] / 2),
                 (floor - STRAP[0], floor))
    for x, y in TRAY_SCREWS:
        body -= at(x, y, floor, "+z") * fasteners.clearance_hole("M3", 10)
    return body


register(PrintedPart("tray", tray, (
    "battery_len", "battery_width", "esp32_len", "esp32_width"), {"M3x10": 3}))
