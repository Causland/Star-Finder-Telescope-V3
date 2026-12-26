"""Holder for the battery and the ESP32 on the front of the turntable. Mount frame.

Simple on purpose: any board and battery of about this size slide in from the left. It prints
standing on its right end.
"""

from build123d import Cylinder, Location, Plane, Polyline, Pos, Rot, Shape, extrude, make_face

import fasteners
from params import PLATE_TOP, Params
from parts.turntable import TRAY_SCREWS
from registry import PrintedPart, register
from shapes import at, span

WALL = 2.6
FLOOR_T = 3.5
PLAY = 0.8  # around the battery and the board
X0 = 23.0  # rear face, just ahead of the fork's feet
LIP = 1.5  # how far the walls reach over the board
STRAP = (3.5, 14.0)  # slot for a strap across the open end: thickness, width
STRAP_WALL = 3.0
COIN = 21.2  # US nickel: 5 g and not magnetic
COIN_FLOOR = 5.8  # keeps the coins above the heads of the two front screws
COIN_WALL = 15.0  # height of the channel for the coins
COIN_END = 9.0  # height of its left end, which slopes to print without supports


def _inside_x(p: Params) -> tuple[float, float]:
    return X0 + WALL, X0 + WALL + p.battery_width + PLAY


def _right(p: Params) -> float:
    """Inner face of the closed right end."""
    return -(p.battery_len + PLAY) / 2


def _deck(p: Params) -> float:
    """Top of the plate between the battery and the board."""
    return PLATE_TOP + FLOOR_T + p.battery_height + PLAY + WALL


def _board_x(p: Params) -> float:
    return sum(_inside_x(p)) / 2


def _left(p: Params) -> float:
    return -_right(p)


def battery_place(p: Params) -> Location:
    x0, x1 = _inside_x(p)
    return Pos((x0 + x1) / 2, 0, PLATE_TOP + FLOOR_T + PLAY / 2)


def esp32_place(p: Params) -> Location:
    """USB port at the open left end."""
    return (Pos(_board_x(p), _left(p) - p.esp32_len / 2, _deck(p) + PLAY / 4)
            * Rot(0, 0, -90))


def _coins_x(p: Params) -> tuple[float, float]:
    x0 = _inside_x(p)[1] + WALL
    return x0, x0 + COIN + PLAY


def ballast(p: Params) -> Shape:
    """A roll of 40 nickels lying in its channel."""
    middle = sum(_coins_x(p)) / 2
    return (Pos(middle, 0, PLATE_TOP + COIN_FLOOR + COIN / 2 + 0.05) * Rot(90, 0, 0)
            * Cylinder(COIN / 2, 78))


def _flange(p: Params) -> Shape:
    """Rear foot for two screws. Its right end slopes so that it prints without supports."""
    x0, rear = X0 + 1, 8.0
    end = _right(p) - WALL + 0.5
    outline = [(x0, end), (rear, end + x0 - rear), (rear, 33), (x0, 33), (x0, end)]
    return extrude(Pos(0, 0, PLATE_TOP) * make_face(Polyline(*outline)), FLOOR_T)


def tray(p: Params) -> Shape:
    x0, x1 = _inside_x(p)
    right, left, deck = _right(p), _left(p), _deck(p)
    end = left + STRAP[0] + 2 * STRAP_WALL
    body = span((X0, x1 + WALL), (right - WALL, left), (PLATE_TOP, deck))
    for wall in ((X0, x0), (x1, x1 + WALL)):  # carry the strap past the battery's end
        body += span(wall, (left - 1, end), (PLATE_TOP, deck))
    body -= span((x0, x1), (right, end + 1), (PLATE_TOP + FLOOR_T, deck - WALL))
    middle = PLATE_TOP + FLOOR_T + (p.battery_height + PLAY) / 2
    body -= span((X0 - 1, x1 + WALL + 1), (left + STRAP_WALL, left + STRAP_WALL + STRAP[0]),
                 (middle - STRAP[1] / 2, middle + STRAP[1] / 2))

    # Channel for the board, closed at its right end by a stop.
    half = (p.esp32_width + PLAY) / 2
    top = deck + p.esp32_height + PLAY
    stop = left - p.esp32_len - PLAY / 2
    center = _board_x(p)
    for side in (-1, 1):
        wall = sorted((center + side * half, center + side * (half + WALL)))
        lip = sorted((center + side * (half - LIP), center + side * (half + WALL)))
        body += span(tuple(wall), (stop - WALL, left), (deck - 0.5, top + 1.6))
        body += span(tuple(lip), (stop - WALL, left), (top, top + 1.6))
    # A slope under the stop and the walls, which would start in mid-air when it prints.
    height = top + 1.6 - deck
    slope = Polyline((stop, deck - 0.5), (stop, deck + height), (stop - WALL, deck + height),
                     (stop - WALL - height, deck), (stop - WALL - height, deck - 0.5),
                     (stop, deck - 0.5))
    seen_from_front = Plane(origin=(center - half - WALL, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    body += extrude(seen_from_front * make_face(slope), 2 * (half + WALL))

    coins = _coins_x(p)
    ends = (right - WALL, left)
    body += span((coins[0] - 1, coins[1] + WALL), ends,
                 (PLATE_TOP, PLATE_TOP + COIN_FLOOR + COIN_WALL))
    body -= span(coins, (right, left + 1), (PLATE_TOP + COIN_FLOOR, deck + 20))
    floor, inside = PLATE_TOP + COIN_FLOOR - 0.5, left - WALL
    end = Polyline((left, floor), (left, floor + 0.5 + COIN_END), (inside, floor + 0.5 + COIN_END),
                   (inside - COIN_END, floor + 0.5), (inside - COIN_END, floor), (left, floor))
    across = Plane(origin=(coins[0] - 0.5, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    body += extrude(across * make_face(end), coins[1] - coins[0] + 1)

    body += _flange(p)
    for x, y in TRAY_SCREWS:
        head = at(x, y, PLATE_TOP + FLOOR_T, "+z")
        body -= head * fasteners.clearance_hole("M3", 10)
        if x > coins[0]:
            body -= head * Pos(0, 0, 10) * fasteners.head_recess("M3", 10)
    return body


register(PrintedPart("tray", tray, (
    "battery_len", "battery_width", "battery_height", "esp32_len", "esp32_width", "esp32_height"),
    {"M3x10": 4}, (90, 0, 0)))
