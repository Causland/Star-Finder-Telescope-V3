from math import hypot

import pytest
from build123d import Cylinder, Pos

import vendor
from assembly import build, overlaps
from params import ARM_Y0, PLATE_TOP, load
from parts import tray, turntable
from shapes import UP, span


def shared(a, b):
    common = a & b
    return sum(solid.volume for solid in common.solids()) if common else 0


@pytest.mark.parametrize("change", [-2, 2])
def test_builds_off_nominal(change):
    p = load(battery_len=102 + change, battery_height=16.5 + change, esp32_width=28 + change / 2,
             esp32_len=55 + change)
    shape = tray.tray(p)
    assert shape.is_valid and len(shape.solids()) == 1


def test_boards_fit(p):
    body = tray.tray(p)
    assert shared(body, tray.esp32_place(p) * vendor.esp32(p)) == 0
    assert shared(body, tray.battery_place(p) * vendor.battery(p)) == 0


def test_battery_and_board_slide_out_to_the_left(p):
    body = tray.tray(p)
    for step in (20, 60, 100):
        assert shared(body, Pos(0, step, 0) * tray.battery_place(p) * vendor.battery(p)) == 0
        assert shared(body, Pos(0, step, 0) * tray.esp32_place(p) * vendor.esp32(p)) == 0


def test_usb_is_reachable(p):
    """Room for a plug and the first bit of its cable."""
    board = (tray.esp32_place(p) * vendor.esp32(p)).bounding_box()
    middle, z = board.center().X, board.center().Z
    plug = span((middle - 6, middle + 6), (board.max.Y, board.max.Y + 40), (z - 4, z + 4))
    for name, part in build(p).items():
        if part.group == "turntable":
            assert shared(part.shape, plug) == 0, name


def test_screws_line_up_and_can_be_reached_from_above(p):
    body = tray.tray(p)
    for x, y in turntable.TRAY_SCREWS:
        assert not body.is_inside((x, y, PLATE_TOP + 1)), "no hole for the screw"
        assert body.is_inside((x + 2.6, y, PLATE_TOP + 1)), "nothing under the screw's head"
        driver = Pos(x, y, PLATE_TOP + tray.FLOOR_T + 0.1) * Cylinder(3.0, 100, align=UP)
        for name in ("tray", "brace", "arm_left", "arm_right", "turntable"):
            assert shared(build(p)[name].shape, driver) == 0, name


def test_tray_clears_the_arms_and_the_center_nut(p):
    placed = build(p)
    assert overlaps(placed, "turntable") == []
    corners = tray.tray(p).vertices()
    assert all(hypot(v.X, v.Y) > 6.5 for v in corners)
    assert all(abs(v.Y) < ARM_Y0 for v in corners if v.X < 20.5)


def test_one_strap_goes_around_battery_and_board(p):
    """In the floor's groove, out under the walls, up behind the battery and over both."""
    y0, y1 = tray.STRAP_Y - tray.STRAP[1] / 2 + 0.2, tray.STRAP_Y + tray.STRAP[1] / 2 - 0.2
    front = tray.tray(p).bounding_box().max.X
    floor = PLATE_TOP + tray.FLOOR_T
    under = span((tray.X0 - 1, front + 1), (y0, y1), (floor - 1.6, floor - 0.1))
    behind = span((tray.X0 - 2, tray.X0 - 0.2), (y0, y1), (PLATE_TOP, PLATE_TOP + 30))
    for path in (under, behind):
        for name in ("tray", "turntable", "brace"):
            assert shared(build(p)[name].shape, path) == 0, name
    for thing in (tray.battery_place(p) * vendor.battery(p), tray.esp32_place(p) * vendor.esp32(p)):
        box = thing.bounding_box()
        assert box.min.Y < y0 and y1 < box.max.Y
