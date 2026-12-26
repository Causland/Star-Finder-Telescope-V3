from math import hypot

import pytest
from build123d import Cylinder, Pos, Rectangle, Rot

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


def test_board_cannot_fall_out_upward(p):
    lifted = Pos(0, 0, 4) * tray.esp32_place(p) * vendor.esp32(p)
    assert shared(tray.tray(p), lifted) > 10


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


def test_ballast_fits_over_the_screws(p):
    """The coins must not rest on the screw heads."""
    coins = tray.ballast(p)
    assert shared(tray.tray(p), coins) == 0
    for x, y in turntable.TRAY_SCREWS:
        head = Pos(x, y, PLATE_TOP + tray.FLOOR_T) * Cylinder(2.8, 3, align=UP)
        assert shared(head, coins) == 0


def test_tray_clears_the_arms_and_the_center_nut(p):
    placed = build(p)
    assert overlaps(placed, "turntable") == []
    corners = tray.tray(p).vertices()
    assert all(hypot(v.X, v.Y) > 6.5 for v in corners)
    assert all(abs(v.Y) < ARM_Y0 for v in corners if v.X < 20.5)


def test_nothing_starts_in_mid_air_when_printed(p):
    """Standing on its right end, each layer may reach only a little past the one below."""
    body = tray.tray(p)
    y0, y1 = body.bounding_box().min.Y, body.bounding_box().max.Y
    step = 0.5
    levels = [y0 + 0.1 + step * i for i in range(int((y1 - y0) / step))]
    areas = [sum(face.area for face in (body & (Pos(0, y, 0) * Rot(90, 0, 0)
                                                * Rectangle(400, 400))).faces()) for y in levels]
    jumps = [y for y, a, b in zip(levels[1:], areas, areas[1:])
             if b - a > 80]  # less than that is a bridge over the slot for the strap
    # The end of the coins' channel is a bridge too, held on three sides.
    assert jumps == [pytest.approx(tray._left(p) - tray.WALL, abs=step)]
