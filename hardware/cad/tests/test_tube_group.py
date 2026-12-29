import pytest
from build123d import Align, Axis, Box, GeomType, Pos

import fasteners
from params import (CHEEK_Y0, CHEEK_Y1, FIT_SLIDE, IMU_TOP, IMU_X, RAIL_Z1, SLIDE_MAX, SLIDE_MIN,
                    load, tube_ends)
from parts import tube_group as tg
from parts import PARTS

NAMES = ("ring_front", "ring_rear", "cap_imu", "cap", "rail", "cradle")
BUILD = {part.name: part.build for part in PARTS}


def cylinders(shape, diameter):
    return [face for face in shape.faces().filter_by(GeomType.CYLINDER)
            if abs(2 * face.radius - diameter) < 1e-4]


@pytest.mark.parametrize("change", [-1, 1])
@pytest.mark.parametrize("name", NAMES)
def test_builds_off_nominal(name, change):
    p = load(tube_od=53.8 + change, tube_straight_len=181.4 + 3 * change)
    shape = BUILD[name](p)
    assert shape.is_valid and len(shape.solids()) == 1


def test_focus_servo_holes_line_up_with_the_knob(p):
    """The servo's four ear holes sit around a shaft on the knob's axis, body to the rear."""
    rear, _ = tube_ends(p)
    holes = [face.axis_of_rotation.position
             for face in cylinders(tg.ring_rear(p), p.insert_m3_od - 0.4 + fasteners.FIT_INSERT)
             if abs(face.axis_of_rotation.direction.Y) > 0.99]
    centers = {(round(h.X, 2), round(h.Z, 2)) for h in holes}
    knob_x, knob_z = rear - p.knob_behind_tube, -p.knob_below_axis
    assert centers == {
        (round(knob_x - p.servo_axis_offset + side * p.servo_hole_pitch_len / 2, 2),
         round(knob_z + up * p.servo_hole_pitch_width / 2, 2))
        for side in (-1, 1) for up in (-1, 1)}


def test_focus_servo_ears_rest_where_its_horn_meets_the_knob(p):
    outer = tg.ring_rear(p).bounding_box().max.Y
    assert outer == pytest.approx(p.focus_horn_side + p.servo_flange_to_horn)


def test_imu_platform_is_square_to_the_tube(p):
    top = max(tg.cap_imu(p).faces(), key=lambda face: face.center().Z)
    assert top.area > 1000
    assert tuple(top.normal_at()) == pytest.approx((0, 0, 1))
    assert top.center().Z == pytest.approx(IMU_TOP)


def test_imu_boards_fit_on_the_platform(p):
    box = tg.cap_imu(p).bounding_box()
    assert box.max.X >= IMU_X + 8  # half of the GY-521's 16 mm
    assert len(cylinders(tg.cap_imu(p), p.insert_m3_od - 0.4 + fasteners.FIT_INSERT)) == 2


def test_rail_slides_through_the_cradle(p):
    rail, cradle = tg.rail(p), tg.cradle(p)
    for slide in (SLIDE_MIN, 0, SLIDE_MAX):
        gap = (Pos(slide, 0, 0) * rail).distance_to(cradle)
        assert gap == pytest.approx(FIT_SLIDE / 2, abs=0.01)


def test_rings_stay_off_the_cradle_over_the_slide(p):
    cradle = tg.cradle(p)
    for slide in (SLIDE_MIN, SLIDE_MAX):
        for ring in (tg.ring_front(p), tg.ring_rear(p), tg.cap(p)):
            assert (Pos(slide, 0, 0) * ring).distance_to(cradle) >= 1


def test_axle_screws_cross_the_tube_axis(p):
    axes = [face.axis_of_rotation.position for face in cylinders(tg.cradle(p), 5.5)]
    on_axis = [spot for spot in axes if abs(spot.X) < 1e-6 and abs(spot.Z) < 1e-6]
    assert sorted(spot.Y > 0 for spot in on_axis) == [False, True]
    assert len(axes) == 2


def test_cradle_leaves_the_tube_free(p):
    from vendor import telescope
    assert tg.cradle(p).distance_to(telescope(p)["tube"]) >= 0.8


def test_feet_and_cradle_agree_with_the_rail_height(p):
    for ring in (tg.ring_front(p), tg.ring_rear(p)):
        foot = ring.faces().filter_by(GeomType.PLANE).sort_by(Axis.Z)
        assert any(face.center().Z == pytest.approx(RAIL_Z1) and face.area > 200 for face in foot)
    assert tg.cradle(p).bounding_box().min.Y == pytest.approx(-CHEEK_Y1)
    assert CHEEK_Y0 > tg.ring_radius(p)


def test_front_ring_sits_behind_the_black_band(p):
    """The band is thicker than the tube, so a ring made for the tube does not fit over it."""
    from vendor import telescope
    front = tg.ring_front(p).bounding_box().max.X
    assert front <= tube_ends(p)[1] - p.tube_band_len
    for part in (tg.ring_front(p), tg.cap_imu(p)):
        assert part.distance_to(telescope(p)["tube"]) > 0


def test_focus_switches_slide_over_the_draw_tube(p):
    """Along the slot in the rear cap, over all of the guessed travel and behind the focuser."""
    slot = [face for face in cylinders(tg.cap(p), p.switch_hole_dia + 0.3)
            if abs(face.axis_of_rotation.direction.Y) > 0.99]
    ends = sorted(face.axis_of_rotation.position.X for face in slot)
    for x, _ in tg.focus_switch_spots(p).values():
        for side in (-1, 1):
            assert ends[0] <= x + side * p.switch_hole_pitch / 2 <= ends[-1]


def test_rear_cap_clears_the_focuser(p):
    from vendor import telescope
    for name, thing in telescope(p).items():
        beside_the_ring = name in ("tube", "focuser")  # these do not move in it
        assert tg.cap(p).distance_to(thing) >= (0.4 if beside_the_ring else 1), name


def test_focus_switches_click_just_inside_the_travel(p):
    """Each roller is on the ridge only in the last part of the travel toward its end; on the
    ridge, it is pushed past its click."""
    ridge_in = tube_ends(p)[0] - p.focus_barrel_len
    ridge_out = ridge_in - p.focus_travel
    end_out, end_in = ridge_out - p.drawtube_ridge_len, ridge_in - p.drawtube_ridge_len
    spots = tg.focus_switch_spots(p)
    roller = {name: x - p.switch_roller_back for name, (x, _) in spots.items()}
    assert ridge_out < roller["front"] < ridge_in  # in front of the ridge until near the inner end
    assert end_out < roller["rear"] < end_in  # behind the draw tube until near the outer end
    assert roller["rear"] < ridge_out
    for _, z in spots.values():
        assert z - p.switch_trip < p.drawtube_ridge_od / 2


def test_magnetometer_sits_in_its_pocket(p):
    """Taped onto the pocket's floor, with room round it, the pins' side open to the platform's
    edge, and clear of the accelerometer's inserts."""
    from params import IMU_TOP, IMU_X
    platform = tg.cap_imu(p)
    side = p.imu_mag_side
    board = Pos(IMU_X + 4, tg.MAG_Y, IMU_TOP - tg.MAG_POCKET_DEPTH) * Box(
        side, side, p.imu_mag_t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert board.distance_to(platform) == pytest.approx(0, abs=1e-6)  # resting on the floor
    assert (board & platform).volume < 1e-6
    for dx, dy in ((0.25, 0), (-0.25, 0), (0, 0.25)):  # room to fit it
        assert (Pos(dx, dy, 0.01) * board & platform).volume < 1e-6
    pins = Pos(IMU_X + 4, -26, IMU_TOP - 0.5) * Box(10, 2, 0.6)
    assert (pins & platform).volume < 1e-6
    holes = [Pos(IMU_X + 4, tg.ACCEL_Y + s * p.imu_accel_hole_pitch / 2, IMU_TOP)
             for s in (-1, 1)]
    assert all(board.distance_to(h.position) > p.insert_m3_od / 2 + 2 for h in holes)
