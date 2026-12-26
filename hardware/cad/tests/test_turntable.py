from itertools import combinations
from math import hypot

import pytest
from build123d import Axis, GeomType

import fasteners as f
import gears
from assembly import box_gap, build, clearances, overlaps
from params import PLATE_R, PLATE_Z0, load
from parts import PARTS, fork, turntable

NAMES = ("turntable", "base", "azimuth_ring", "center_post")
BUILD = {part.name: part.build for part in PARTS}


@pytest.mark.parametrize("change", [-1, 1])
@pytest.mark.parametrize("name", NAMES)
def test_builds_off_nominal(name, change):
    p = load(pipe_od=48.3 + change, servo_len=40.5 + change, servo_flange_to_horn=17 + change)
    shape = BUILD[name](p)
    assert shape.is_valid and len(shape.solids()) == 1


@pytest.mark.parametrize("start", [0, 90, 180, 270])
def test_azimuth_turn_clears_the_base(p, start):
    for az in range(start, start + 90, 15):
        assert clearances(build(p, az=az), 0.99, "fixed") == []


def test_rollers_touch_the_track(p):
    placed = build(p)
    rollers = placed["rollers"].shape
    track = placed["azimuth_ring"].shape.bounding_box().max.Z
    assert len(rollers.solids()) == 4
    for roller in rollers.solids():
        assert roller.bounding_box().min.Z == pytest.approx(track, abs=0.01)
        center = roller.center()
        inside, outside = (hypot(center.X, center.Y) + half for half in (-2.5, 2.5))
        assert turntable.TRACK_R0 <= inside and outside <= PLATE_R


def test_plate_rides_on_the_rollers_not_on_the_track(p):
    assert BUILD["turntable"](p).bounding_box().min.Z == pytest.approx(PLATE_Z0)


@pytest.mark.parametrize("change", [-2, 0, 2])
def test_center_bolt_length(change):
    """M5x40 from above the turntable, through the nut under the base, with enough floor to hold."""
    p = load(servo_flange_to_horn=17 + change)
    end = turntable.CENTER_BEARING_TOP + fork.SPACER_T - 40
    assert end <= turntable.center_nut_z(p) - f.NUT_HEIGHT["M5"]
    assert turntable.floor_top(p) - turntable.center_nut_z(p) >= 1


def test_center_stack_has_no_gap(p):
    """The post carries the bearing's inner ring a little below the seat of its outer ring."""
    post = BUILD["center_post"](p).bounding_box()
    seat = turntable.CENTER_BEARING_TOP - p.b685_w
    assert turntable.floor_top(p) + post.size.Z == pytest.approx(seat - turntable.PRELOAD)


def test_center_bearing_pulls_the_turntable_down(p):
    """Plastic under its outer ring; without it the bearing would come out of its pocket."""
    plate = turntable.turntable(p)
    seat = turntable.CENTER_BEARING_TOP - p.b685_w
    assert plate.is_inside((0, 5.0, seat - 0.5))
    assert not plate.is_inside((0, 5.0, seat + 0.5))


def test_center_post_turns_freely_in_the_turntable(p):
    placed = build(p)
    assert placed["center_post"].shape.distance_to(placed["turntable"].shape) >= 0.5


def test_the_center_nut_is_held_all_around(p):
    """Its pocket is as deep as the nut, so that it cannot turn or stick out into the pipe."""
    assert turntable.center_nut_z(p) - turntable.pipe_stop(p) >= f.NUT_HEIGHT["M5"]


def test_cuts_in_the_turntable_keep_apart(p):
    """Screws of the arms, rollers, servo, bearings and tray must not run into each other."""
    cuts = turntable.cuts(p)
    boxes = {name: cut.bounding_box() for name, cut in cuts.items()}
    close = [(a, b) for a, b in combinations(cuts, 2)
             if box_gap(boxes[a], boxes[b]) < 1.2 and cuts[a].distance_to(cuts[b]) < 1.2]
    assert close == []


def test_arm_screws_line_up_with_the_feet(p):
    """Each foot hole continues the turntable's."""
    arms = [build(p)[name].shape for name in ("arm_left", "arm_right")]
    for name, cut in turntable.cuts(p).items():
        if name.startswith("foot"):
            size = name.split()[1]
            holes = [face.axis_of_rotation.position for arm in arms
                     for face in arm.faces().filter_by(GeomType.CYLINDER)
                     if abs(2 * face.radius - f.CLEARANCE[size]) < 1e-4
                     and face.axis_of_rotation.is_parallel(Axis.Z)]
            center = cut.bounding_box().center()
            assert any(hypot(h.X - center.X, h.Y - center.Y) < 0.01 for h in holes), name


def test_collar_grips_the_pipe(p):
    box = BUILD["base"](p).bounding_box()
    assert box.min.Z == pytest.approx(turntable.pipe_stop(p) - turntable.COLLAR_LEN)
    assert turntable.COLLAR_LEN >= p.pipe_od


def test_pinion_clears_the_base_floor(p):
    assert gears.ring_z0(p) - turntable.floor_top(p) >= 1.5


def test_turntable_parts_do_not_overlap(p):
    placed = build(p)
    assert overlaps(placed, "turntable") == []
    assert overlaps(placed, "fixed") == []
