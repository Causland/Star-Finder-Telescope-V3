import pytest
from build123d import Box, Pos, Vector

from assembly import Placed, box_gap, build, clearances, overlaps
from params import SLIDE_MAX, SLIDE_MIN, STOP_HIGH, STOP_LOW

ELEVATIONS = [STOP_LOW, -7.5, -5, *range(0, 80, 5), 80, 82.5, STOP_HIGH]


def test_clearances_reports_only_close_pairs_of_different_groups():
    placed = {
        "a": Placed(Box(10, 10, 10), "tube", 1, Vector()),
        "same group": Placed(Pos(-30, 0, 0) * Box(10, 10, 10), "tube", 1, Vector()),
        "near": Placed(Pos(0, 11, 0) * Box(10, 10, 10), "fixed", 1, Vector()),
        "far": Placed(Pos(0, 0, 40) * Box(10, 10, 10), "fixed", 1, Vector()),
    }
    assert clearances(placed, limit=1.2, moving="tube") == [
        ("a", "near", pytest.approx(1))]


@pytest.mark.parametrize("el", ELEVATIONS)
def test_nothing_collides_over_the_travel(p, el):
    for slide in (SLIDE_MIN, 0, SLIDE_MAX):
        for focus in (0, 1):
            assert clearances(build(p, el=el, slide=slide, focus=focus), 2, "tube") == []


@pytest.mark.parametrize("el", [70, 75, 80, STOP_HIGH])
def test_tube_clears_the_turntable_edge(p, el):
    for slide in (SLIDE_MIN, 0, SLIDE_MAX):
        placed = build(p, el=el, slide=slide)
        plate = placed["turntable"].shape
        edge = plate.bounding_box()
        for name, part in placed.items():
            if part.group == "tube" and box_gap(part.shape.bounding_box(), edge) < 5:
                assert part.shape.distance_to(plate) >= 5, name


def test_imu_is_far_from_the_elevation_servo(p):
    for slide in (SLIDE_MIN, SLIDE_MAX):
        for el in (STOP_LOW, 0, 40, STOP_HIGH):
            placed = build(p, el=el, slide=slide)
            imu, servo = placed["imu"].shape, placed["elevation servo"].shape
            assert (imu.center() - servo.center()).length >= 150


def test_camera_roll_limits(p):
    """The right-angle eyepiece must point up: say so if it can hit something otherwise."""
    blocked = {}
    for roll in (0, 90, 180, -90):
        for el in (STOP_LOW, 20, 60, STOP_HIGH):
            hits = clearances(build(p, el=el, camera_roll=roll), 2, "tube")
            if hits:
                blocked.setdefault(roll, []).append((el, hits[0][:2]))
    print("camera roll blocked at:", blocked)
    assert 0 not in blocked


def test_overlaps_finds_shared_space():
    box = Box(10, 10, 10)
    placed = {"a": Placed(box, "tube", 1, Vector()),
              "b": Placed(Pos(9, 0, 0) * box, "tube", 1, Vector()),
              "c": Placed(Pos(0, 10, 0) * box, "tube", 1, Vector())}
    assert overlaps(placed, "tube") == [("a", "b", 100.0)]


@pytest.mark.parametrize("slide", [SLIDE_MIN, SLIDE_MAX])
def test_tube_group_parts_do_not_overlap(p, slide):
    assert overlaps(build(p, slide=slide), "tube") == []


def test_focus_knob_clears_the_elevation_gear(p):
    """The gap that is smallest with the tube slid all the way forward."""
    placed = build(p, slide=SLIDE_MAX)
    assert placed["knob"].shape.distance_to(placed["sector"].shape) >= 1.5
