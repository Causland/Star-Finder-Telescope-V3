import math

import pytest
from build123d import Plane, Pos, Rectangle, Rot, section

import gears
from params import EL_CONTACT


pytestmark = pytest.mark.xdist_group("gears")  # one worker builds the gears once

MIDDLE = Plane.XY.offset(gears.WIDTH / 2)


@pytest.fixture(scope="module")
def flat(p):
    """Cross-sections through the middle of the gears. They are straight, so one is enough."""
    return {"pinion": section(gears.pinion(p), section_by=MIDDLE),
            "elevation": section(gears.wheel(p), section_by=MIDDLE),
            "azimuth": section(gears.ring_teeth(p), section_by=MIDDLE)}


@pytest.mark.parametrize("phase", [0, 0.25, 0.5, 0.75])
@pytest.mark.parametrize("axis, distance", [("azimuth", gears.C_AZ), ("elevation", gears.C_EL)])
def test_teeth_mesh_with_a_little_play(flat, axis, distance, phase):
    contact, turn = 25, phase * 360 / gears.WHEEL_TEETH
    angle = gears.pinion_angle(contact, turn, internal=axis == "azimuth")
    towards = Rot(0, 0, contact)
    near = towards * Pos(gears.WHEEL_R, 0, gears.WIDTH / 2) * Rectangle(20, 36)
    wheel = (Rot(0, 0, turn) * flat[axis]) & near
    pinion = towards * Pos(distance, 0, 0) * Rot(0, 0, angle - contact) * flat["pinion"]
    assert (pinion & wheel) is None or (pinion & wheel).area < 1e-3
    assert 0.03 < pinion.distance_to(wheel) < 0.2


def test_ratio_is_six_to_one():
    assert gears.WHEEL_TEETH / gears.PINION_TEETH == 6


def test_horn_screws_stay_inside_the_pinion(p):
    pinion = gears.pinion(p)
    assert len(pinion.solids()) == 1
    # The screw head recesses stay in the toothed part, inside the bottom of the teeth; only the
    # screws' holes pass through the collar.
    head, hole = p.servo_horn_screw_circle / 2 + 1.9, p.servo_horn_screw_circle / 2 + 1.2
    assert head < 1.5 * 15 / 2 - 1.2 * 1.5
    assert hole < gears.COLLAR_R


def test_simple_gears_enclose_the_real_ones(p):
    for build in (gears.pinion, gears.wheel):
        real, simple = build(p).bounding_box().size, build(p, detail=False).bounding_box().size
        assert simple.X >= real.X - 1e-3
        assert simple.X - real.X < 0.5


def test_sector_teeth_cover_the_travel(p):
    """Two teeth or more stay past the contact point at both hard stops."""
    sector = gears.sector_teeth(p)
    pitch = 2 * math.pi * 67.5 / 90
    for elevation in (-10, 85):
        for extra in (-2 * pitch, 0, 2 * pitch):
            direction = math.radians(EL_CONTACT - elevation) + extra / 67.5
            root = Pos(65 * math.cos(direction), -44, 65 * math.sin(direction))
            assert sector.is_inside(root.position)
