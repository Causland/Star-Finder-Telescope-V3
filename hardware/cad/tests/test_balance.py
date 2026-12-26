from functools import cache
from math import cos, radians

import pytest

from assembly import balancing_slide, build, center_of_mass
from params import AXLE_Z, ROLLER_R, SETBACK, SLIDE_MAX, SLIDE_MIN, load

ROTATING = ("tube", "turntable")


@pytest.fixture(scope="module")
def slide(p):
    return balancing_slide(p)


def test_tube_balances_within_the_slide(p, slide):
    print(f"balances at slide {slide:.1f}")
    assert SLIDE_MIN <= slide <= SLIDE_MAX
    tube = center_of_mass(build(p, slide=slide), ("tube",))
    assert tube.X == pytest.approx(-SETBACK, abs=0.01)
    # A tube much heavier on top or below would turn by itself when it is tilted.
    print(f"center of mass {tube.Z - AXLE_Z:+.1f} from the axle's height")
    assert abs(tube.Z - AXLE_Z) <= 10


@cache
def weighing(mass_tube):
    return load(mass_tube=mass_tube)


@pytest.mark.parametrize("el", [-5, 40, 80])
@pytest.mark.parametrize("mass_tube", [500, 700, 1200])
def test_turntable_weight_stays_inside_the_rollers(mass_tube, el):
    """With the ballast, at least 5 mm inside the straight line between two neighboring rollers,
    for a light, a likely and a heavy telescope."""
    p = weighing(mass_tube)
    x = center_of_mass(build(p, el=el, slide=balancing_slide(p)), ROTATING).X
    print(f"center of mass at x = {x:.1f}")
    assert abs(x) <= ROLLER_R * cos(radians(22.5)) - 5
