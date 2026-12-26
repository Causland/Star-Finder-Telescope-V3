from functools import cache
from math import cos, hypot, radians, sin

import pytest

from assembly import balancing_slide, build, center_of_mass
from params import AXLE_Z, ROLLER_ANGLES, ROLLER_R, SETBACK, SLIDE_MAX, SLIDE_MIN, load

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
@pytest.mark.parametrize("mass_tube, margin", [(500, 5), (700, 5), (1200, -5)])
def test_turntable_weight_stays_inside_the_rollers(mass_tube, margin, el):
    """Inside the lines between neighboring rollers, for a light and a likely telescope.

    A heavy one may reach a little past them: the center screw holds the turntable down.
    """
    p = weighing(mass_tube)
    center = center_of_mass(build(p, el=el, slide=balancing_slide(p)), ROTATING)
    spots = [(ROLLER_R * cos(radians(a)), ROLLER_R * sin(radians(a))) for a in ROLLER_ANGLES]
    inside = min(((x1 - x0) * (center.Y - y0) - (y1 - y0) * (center.X - x0))
                 / hypot(x1 - x0, y1 - y0)
                 for (x0, y0), (x1, y1) in zip(spots, spots[1:] + spots[:1]))
    print(f"center of mass at x = {center.X:.1f}, {inside:.1f} inside the rollers")
    assert inside >= margin
