"""Every part prints without supports."""

import pytest
from build123d import Box, Cone, Cylinder, Pos, Rot

from parts import PARTS
from printing import unsupported
from shapes import DOWN, UP

LONGEST_BRIDGE = 26.0  # mm, narrow ones; PETG sags a little on these
LONGEST_OVERHANG = 1.5  # mm, two or three strands past the edge
LARGEST_PATCH = 150.0  # mm2; a wide bridge sags more than a narrow one

TABLE = Pos(0, 0, 10) * Box(40, 10, 2, align=UP)


def test_finds_an_overhang():
    [found] = unsupported(TABLE + Box(20, 10, 10, align=UP) - Pos(15, 0) * Box(10, 20, 30))
    assert found.overhang == pytest.approx(10, abs=0.3)
    assert found.spot == pytest.approx((-15, 0, 10), abs=0.3)


def test_finds_a_bridge():
    [found] = unsupported(TABLE + [Pos(x, 0) * Box(10, 10, 10, align=UP) for x in (-15, 15)])
    assert found.bridge == pytest.approx(20, abs=0.4)
    assert found.overhang == 0


def test_a_hole_in_a_bridge_leaves_its_strands_hanging():
    """The seat of a screw head that faces the bed."""
    block = Box(30, 30, 10, align=UP) - Cylinder(6, 6, align=UP) - Cylinder(3, 30)
    [found] = unsupported(block)
    assert found.overhang == pytest.approx(3, abs=0.3)


def test_finds_what_starts_in_mid_air():
    found = unsupported(TABLE + Pos(15, 0) * Box(10, 10, 10, align=UP)
                        + Pos(-15, 0, 5) * Box(4, 4, 5, align=UP))
    assert [patch.floating for patch in found] == [True, False]


def test_slope_of_45_degrees_needs_nothing():
    assert unsupported(Cone(5, 25, 20, align=DOWN)) == []


@pytest.mark.parametrize("part", PARTS, ids=lambda part: part.name)
def test_part_prints_without_supports(part, p):
    found = unsupported(Rot(*part.print_rotation) * part.build(p))
    assert [patch for patch in found if patch.floating or patch.bridge > LONGEST_BRIDGE
            or patch.overhang > LONGEST_OVERHANG or patch.area > LARGEST_PATCH] == []
