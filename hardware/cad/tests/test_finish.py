from math import pi

import pytest
from build123d import Box, GeomType, Location, Pos, Rectangle, Vector

import finish
from shapes import UP


def test_bed_edges_are_chamfered_and_others_filleted():
    block = Box(20, 20, 20, align=UP)
    soft = finish.soften(block, (0, 0, 0), size=1)
    bottom = [face for face in soft.faces() if face.geom_type == GeomType.PLANE
              and abs(face.center().Z) < 1e-6]
    top = [face for face in soft.faces() if face.geom_type == GeomType.PLANE
           and abs(face.center().Z - 20) < 1e-6]
    # Both end about 1 mm in from the sides.
    assert bottom[0].area == pytest.approx(18.4 * 18.4, abs=1)
    assert top[0].area == pytest.approx(18 * 18, abs=1)
    # Chamfers along the bottom are flat and at 45 degrees, fillets elsewhere are round.
    slopes = [face for face in soft.faces() if face.geom_type == GeomType.PLANE
              and abs(abs(face.normal_at().Z) - 2 ** -0.5) < 1e-3]
    assert len(slopes) == 4
    assert soft.volume < block.volume


def test_bed_follows_the_print_rotation():
    """Printed on its side, the face at -y is on the bed."""
    block = Box(20, 20, 20)
    soft = finish.soften(block, (-90, 0, 0), size=1)
    slopes = [face for face in soft.faces() if face.geom_type == GeomType.PLANE
              and abs(abs(face.normal_at().Y) - 2 ** -0.5) < 1e-3]
    assert len(slopes) == 4
    assert all(face.center().Y > 0 for face in slopes)


def test_corners_are_rounded():
    square = Rectangle(20, 20)
    assert finish.round_corners(square, 3).area == pytest.approx(400 - 4 * (4 - pi) * 9 / 4)


def test_engraving_removes_its_depth():
    block = Box(60, 40, 10, align=UP)
    cut = block - finish.engraving("SFT", Location((0, 0, 10)), height=15, depth=0.8)
    assert 0 < block.volume - cut.volume
    assert cut.bounding_box().min.Z == pytest.approx(0)
    floors = [face.center().Z for face in cut.faces() if face.geom_type == GeomType.PLANE
              and face.normal_at().Z > 0.99 and face.center().Z < 10 - 1e-6]
    assert floors and all(z == pytest.approx(10 - 0.8, abs=1e-3) for z in floors)


def test_mark_font_is_in_the_repo():
    assert finish.MARK_FONT.is_file()


def test_inside_corners_stay_sharp():
    """A fillet in an inside corner would add material where something else may go."""
    step = Box(20, 20, 10, align=UP) + Pos(5, 0, 10) * Box(10, 20, 10, align=UP)
    soft = finish.soften(step, (0, 0, 0), size=1)
    assert soft.is_inside(Vector(-0.05, 0, 10.05)) is False
    assert soft.volume < step.volume


def test_inside_outline_corners_stay_sharp():
    ell = Rectangle(20, 10) + Pos(-5, 10) * Rectangle(10, 10)
    rounded = finish.round_corners(ell, 2)
    assert rounded.area == pytest.approx(ell.area - 5 * (4 - pi) * 4 / 4)
