from collections import Counter

import pytest
from build123d import GeomType

import fasteners
from params import FIT_SLIDE
from parts import coupons, tube_group, turntable


def hole_diameters(shape):
    """How many round holes of each diameter, rounded to 0.01 mm."""
    faces = shape.faces().filter_by(GeomType.CYLINDER)
    return Counter(round(2 * face.radius, 2) for face in faces)


def test_bearing_pockets_step_by_a_tenth(p):
    found = hole_diameters(coupons.holes(p))
    for od in (11.0, 13.0):
        for fit in (0.0, 0.1, 0.2):
            assert found[round(od + fit, 2)] == 1


def test_insert_holes_step_around_the_chosen_fit(p):
    found = hole_diameters(coupons.holes(p))
    nominal = p.insert_m3_od - 0.4 + fasteners.FIT_INSERT
    for fit in (-0.2, 0.0, 0.2):
        assert found[round(nominal + fit, 2)] == 1


def test_hole_sample_tries_only_what_the_mount_uses(p):
    """Two bearings, one insert, three nuts: nothing that has to be measured in vain."""
    found = hole_diameters(coupons.holes(p))
    big = {size: count for size, count in found.items() if size > 2}  # without the dots
    clear = {fasteners.CLEARANCE[size] for size in ("M4", "M5", "M6")}
    assert len(big) == 3 * 3 + 3 and clear <= big.keys()


def test_ring_slides_onto_the_bare_tube(p):
    assert hole_diameters(coupons.ring(p))[round(p.tube_od + FIT_SLIDE, 2)] >= 1
    assert coupons.ring(p).bounding_box().size.Z == pytest.approx(10)


def test_ring_foot_reaches_the_rail(p):
    assert tube_group.ring_profile(p).bounding_box().min.Y == pytest.approx(-34)


def test_collar_slips_over_the_pipe_and_can_close(p):
    profile = turntable.collar_profile(p)
    assert hole_diameters(coupons.collar(p))[round(p.pipe_od + 0.3, 2)] >= 1
    # Cut open on one side: a ring without a gap could not be tightened.
    assert len(profile.faces()) == 1 and not profile.face().inner_wires()


def test_gear_sample_has_the_real_spacing(p):
    pin = coupons.gears_sample(p).faces().filter_by(GeomType.CYLINDER)
    assert any(face.radius == pytest.approx(3.4) and
               face.axis_of_rotation.position.X == pytest.approx(78.95) for face in pin)
