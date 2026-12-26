import pytest
from build123d import Align, Box

import fasteners as f

BLOCK = Box(40, 40, 30, align=(Align.CENTER, Align.CENTER, Align.MAX))


@pytest.mark.parametrize("size, diameter", [("M3", 3.4), ("M4", 4.5), ("M5", 5.5)])
def test_clearance_hole_goes_down_from_the_surface(size, diameter):
    hole = f.clearance_hole(size, 12)
    box = hole.bounding_box()
    assert (box.min.Z, box.max.Z) == pytest.approx((-12, 0), abs=1e-6)
    assert box.size.X == pytest.approx(diameter, abs=1e-6)


@pytest.mark.parametrize("size, flats", [("M3", 5.5), ("M4", 7.0), ("M5", 8.0)])
def test_nut_turns_in_nothing_and_drops_in(size, flats):
    pocket = f.nut_pocket(size, 5)
    # Across the flats: 0.3 mm of play, far less than what lets a nut spin (the corners).
    assert pocket.bounding_box().size.Y == pytest.approx(flats + 0.3, abs=1e-6)
    assert pocket.bounding_box().size.X == pytest.approx((flats + 0.3) / 0.8660254, abs=1e-5)


def test_insert_hole_is_deeper_than_the_insert(p):
    hole = f.insert_hole(p, "M3")
    assert -hole.bounding_box().min.Z == pytest.approx(p.insert_m3_len + 1)
    assert hole.bounding_box().size.X < p.insert_m3_od


def test_servo_opening_and_four_holes(p):
    left = BLOCK - f.servo_cutout(p, 30)
    assert len(left.solids()) == 1
    opening = f.servo_cutout(p, 30)
    assert len(opening.solids()) == 5
    assert opening.bounding_box().size.X == pytest.approx(
        p.servo_hole_pitch_len + p.insert_m3_od - 0.4 + f.FIT_INSERT, abs=1e-3)


@pytest.mark.parametrize("slide", [{"slide_x": f.SERVO_SLIDE}, {"slide_y": f.SERVO_SLIDE}])
def test_servo_inserts_keep_a_wall_to_the_opening(p, slide):
    case, *holes = sorted(f.servo_cutout(p, 5, **slide).solids(), key=lambda b: -b.volume)
    assert len(holes) == 4
    assert min(case.distance_to(hole) for hole in holes) > 1.2


def test_servo_opening_grows_by_the_slide(p):
    fixed, sliding = f.servo_cutout(p, 5), f.servo_cutout(p, 5, slide_y=1)
    grown = sliding.bounding_box().size - fixed.bounding_box().size
    assert (grown.X, grown.Y) == pytest.approx((0, 2), abs=1e-6)


def test_kit_counts_match_the_listing():
    assert f.KIT["M5x40"] == 4 and f.KIT["M4x20"] == 10 and f.KIT["M4 nut"] == 45
