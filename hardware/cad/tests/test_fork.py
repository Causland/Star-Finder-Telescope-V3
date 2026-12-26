import math

import pytest
from build123d import Cylinder, GeomType, Pos, Rot

import fasteners as f
import gears
from assembly import build, overlaps
from params import (ARM_Y0, CHEEK_Y0, STOP_HIGH, STOP_LOW, SWITCH_HIGH,
                    SWITCH_LOW, load)
from parts import PARTS, fork
from parts.tube_group import HEAD_DEPTH

NAMES = ("arm_left", "arm_right", "brace", "sector", "axle_spacer", "bearing_spacer",
         "friction_pad")
BUILD = {part.name: part.build for part in PARTS}


def gap(placed, a, b):
    return placed[a].shape.distance_to(placed[b].shape)


@pytest.mark.parametrize("change", [-1, 1])
@pytest.mark.parametrize("name", NAMES)
def test_builds_off_nominal(name, change):
    p = load(servo_len=40.5 + change, servo_width=20.8 + change / 2,
             servo_flange_to_horn=17 + change)
    shape = BUILD[name](p)
    assert shape.is_valid and len(shape.solids()) == 1


def test_axle_stack_fits_the_screw(p):
    """From under the screw's head, inside the cheek, to the outside of the nut."""
    seat = CHEEK_Y0 + HEAD_DEPTH
    nut_end = ARM_Y0 + fork.BEARING_STACK + f.WASHER["M5"][1] + f.NUT_HEIGHT["M5"]
    assert nut_end - seat + 1 <= 40


@pytest.mark.parametrize("name", ["sector", "axle_spacer"])
def test_axle_boss_reaches_the_bearing(p, name):
    assert max(abs(BUILD[name](p).bounding_box().min.Y),
               abs(BUILD[name](p).bounding_box().max.Y)) == pytest.approx(ARM_Y0)


@pytest.mark.parametrize("stop, inside", [(STOP_LOW, STOP_LOW + 1), (STOP_HIGH, STOP_HIGH - 1)])
def test_stop_pin_touches_only_at_the_limits(p, stop, inside):
    assert gap(build(p, el=stop), "stop pin", "arm_right") <= 0.1
    assert gap(build(p, el=inside), "stop pin", "arm_right") >= 0.3
    assert overlaps_volume(build(p, el=stop + math.copysign(1, stop - inside))) > 1


def overlaps_volume(placed):
    common = placed["stop pin"].shape & placed["arm_right"].shape
    return sum(solid.volume for solid in common.solids()) if common else 0


@pytest.mark.parametrize("name, el, inside", [
    ("switch low", SWITCH_LOW, 0), ("switch high", SWITCH_HIGH, 75)])
def test_switches_trip_before_the_stops(p, name, el, inside):
    """The switch clicks when the sector is this far from its body."""
    clicks = p.switch_trip - p.switch_hole_from_top
    per_half_degree = math.radians(0.5) * (fork.SWITCH_R + p.switch_len / 2)
    assert gap(build(p, el=el), "sector", name) == pytest.approx(clicks, abs=per_half_degree)
    assert gap(build(p, el=inside), "sector", name) > clicks + 1
    stop = STOP_LOW if el < 0 else STOP_HIGH
    assert gap(build(p, el=stop), "sector", name) >= 2  # the lever is never crushed


def test_servo_horn_passes_through_the_arm(p):
    horn = Pos(0, 0, 5) * Cylinder(p.servo_horn_od / 2, 60)
    for slide in (-1, 1):  # both ends of the servo's slots
        assert (fork.servo_place(p) * Pos(0, slide, 0) * horn).distance_to(fork.arm_right(p)) >= 0.5


def test_servo_nuts_do_not_break_into_the_horn_opening(p):
    """Walk from the shaft to a screw near the arm's inner face; some plastic must be between."""
    arm = fork.arm_right(p)
    depth = gears.arm_outside(p) - ARM_Y0
    x = p.servo_axis_offset - p.servo_hole_pitch_len / 2
    for y in (-p.servo_hole_pitch_width / 2, p.servo_hole_pitch_width / 2):
        spots = [fork.servo_place(p) * Pos(x * i / 100, y, 1.5 - depth) for i in range(100)]
        solid = sum(arm.is_inside(spot.position) for spot in spots) * abs(x) / 100
        assert solid >= 0.6


def test_switches_clear_the_rings_ears(p):
    """They pass each other side by side, so the gap is the same over the whole travel."""
    placed = build(p, el=0, slide=0)
    for ring in ("ring_rear", "cap"):
        assert gap(placed, ring, "switch low") >= 1.2


@pytest.mark.parametrize("el", [STOP_LOW + 0.5, 20, 55, STOP_HIGH - 0.5])
def test_sector_turns_freely_beside_the_arm(p, el):
    placed = build(p, el=el)
    assert gap(placed, "sector", "arm_right") >= 0.5
    assert gap(placed, "axle_spacer", "arm_left") >= 0.5
    assert overlaps_volume(placed) == 0


def test_friction_pad_always_faces_the_sector(p):
    """The pad's whole face lies on the sector at both ends of the travel."""
    x, z = fork.pad_spot()
    for el in (STOP_LOW, STOP_HIGH):
        face = Pos(x, gears.SECTOR_Y - gears.WIDTH + 0.5, z) * Rot(90, 0, 0) * Cylinder(
            fork.PAD_R, 0.5)
        sector = Rot(0, -el, 0) * fork.sector(p)
        common = face & sector
        assert sum(solid.volume for solid in common.solids()) >= 0.9 * face.volume


def test_both_arms_stand_on_the_same_level(p):
    for arm in (fork.arm_left(p), fork.arm_right(p)):
        foot = arm.faces().filter_by(GeomType.PLANE).sort_by(lambda face: face.center().Z)[0]
        assert foot.center().Z == pytest.approx(-150) and foot.area > 500


def test_fork_parts_do_not_overlap(p):
    names = {"arm_left", "arm_right", "brace", "elevation servo", "elevation pinion",
             "azimuth servo", "switch low", "switch high"}
    placed = {name: part for name, part in build(p).items() if name in names}
    assert set(placed) == names
    assert overlaps(placed, "turntable") == []
