import math

import pytest
from build123d import Cylinder, GeomType, Pos, Rot

import fasteners
import gears as gearsmod
from assembly import build, overlaps
from params import (ARM_Y0, CHEEK_Y0, STOP_HIGH, STOP_LOW, SWITCH_HIGH,
                    SWITCH_LOW, load)
from parts import PARTS, fork, tube_group

ARM_LEFT_POINTS = ((-10, 6), (0, 14), (18, 14), (80, -62), (112, -136), (112, -150),
                   (43.5, -150), (41, -62), (-4, -12), (-10, 6))
NAMES = ("arm_left", "arm_right", "brace", "sector", "bearing_spacer")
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
    """From under the head, outside the arm, through the nut in the cheek, short of the tube."""
    end = ARM_Y0 + p.b685_w + fork.SPACER_T - 30
    assert end <= CHEEK_Y0
    assert end >= p.tube_od / 2 + 1.5


def test_axle_bosses_reach_the_bearings(p):
    """A bearing's worth of each side is pressed against its inner ring only."""
    ring = Rot(90, 0, 0) * (Cylinder(fork.BOSS_R, 0.2) - Cylinder(2.8, 0.2))
    for shape, side in ((fork.sector(p), -1), (tube_group.cradle(p), 1)):
        touching = shape & (Pos(0, side * (ARM_Y0 - 0.1), 0) * ring)
        assert sum(solid.volume for solid in touching.solids()) >= 0.9 * ring.volume
        beyond = shape & (Pos(0, side * (ARM_Y0 + 0.11), 0) * ring)
        assert not beyond


def test_axle_screw_head_turns_freely_in_the_arm(p):
    """It turns with the telescope, half a millimeter off the arm all around."""
    head = Rot(90, 0, 0) * Cylinder(5.5, 4.5)
    for arm, side in ((fork.arm_left(p), 1), (fork.arm_right(p), -1)):
        middle = ARM_Y0 + p.b685_w + fork.SPACER_T - 0.4 + 2.25
        assert not arm & (Pos(0, side * middle, 0) * head)


@pytest.mark.parametrize("stop, inside", [(STOP_LOW, STOP_LOW + 1), (STOP_HIGH, STOP_HIGH - 1)])
def test_stop_peg_touches_only_at_the_limits(p, stop, inside):
    assert gap(build(p, el=stop), "sector", "arm_right") <= 0.1
    assert gap(build(p, el=inside), "sector", "arm_right") >= 0.3
    assert overlaps_volume(build(p, el=stop + math.copysign(1, stop - inside))) > 1


def overlaps_volume(placed):
    common = placed["sector"].shape & placed["arm_right"].shape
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
    for slide in (-fasteners.SERVO_SLIDE, fasteners.SERVO_SLIDE):
        assert (fork.servo_place(p) * Pos(0, slide, 0) * horn).distance_to(fork.arm_right(p)) >= 0.5


def test_servo_inserts_do_not_break_into_the_opening_for_the_case(p):
    """Walk from the shaft to a screw near the arm's outer face; some plastic must be between."""
    arm = fork.arm_right(p)
    x = p.servo_axis_offset - p.servo_hole_pitch_len / 2
    for y in (-p.servo_hole_pitch_width / 2, p.servo_hole_pitch_width / 2):
        spots = [fork.servo_place(p) * Pos(x * i / 100, y, -2) for i in range(100)]
        solid = sum(arm.is_inside(spot.position) for spot in spots) * abs(x) / 100
        assert solid >= 1.2


def test_switches_clear_the_rings_ears(p):
    """They pass each other side by side, so the gap is the same over the whole travel."""
    placed = build(p, el=0, slide=0)
    for ring in ("ring_rear", "cap"):
        assert gap(placed, ring, "switch low") >= 1.2


@pytest.mark.parametrize("el", [STOP_LOW + 1, 20, 55, STOP_HIGH - 1])
def test_sector_turns_freely_beside_the_arm(p, el):
    placed = build(p, el=el)
    assert gap(placed, "sector", "arm_right") >= 0.25
    assert gap(placed, "cradle", "arm_left") >= 0.5
    assert overlaps_volume(placed) == 0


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


def test_servo_ears_leave_room_to_set_the_gears(p):
    """The screws sit still in their inserts; the servo moves as far as its ear holes allow."""
    assert (p.servo_hole_dia - 3) / 2 >= fasteners.SERVO_SLIDE


def test_left_arm_carries_the_mark(p):
    """Recessed into the outside face, clear of the edges and of every hole and slot."""
    letters = fork.mark(p)
    assert len(letters.solids()) >= 3
    box = letters.bounding_box()
    assert box.max.Y == pytest.approx(gearsmod.arm_outside(p))
    assert box.size.Y == pytest.approx(fork.MARK_DEPTH)
    plain = fork._upright(fork.make_face(fork.Polyline(*ARM_LEFT_POINTS)), ARM_Y0,
                          gearsmod.arm_outside(p))
    sides = [face for face in plain.faces() if abs(face.normal_at().Y) < 0.5]
    assert min(letters.distance_to(face) for face in sides) >= 2
    cuts = (fork._axle_cuts(p, 1) + fork._foot_cuts(p, 1) + fork._brace_cuts(p, 1)
            + fork._upright(Pos(25, -32) * fork.SlotCenterToCenter(6, 8, rotation=-60), 0, 100))
    assert letters.distance_to(cuts) >= 2
    assert fork.arm_left(p).volume < plain.volume
