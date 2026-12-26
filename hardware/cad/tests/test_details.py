"""Screws, nuts, inserts and bearings: do they fit, reach and hold?"""

from collections import Counter
from itertools import combinations

import pytest
from build123d import Cylinder, Pos, Rot

import details as d
import export
import fasteners
from assembly import SLIDING, TELESCOPE, box_gap, build
from params import SLIDE_MAX, SLIDE_MIN, STOP_HIGH, STOP_LOW
from parts import PARTS

THREADED = [  # these cut their own thread in the plastic
    ("stop pin", "sector"), *((f"limit switch {name} screw {end}", "arm_right")
                              for name in ("low", "high") for end in "ab")]
# Boxes standing in for boards that the screws go through.
ALLOWED = {frozenset(pair) for pair in THREADED} | {
    frozenset((f"{board} screw {side}", "imu"))
    for board in ("accelerometer", "magnetometer") for side in ("left", "right")}


def frame_of(name, group):
    """The frame a part of the assembly moves with."""
    if group != "tube":
        return group
    on_rail = SLIDING | TELESCOPE | {"focus servo", "imu"}
    return "rail" if name in on_rail else "cradle"


def everything(p, **pose):
    """Name to frame and shape, of the whole mount with its details."""
    where = d.frames(**pose)
    placed = {name: (frame_of(name, part.group), part.shape)
              for name, part in build(p, **pose).items() if name != "stop pin"}
    return placed | {name: (detail.frame, where[detail.frame] * detail.place * detail.shape)
                     for name, detail in d.details(p).items()}


def boxes(shape):
    return [solid.bounding_box() for solid in shape.solids()]


def near(a, b, limit):
    return any(box_gap(x, y) < limit for x in a for y in b)


@pytest.mark.parametrize("slide", [SLIDE_MIN, 0, SLIDE_MAX])
def test_details_do_not_run_into_anything(p, slide):
    items = everything(p, slide=slide)
    box = {name: boxes(shape) for name, (_, shape) in items.items()}
    hits = []
    for a, b in combinations(items, 2):
        if not {a, b} & d.details(p).keys() or frozenset((a, b)) in ALLOWED:
            continue
        if slide and items[a][0] == items[b][0]:
            continue  # the same at every slide
        if near(box[a], box[b], 0):
            common = items[a][1] & items[b][1]
            volume = sum(solid.volume for solid in common.solids()) if common else 0
            if volume > 0.05:
                hits.append((a, b, round(volume, 2)))
    assert hits == []


def close_pairs(p, moving, limit, **pose):
    items = everything(p, **pose)
    box = {name: boxes(shape) for name, (_, shape) in items.items()}
    found = []
    for a, (frame_a, shape_a) in items.items():
        for b, (frame_b, shape_b) in items.items():
            if frame_a not in moving or frame_b in moving or not {a, b} & d.details(p).keys():
                continue
            if any(name.startswith(("axle", "stop pin", "friction", "center", "arm", "turntable"))
                   for name in (a, b)) and {a, b} & TURNS_INSIDE:
                continue
            if near(box[a], box[b], limit) and (gap := shape_a.distance_to(shape_b)) < limit:
                found.append((a, b, round(gap, 2)))
    return found


# Turning joints, where parts touch or nearly touch on purpose.
TURNS_INSIDE = {
    "stop pin", "friction pad", "axle_spacer", "center spacer inner", "center spacer top",
    "center screw", "center_post",
    *(f"axle {what} {side}{end}" for side in ("left", "right")
      for what, end in (("bearing", " inner"), ("bearing", " outer"), ("bearing spacer", " inner"),
                        ("bearing spacer", " outer"), ("screw", "")))}


@pytest.mark.parametrize("el", [STOP_LOW, 0, 10, 25, 40, 55, 70, STOP_HIGH])
def test_details_stay_clear_over_the_elevation_travel(p, el):
    for slide in (SLIDE_MIN, SLIDE_MAX):
        assert close_pairs(p, ("rail", "cradle"), 0.5, el=el, slide=slide) == []


@pytest.mark.parametrize("az", range(0, 60, 12))
def test_details_stay_clear_when_the_turntable_turns(p, az):
    """The gear ring's six screws repeat every 60 degrees."""
    assert close_pairs(p, ("fixed",), 0.5, az=az) == []


def test_only_inner_rings_of_bearings_are_clamped(p):
    """What turns inside a bearing must not rub on its outer ring."""
    items = everything(p)
    for name, detail in d.details(p).items():
        if detail.item != "685":
            continue
        ring = detail.place * (Cylinder(p.b685_od / 2, p.b685_w + 0.4)
                               - Cylinder(4.6, p.b685_w + 0.4))
        for other, (frame, shape) in items.items():
            if frame != detail.frame and other != name:
                at = d.frames()[detail.frame] * ring
                if near(boxes(at), boxes(shape), 0):
                    assert not (at & shape), (name, other)


def along(screw, other):
    """Where another detail's origin is on a screw's axis, or None if it is not near the screw."""
    spot = (screw.place.inverse() * other.place).position
    beside = abs(spot.X) + abs(spot.Y) > 0.02
    return None if beside or not -screw.length - 8 < spot.Z < 8 else spot.Z


def test_screws_go_all_the_way_through_their_nuts(p):
    found = d.details(p)
    nuts = {name for name, detail in found.items() if detail.item.endswith("nut")}
    inserts = {name for name, detail in found.items() if detail.item.endswith("insert")}
    held = set()
    for name, detail in found.items():
        if not detail.is_screw:
            continue
        lift = fasteners.WASHER[detail.item[:2]][1] if detail.washer else 0
        end = lift - detail.length
        for other in nuts | inserts:
            if found[other].frame != detail.frame or (z := along(detail, found[other])) is None:
                continue
            held.add(other)
            facing = (detail.place.inverse() * found[other].place).z_axis.direction.Z
            if other in nuts:
                far = min(z, z + facing * fasteners.NUT_HEIGHT[found[other].item[:2]])
                assert end <= far + 0.01, (name, other)
            elif not name.startswith("friction"):  # that one only pushes
                assert facing > 0 and z - end >= 4, (name, other)
    assert held == nuts | inserts


def test_details_are_the_hardware_list(p):
    """What is drawn, what the parts ask for and what is counted against the kits agree."""
    drawn = Counter(detail.item for detail in d.details(p).values())
    drawn += Counter(detail.washer for detail in d.details(p).values() if detail.washer)
    listed = export.hardware_totals(PARTS)
    assert listed.pop("624") == 8  # drawn as one shape, "rollers"
    assert {name: count for name, count in drawn.items() if name in fasteners.KIT | fasteners.TO_BUY
            } == listed
    copies = {part.name: part.quantity for part in PARTS}
    assert all(copies[name] == count for name, count in drawn.items() if name in copies)
