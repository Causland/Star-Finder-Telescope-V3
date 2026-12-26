"""Can the mount be put together: does everything get to its place, and the tools to the screws?"""

import pytest
from build123d import Cylinder, Pos, Vector

import fasteners
import steps
from assembly import box_gap
from details import details
from shapes import UP
from steps import STEPS

# Straight room a tool needs behind a screw's head: radius, length.
SCREWDRIVER = 3.0, 100.0
HEX_KEY = 1.6, 55.0  # long arm of a 2.5 mm key
SOLDERING_IRON = 4.0, 40.0

# Gears drawn without teeth, and boards drawn without holes.
ALLOWED = [{"azimuth_ring", "azimuth pinion"}, {"sector", "elevation pinion"},
           *({f"{board} screw {side}", "imu"} for board in ("accelerometer", "magnetometer")
             for side in ("left", "right"))]

MOVES = (2, 6, 12, 25, 45, 70)  # how far a part is from its place while it is checked


def tool(detail):
    return HEX_KEY if "socket" in detail.item else SCREWDRIVER


def way_in(detail, room=None):
    """What must be empty to bring in a screw and turn it, in the screw's own frame."""
    radius, height = fasteners.HEAD[detail.item[:2]]
    shift = fasteners.WASHER[detail.item[:2]][1] if detail.washer else 0
    width, length = room or tool(detail)
    top = Pos(0, 0, shift + height + 0.05)
    return top * (Cylinder(radius / 2, detail.length, align=UP) + Cylinder(width, length, align=UP))


def shared(a, b):
    if all(box_gap(x.bounding_box(), y.bounding_box()) >= 0
           for x in a.solids() for y in b.solids()):
        return 0
    common = a & b
    return sum(solid.volume for solid in common.solids()) if common else 0


def blocked(p, key):
    """What cannot get to its place in a step, and what is in its way."""
    found = []
    everything = steps.pieces(p, steps.BY_KEY[key].el)
    for there, new in steps.sequence(p, key):
        for piece in new:
            if piece.detail and piece.detail.is_screw:
                place = steps.frames(el=steps.BY_KEY[key].el)[piece.detail.frame]
                paths = [place * piece.detail.place * way_in(piece.detail)]
            else:
                drop = Vector(0, 0, piece.detail.drop if piece.detail else 0)
                paths = [Pos(piece.way * far + drop) * piece.shape for far in MOVES]
            if piece.detail and piece.detail.item.endswith("insert"):
                radius, length = SOLDERING_IRON
                paths.append(piece.shape.location * Cylinder(radius, length, align=UP))
            for other in there:
                if {piece.name, other} in ALLOWED:
                    continue
                worst = max(shared(path, everything[other][0]) for path in paths)
                if worst > 0.5:
                    found.append((piece.name, other, round(worst, 1)))
    return found


@pytest.mark.parametrize("key", [step.key for step in STEPS])
def test_everything_gets_to_its_place(p, key):
    assert blocked(p, key) == []


def test_the_steps_use_every_piece_once(p):
    done = [name for step in STEPS for add in step.adds if not add.what.startswith("@")
            for name in steps.names(p, add.what)]
    assert sorted(done) == sorted(steps.pieces(p))
    assert sorted(steps.built(p, STEPS[-1].key)) == sorted(steps.pieces(p))


# Screws that are turned again on the finished mount, to adjust it.
ADJUSTED = ("azimuth servo screw *", "elevation servo screw *", "center screw", "axle screw *",
            "rail clamp screw *", "friction screw", "collar screw *", "focus servo screw *",
            "focus switch * screw *", "* cap screw *", "front ring screw *")


def test_the_stop_screw_can_be_reached_past_the_left_arm(p):
    """Once the telescope is off, through the hole in the cradle's left side."""
    stop = details(p)["stop pin"]
    radius, length = SCREWDRIVER
    head = fasteners.HEAD["M5"][1]
    driver = stop.place * Pos(0, 0, head + 0.05) * Cylinder(radius, length, align=UP)
    there = steps.built(p, "tray")
    path = steps.frames()["cradle"] * driver
    assert [name for name in there if shared(path, steps.pieces(p)[name][0]) > 0.5] == []


@pytest.mark.parametrize("pattern", ADJUSTED)
def test_adjusting_screws_can_be_reached_on_the_finished_mount(p, pattern):
    """At one elevation at least, which the guide names."""
    stuck = {}
    for name in steps.names(p, pattern):
        detail = details(p)[name]
        for el in (0, 40, 80):
            place = steps.frames(el=el)[detail.frame] * detail.place
            path = place * way_in(detail)
            stuck[name] = [other for other, (shape, _) in steps.pieces(p, el).items()
                           if other != name and shared(path, shape) > 0.5]
            if not stuck[name]:
                break
    assert {name: what for name, what in stuck.items() if what} == {}
