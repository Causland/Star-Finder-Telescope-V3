"""How the mount goes together, in order. The checks and the assembly guide both use this list."""

from collections.abc import Iterator
from dataclasses import dataclass
from fnmatch import fnmatch
from functools import cache

from build123d import Pos, Shape, Vector

from assembly import SLIDING, TELESCOPE, build
from details import Detail, details, frames
from params import Params

FRONT, REAR = (1, 0, 0), (-1, 0, 0)
LEFT, RIGHT = (0, 1, 0), (0, -1, 0)
TOP, BOTTOM = (0, 0, 1), (0, 0, -1)

Direction = tuple[int, int, int]


@dataclass(frozen=True)
class Add:
    """Something that goes on in a step."""
    what: str  # name or pattern of parts and details; "@key" is all that an earlier step built
    side: Direction | None = None  # where it comes from; details know it themselves


@dataclass(frozen=True)
class Step:
    key: str
    title: str
    adds: tuple[Add, ...]  # in the order they go on
    onto: str = ""  # the step whose result this one continues; "" starts something new
    el: float = 0  # elevation of the telescope while the tools are used


def _adds(*items: str | tuple[str, Direction]) -> tuple[Add, ...]:
    return tuple(Add(item) if isinstance(item, str) else Add(*item) for item in items)


STEPS = (
    Step("base", "Base and gear ring", _adds(
        "azimuth_ring", "gear ring insert *", ("base", BOTTOM), "gear ring screw *",
        "center nut")),
    Step("stand", "Base on the stand", _adds(
        ("stand pipe", BOTTOM), "collar nut *", "collar screw *", ("center_post", TOP)),
        onto="base"),
    Step("turntable", "Turntable", _adds(
        "turntable", "tray insert *", ("rollers", BOTTOM), "roller nut *", "roller screw *",
        "center bearing bottom", "center spacer inner", "center bearing top",
        ("azimuth servo", TOP), "azimuth servo nut *", "azimuth servo screw *",
        ("azimuth pinion", BOTTOM))),
    Step("arm left", "Left arm", _adds(
        "arm_left", "axle bearing left inner", "axle bearing spacer left inner",
        "axle bearing left outer")),
    Step("arm right", "Right arm", _adds(
        "arm_right", "friction insert", "axle bearing right inner",
        "axle bearing spacer right inner", "axle bearing right outer",
        ("elevation servo", RIGHT), "elevation servo nut *", "elevation servo screw *",
        ("elevation pinion", LEFT), "friction pad", "friction screw",
        ("switch low", LEFT), ("switch high", LEFT), "limit switch *")),
    Step("cradle", "Cradle and big gear", _adds(
        "cradle", "sector insert *", "axle nut *", "rail clamp nut *", ("sector", RIGHT),
        "sector screw *", "stop pin", "rail clamp screw *")),
    Step("rings", "Lower ring halves", _adds(
        "ring_front", "ring_rear", "switch rail insert *", "* ring nut *", "* cap nut *",
        "focus servo nut *")),
    Step("rail", "Rail and rings on the cradle", _adds(
        ("rail", FRONT), ("@rings", TOP), "front ring screw *", "rear ring screw *"), onto="cradle"),
    Step("fork", "Fork around the cradle", _adds(
        ("axle_spacer", LEFT), ("@arm left", LEFT), ("@arm right", RIGHT),
        "axle bearing spacer * outer", "axle screw *", ("brace", FRONT), "brace nut *",
        "brace screw *"), onto="rail"),
    Step("fork on turntable", "Fork on the turntable", _adds(
        "foot nut *", ("@turntable", BOTTOM), "foot screw *"), onto="fork"),
    Step("on the base", "Turntable on the base", _adds(
        ("@stand", BOTTOM), "center spacer top", "center screw"), onto="fork on turntable", el=80),
    Step("tray", "Electronics tray", _adds(("tray", FRONT), "tray screw *"),
         onto="on the base", el=80),
    Step("imu", "Compass and level sensor", _adds(
        "cap_imu", "accelerometer insert *", "magnetometer insert *", ("imu", TOP),
        "accelerometer screw *", "magnetometer screw *")),
    Step("focus switches", "Focus switches", _adds(
        "switch_rail", ("focus switch rear", RIGHT), ("focus switch front", RIGHT),
        "focus switch * screw *", "focus switch * nut *")),
    Step("telescope", "Telescope in the rings", _adds(
        "* liner lower", ("telescope", TOP), "* liner upper", ("@imu", TOP), ("cap", TOP),
        "* cap screw *"), onto="tray"),
    Step("focus", "Focus servo and switches", _adds(
        ("focus servo", LEFT), "focus servo screw *",
        ("@focus switches", TOP), "switch rail screw *"), onto="telescope"),
    Step("electronics", "Battery, ESP32 and counterweight", _adds(
        ("ballast", TOP), ("battery", LEFT), ("esp32", LEFT)), onto="focus"),
)
BY_KEY = {step.key: step for step in STEPS}


@dataclass(frozen=True)
class Piece:
    """One thing in its place, in the mount frame."""
    name: str
    shape: Shape
    way: Vector  # where it comes from
    detail: Detail | None = None


@cache
def pieces(p: Params, el: float = 0, detail: bool = False) -> dict[str, tuple[Shape, Detail | None]]:
    """Every part and detail, in the mount frame. The telescope is one piece."""
    where = frames(el=el)
    found = {name: (part.shape, None) for name, part in build(p, el=el, detail=detail).items()}
    scope = [found.pop(name)[0] for name in sorted(TELESCOPE)]
    found["telescope"] = (scope[0] + scope[1:], None)
    return found | {name: (where[small.frame] * small.place * small.shape, small)
                    for name, small in details(p).items()}


def frame_of(name: str, p: Params) -> str:
    if name in details(p):
        return details(p)[name].frame
    if name in SLIDING | TELESCOPE | {"telescope", "focus servo", "imu"}:
        return "rail"
    if name in {"cradle", "sector", "axle_spacer"}:
        return "cradle"
    return "fixed" if name in {"base", "center_post", "azimuth_ring", "stand pipe"} else "turntable"


def names(p: Params, pattern: str) -> list[str]:
    """What an `Add` stands for."""
    if pattern.startswith("@"):
        return built(p, pattern[1:])
    found = [name for name in pieces(p) if fnmatch(name, pattern)]
    if not found:
        raise KeyError(pattern)
    return found


def built(p: Params, key: str) -> list[str]:
    """Everything that is together after a step."""
    step = BY_KEY[key]
    before = built(p, step.onto) if step.onto else []
    return before + [name for add in step.adds for name in names(p, add.what)]


def sequence(p: Params, key: str, detail: bool = False) -> Iterator[tuple[list[str], list[Piece]]]:
    """What is there already, and what goes on next, for each `Add` of a step."""
    step = BY_KEY[key]
    there = built(p, step.onto) if step.onto else []
    for add in step.adds:
        new = []
        for name in names(p, add.what):
            shape, small = pieces(p, step.el, detail)[name]
            loose = small if add.side is None else None  # not when it moves with other parts
            new.append(Piece(name, shape, _way(p, name, add, step.el), loose))
        yield there, new
        there = there + [piece.name for piece in new]


def _way(p: Params, name: str, add: Add, el: float) -> Vector:
    place = frames(el=el)[frame_of(name, p)]
    way = Vector(add.side or (0, 0, 1))
    if add.side is None and name in details(p):
        detail = details(p)[name]
        place, way = place * detail.place, detail.way
    return (place * Pos(way)).position - place.position
