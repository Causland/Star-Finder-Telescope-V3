"""The whole mount, put together at a given azimuth and elevation."""

from dataclasses import dataclass
from functools import cache
from itertools import combinations, product
from typing import Literal

from build123d import BoundBox, Box, Cylinder, Location, Pos, Rot, Shape, Vector

import gears
import vendor
from params import (AXLE_Z, CHEEK_Y0, EL_CONTACT, IMU_TOP, IMU_X, PLATE_TOP, SETBACK, Params,
                    tube_ends)
from parts import fork, tube_group, turntable
from shapes import DOWN, at, span

Group = Literal["tube", "turntable", "fixed"]

PETG = 1.27e-3 * 0.5  # g/mm^3, printed about half full

# Pairs that touch on purpose.
ALLOWED = {
    frozenset(pair) for pair in [
        ("sector", "elevation pinion"), ("azimuth_ring", "azimuth pinion"),
        ("azimuth_ring", "rollers"),
        # Closer than the usual gap by design; tests/test_fork.py checks them.
        ("sector", "arm_right"), ("stop pin", "arm_right"), ("axle_spacer", "arm_left"),
        ("ring_rear", "switch low"), ("cap", "switch low"),
        # The pin is a screw through these.
        ("stop pin", "sector"),
    ]
}


@dataclass(frozen=True)
class Placed:
    shape: Shape
    group: Group
    mass: float  # grams
    center: Vector  # center of mass


# Stand-ins for parts that are not designed yet, in the frame the part will use.
def _rough(p: Params) -> dict[str, tuple[Group, Shape]]:
    return {
        "tray": ("turntable", span((-5, 21), (-34, 34), (PLATE_TOP, 60))
                 + span((21, 72), (-54, 54), (PLATE_TOP, 60))),
    }


# Pieces of the telescope, which is one solid thing.
TELESCOPE = {"tube", "front", "focuser", "knob", "drawtube", "eyepiece", "camera"}

# Parts that slide along the rail together with the tube.
SLIDING = {"ring_front", "ring_rear", "cap_imu", "cap", "switch_rail", "rail"}


_built: dict[tuple, dict[str, tuple[Group, Shape]]] = {}


def _parts(p: Params) -> dict[str, tuple[Group, Shape]]:
    """The printed parts, built once for each set of sizes; weights do not change them."""
    key = p.sizes()
    if key not in _built:
        _built[key] = _build_parts(p)
    return _built[key]


def _build_parts(p: Params) -> dict[str, tuple[Group, Shape]]:
    tube = {name: ("tube", getattr(tube_group, name)(p)) for name in (*sorted(SLIDING), "cradle")}
    tube["axle_spacer"] = ("tube", fork.axle_spacer(p))
    axle = Pos(-SETBACK, 0, AXLE_Z)
    turning = {name: ("turntable", axle * shape) for name, shape in fork.switches(p).items()}
    for name in ("arm_left", "arm_right", "brace"):
        turning[name] = ("turntable", axle * getattr(fork, name)(p))
    turning |= {"turntable": ("turntable", turntable.turntable(p)),
                "rollers": ("turntable", turntable.rollers(p))}
    fixed = {"base": ("fixed", turntable.base(p)),
             "center_post": ("fixed", turntable.center_post(p))}
    return tube | turning | fixed | _rough(p)


_ring = cache(turntable.azimuth_ring)
_servo = cache(vendor.servo)
_telescope = cache(vendor.telescope)


def pinion_spot(contact: float, distance: float, wheel_angle: float, internal: bool) -> Location:
    """Where a pinion sits next to its wheel, in the wheel's own frame, teeth lined up."""
    angle = gears.pinion_angle(contact, wheel_angle, internal)
    return Rot(0, 0, contact) * Pos(distance, 0, 0) * Rot(0, 0, angle - contact)


def build(p: Params, az: float = 0, el: float = 0, slide: float = 0, focus: float = 0.5,
          camera_roll: float = 0, detail: bool = False) -> dict[str, Placed]:
    """Every part in the mount frame.

    `slide` moves the tube forward along the rail; `detail` draws real gear teeth.
    """
    tilt = Pos(-SETBACK, 0, AXLE_Z) * Rot(0, -el, 0)
    along_rail = tilt * Pos(slide, 0, 0)
    turn = Rot(0, 0, az)
    placed: dict[str, Placed] = {}

    def add(name: str, group: Group, shape: Shape, mass: float,
            center: Vector | None = None) -> None:
        where = Pos(0, 0, 0) if group == "fixed" else turn
        center = shape.center() if center is None else center
        placed[name] = Placed(where * shape, group, mass, (where * Pos(center)).position)

    for name, (group, shape) in _parts(p).items():
        where = {"tube": along_rail if name in SLIDING else tilt}.get(group, Pos(0, 0, 0))
        add(name, group, where * shape, shape.volume * PETG)

    # The telescope's weight acts where it balances; the camera's at the end of the eyepiece.
    rear, _ = tube_ends(p)
    balance = (along_rail * Pos(rear + p.tube_balance, 0, 0)).position
    for name, shape in _telescope(p, focus, camera_roll).items():
        shape = along_rail * shape
        add(name, "tube", shape, p.mass_tube if name == "tube" else 0,
            balance if name == "tube" else None)
    camera = Pos(rear - p.rear_len + 23, 0, 0) * Rot(camera_roll, 0, 0) * Pos(0, 0, p.camera_height - 10)
    camera = along_rail * camera * Box(20, 20, 20)
    add("camera", "tube", camera, p.mass_camera)

    knob = Pos(rear - p.knob_behind_tube, p.focus_horn_side, -p.knob_below_axis)
    # Horn toward the tube, case toward the rear.
    add("focus servo", "tube", along_rail * knob * Rot(90, 0, 0) * Rot(0, 0, 180) * _servo(p),
        p.mass_servo)
    add("imu", "tube", along_rail * span((IMU_X - 12, IMU_X + 12), (-22, 22), (IMU_TOP, IMU_TOP + 6)),
        10)

    sector = fork.sector(p, detail)
    add("sector", "tube", tilt * sector, sector.volume * PETG)
    x, z = fork.polar(*tube_group.STOP_PIN)
    pin = at(x, -CHEEK_Y0 - tube_group.HEAD_DEPTH, z, "+y") * Cylinder(fork.PIN_R, 20, align=DOWN)
    add("stop pin", "tube", tilt * pin, 3)
    # The elevation wheel lies in the x-z plane with its z axis toward -y.
    wheel = Pos(-SETBACK, gears.SECTOR_Y, AXLE_Z) * Rot(90, 0, 0)
    spot = pinion_spot(EL_CONTACT, gears.C_EL, el, internal=False)
    pinion = gears.pinion(p, detail)
    add("elevation pinion", "turntable", wheel * spot * pinion, pinion.volume * PETG)
    elevation = (wheel * Rot(0, 0, EL_CONTACT) * Pos(gears.C_EL, 0, gears.WIDTH + gears.COLLAR)
                 * Rot(180, 0, 0) * Rot(0, 0, 90))
    add("elevation servo", "turntable", elevation * _servo(p), p.mass_servo)

    bottom = gears.ring_z0(p)
    add("azimuth_ring", "fixed", _ring(p, detail), 0)
    spot = pinion_spot(180, gears.C_AZ, -az, internal=True)
    add("azimuth pinion", "turntable", Pos(0, 0, bottom) * spot * pinion, pinion.volume * PETG)
    # Upside down: the case stands above the turntable and reaches toward the center.
    add("azimuth servo", "turntable",
        Pos(-gears.C_AZ, 0, PLATE_TOP - p.servo_flange_to_horn) * Rot(180, 0, 0) * _servo(p), p.mass_servo)

    add("esp32", "turntable", Pos(6, 0, PLATE_TOP + 4) * Rot(0, 0, 90) * vendor.esp32(p), p.mass_esp32)
    add("battery", "turntable", Pos(45, 0, PLATE_TOP + 4) * vendor.battery(p), p.mass_battery)
    add("stand pipe", "fixed", Pos(0, 0, turntable.pipe_stop(p)) * vendor.stand_pipe(p), 0)
    return placed


def clearances(placed: dict[str, Placed], limit: float, moving: Group
               ) -> list[tuple[str, str, float]]:
    """Pairs of a part in the `moving` group and one outside it, closer than `limit`.

    Moving "tube" checks the elevation axis; moving against "fixed" checks the azimuth axis.
    """
    # One box per solid: the rollers form a ring with a lot of empty space inside.
    boxes = {name: [solid.bounding_box() for solid in part.shape.solids()]
             for name, part in placed.items()}
    close = []
    for (a, part_a), (b, part_b) in combinations(placed.items(), 2):
        if (part_a.group == moving) == (part_b.group == moving) or frozenset((a, b)) in ALLOWED:
            continue
        if all(box_gap(box_a, box_b) >= limit for box_a, box_b in product(boxes[a], boxes[b])):
            continue
        gap = part_a.shape.distance_to(part_b.shape)
        if gap < limit:
            close.append((a, b, gap))
    return close


def overlaps(placed: dict[str, Placed], group: Group) -> list[tuple[str, str, float]]:
    """Pairs of parts in one group that occupy the same space, with the shared volume in mm^3."""
    parts = {name: part.shape for name, part in placed.items() if part.group == group}
    boxes = {name: shape.bounding_box() for name, shape in parts.items()}
    shared = []
    for a, b in combinations(parts, 2):
        if (frozenset((a, b)) in ALLOWED or {a, b} <= TELESCOPE
                or box_gap(boxes[a], boxes[b]) >= 0):
            continue
        common = parts[a] & parts[b]
        volume = sum(solid.volume for solid in common.solids()) if common else 0
        if volume > 1:
            shared.append((a, b, round(volume, 1)))
    return shared


def box_gap(a: BoundBox, b: BoundBox) -> float:
    """Never more than the real gap between what is in the boxes."""
    return max(max(getattr(a.min, axis) - getattr(b.max, axis),
                   getattr(b.min, axis) - getattr(a.max, axis)) for axis in "XYZ")


def center_of_mass(placed: dict[str, Placed], groups: tuple[Group, ...]) -> Vector:
    parts = [part for part in placed.values() if part.group in groups]
    total = Vector(0, 0, 0)
    for part in parts:
        total += part.center * part.mass
    return total / sum(part.mass for part in parts)


def balancing_slide(p: Params) -> float:
    """How far to move the tube along the rail so that it balances on the axle."""
    def offset(slide: float) -> float:
        return center_of_mass(build(p, slide=slide), ("tube",)).X + SETBACK

    at_zero, per_mm = offset(0), offset(1) - offset(0)
    return -at_zero / per_mm
