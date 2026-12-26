"""The whole mount, put together at a given azimuth and elevation."""

from dataclasses import dataclass
from functools import cache
from itertools import combinations
from typing import Literal

from build123d import (Align, Box, Cylinder, Location, Polyline, Pos, Rot, Shape, Vector, extrude,
                       make_face)

import gears
import vendor
from params import (ARM_Y0, AXLE_Z, CHEEK_Y0, CHEEK_Y1, CRADLE_X0, CRADLE_X1, EL_CONTACT, IMU_TOP,
                    IMU_X, PLATE_R, PLATE_T, PLATE_TOP, PLATE_Z0, RAIL_W, RAIL_X0, RAIL_X1,
                    RAIL_Z0, RAIL_Z1, RING_FRONT_X, RING_REAR_X, RING_W, SETBACK, Params)

Group = Literal["tube", "turntable", "fixed"]

PETG = 1.27e-3 * 0.5  # g/mm^3, printed about half full
DOWN = (Align.CENTER, Align.CENTER, Align.MAX)

# Pairs that touch on purpose.
ALLOWED = {
    frozenset(pair) for pair in [
        ("sector", "elevation pinion"), ("azimuth_ring", "azimuth pinion"),
    ]
}


@dataclass(frozen=True)
class Placed:
    shape: Shape
    group: Group
    mass: float  # grams
    center: Vector  # center of mass


def _span(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> Shape:
    """A box between two values on each axis."""
    center = Pos(*(sum(pair) / 2 for pair in (x, y, z)))
    return center * Box(*(pair[1] - pair[0] for pair in (x, y, z)))


def _ring_box(x: float) -> Shape:
    return _span((x - RING_W / 2, x + RING_W / 2), (-35, 35), (-34, 40))


def _rough_arm(y0: float, y1: float) -> Shape:
    """Rear edge kept forward, clear of the focus servo when the tube points up."""
    outline = Polyline(*((x - SETBACK, z + AXLE_Z) for x, z in [
        (-14, 2), (0, 14), (14, 10), (112, -150), (56, -150), (41, -62), (-4, -13), (-14, 2)]))
    return Pos(0, y1, 0) * Rot(90, 0, 0) * extrude(make_face(outline), y1 - y0)


# Stand-ins for parts that are not designed yet, in the frame the part will use.
def _rough(p: Params) -> dict[str, tuple[Group, Shape]]:
    outside, floor = gears.arm_outside(p), gears.ring_z0(p) - 2
    return {
        "ring_front": ("tube", _ring_box(RING_FRONT_X)
                       + _span((RING_FRONT_X, IMU_X + 14), (-25, 25), (40, IMU_TOP))),
        "ring_rear": ("tube", _ring_box(RING_REAR_X) + _span((-108, -46), (22, 32), (-31, 30))),
        "rail": ("tube", _span((RAIL_X0, RAIL_X1), (-RAIL_W / 2, RAIL_W / 2), (RAIL_Z0, RAIL_Z1))),
        "cradle": ("tube", _span((CRADLE_X0, CRADLE_X1), (-CHEEK_Y1, CHEEK_Y1), (-57, -28))
                   + _span((CRADLE_X0, CRADLE_X1), (CHEEK_Y0, CHEEK_Y1), (-40, 12))
                   + _span((CRADLE_X0, CRADLE_X1), (-CHEEK_Y1, -CHEEK_Y0), (-40, 12))),
        "arm_left": ("turntable", _rough_arm(ARM_Y0, outside)),
        "arm_right": ("turntable", _rough_arm(-outside, -ARM_Y0)),
        "brace": ("turntable", _span((-30, -20), (-ARM_Y0, ARM_Y0), (48, 64))),
        "turntable": ("turntable", Pos(0, 0, PLATE_Z0 + PLATE_T / 2) * Cylinder(PLATE_R, PLATE_T)),
        "tray": ("turntable", _span((-5, 21), (-34, 34), (PLATE_TOP, 60))
                 + _span((21, 72), (-54, 54), (PLATE_TOP, 60))),
        "base": ("fixed", Pos(0, 0, floor) * Cylinder(PLATE_R, 8, align=DOWN)
                 + Pos(0, 0, floor - 8) * Cylinder(32, 50, align=DOWN)),
    }


# Parts that slide along the rail together with the tube.
SLIDING = {"ring_front", "ring_rear", "rail"}


@cache
def _parts(p: Params) -> dict[str, tuple[Group, Shape]]:
    return _rough(p)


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
    rear, _ = vendor.tube_ends(p)
    balance = (along_rail * Pos(rear + p.tube_balance, 0, 0)).position
    for name, shape in vendor.telescope(p, focus, camera_roll).items():
        shape = along_rail * shape
        add(name, "tube", shape, p.mass_tube if name == "tube" else 0,
            balance if name == "tube" else None)
    camera = Pos(rear - p.rear_len + 23, 0, 0) * Rot(camera_roll, 0, 0) * Pos(0, 0, p.camera_height - 10)
    camera = along_rail * camera * Box(20, 20, 20)
    add("camera", "tube", camera, p.mass_camera)

    knob = Pos(rear - p.knob_behind_tube, p.focus_horn_side, -p.knob_below_axis)
    # Horn toward the tube, case toward the rear.
    add("focus servo", "tube", along_rail * knob * Rot(90, 0, 0) * Rot(0, 0, 180) * vendor.servo(p),
        p.mass_servo)
    add("imu", "tube", along_rail * _span((IMU_X - 12, IMU_X + 12), (-22, 22), (IMU_TOP, IMU_TOP + 6)),
        10)

    sector = gears.sector_teeth(p, detail)
    add("sector", "tube", tilt * sector, sector.volume * PETG)
    # The elevation wheel lies in the x-z plane with its z axis toward -y.
    wheel = Pos(-SETBACK, gears.SECTOR_Y, AXLE_Z) * Rot(90, 0, 0)
    spot = pinion_spot(EL_CONTACT, gears.C_EL, el, internal=False)
    pinion = gears.pinion(p, detail)
    add("elevation pinion", "turntable", wheel * spot * pinion, pinion.volume * PETG)
    elevation = (wheel * Rot(0, 0, EL_CONTACT) * Pos(gears.C_EL, 0, gears.WIDTH + gears.COLLAR)
                 * Rot(180, 0, 0) * Rot(0, 0, 90))
    add("elevation servo", "turntable", elevation * vendor.servo(p), p.mass_servo)

    bottom = gears.ring_z0(p)
    ring = Pos(0, 0, bottom) * gears.ring_teeth(p, detail)
    ring += Cylinder(PLATE_R, -bottom, align=DOWN) - Cylinder(70, -bottom, align=DOWN)
    add("azimuth_ring", "fixed", ring, 0)
    spot = pinion_spot(180, gears.C_AZ, -az, internal=True)
    add("azimuth pinion", "turntable", Pos(0, 0, bottom) * spot * pinion, pinion.volume * PETG)
    # Upside down: the case stands above the turntable and reaches toward the center.
    add("azimuth servo", "turntable",
        Pos(-gears.C_AZ, 0, PLATE_TOP - p.servo_flange_to_horn) * Rot(180, 0, 0) * vendor.servo(p), p.mass_servo)

    add("esp32", "turntable", Pos(6, 0, PLATE_TOP + 4) * Rot(0, 0, 90) * vendor.esp32(p), p.mass_esp32)
    add("battery", "turntable", Pos(45, 0, PLATE_TOP + 4) * vendor.battery(p), p.mass_battery)
    add("stand pipe", "fixed", Pos(0, 0, bottom - 10) * vendor.stand_pipe(p), 0)
    return placed


def clearances(placed: dict[str, Placed], limit: float, moving: Group
               ) -> list[tuple[str, str, float]]:
    """Pairs of a part in the `moving` group and one outside it, closer than `limit`.

    Moving "tube" checks the elevation axis; moving against "fixed" checks the azimuth axis.
    """
    boxes = {name: part.shape.bounding_box() for name, part in placed.items()}
    close = []
    for (a, part_a), (b, part_b) in combinations(placed.items(), 2):
        if (part_a.group == moving) == (part_b.group == moving) or frozenset((a, b)) in ALLOWED:
            continue
        if _box_gap(boxes[a], boxes[b]) >= limit:
            continue
        gap = part_a.shape.distance_to(part_b.shape)
        if gap < limit:
            close.append((a, b, gap))
    return close


def _box_gap(a, b) -> float:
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
