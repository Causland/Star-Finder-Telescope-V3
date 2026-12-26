"""The small things: every screw, nut, insert, bearing and hidden printed part, in its place.

A screw's or nut's z axis points to where it comes from: a screw's origin is under its head (or
its washer), a nut's or insert's on the face it rests against.
"""

from collections.abc import Iterator
from dataclasses import dataclass, field
from functools import cache
from typing import Literal

from build123d import Cylinder, Location, Pos, RegularPolygon, Rot, Shape, Vector, extrude

import fasteners
import gears
import vendor
from params import (ARM_Y0, AXLE_Z, CHEEK_Y0, CHEEK_Y1, CRADLE_X0, CRADLE_X1, FIT_SLIDE, FOOT_BOLTS,
                    IMU_TOP, IMU_X, PLATE_TOP, PLATE_Z0, RAIL_Z0, RAIL_Z1, ROLLER_ANGLES, SETBACK,
                    Params, tube_ends)
from parts import fork, tray, tube_group, turntable
from shapes import DOWN, UP, at

# What a detail moves with: the rail and tube, the cradle, the turntable, or the stand.
Frame = Literal["rail", "cradle", "turntable", "fixed"]

SCREW_ENDS = 0.01  # screws end this much early, so that touching does not count as overlap


@dataclass(frozen=True)
class Detail:
    item: str  # name in fasteners.KIT or TO_BUY, or of a printed part
    frame: Frame
    place: Location
    shape: Shape = field(repr=False)  # around the origin
    washer: str = ""  # fasteners.KIT name of the washer under a screw's head
    way: Vector = Vector(0, 0, 1)  # direction it comes from, in its own frame
    drop: float = 0  # how far above its place it comes in, before it drops down

    @property
    def is_screw(self) -> bool:
        return "x" in self.item and self.item[0] == "M"

    @property
    def length(self) -> float:
        return float(self.item.split()[0].split("x")[1])


def frames(az: float = 0, el: float = 0, slide: float = 0) -> dict[Frame, Location]:
    """Where each group of parts is, in the mount frame."""
    turn = Rot(0, 0, az)
    tilt = turn * Pos(-SETBACK, 0, AXLE_Z) * Rot(0, -el, 0)
    return {"rail": tilt * Pos(slide, 0, 0), "cradle": tilt, "turntable": turn,
            "fixed": Pos(0, 0, 0)}


@cache
def screw_shape(item: str, washer: bool) -> Shape:
    size, length = item.split()[0].split("x")
    head, height = fasteners.HEAD[size]
    shift = fasteners.WASHER[size][1] if washer else 0
    body = Cylinder(int(size[1:]) / 2, float(length) - SCREW_ENDS, align=DOWN)
    shape = Pos(0, 0, shift) * (body + Cylinder(head / 2, height, align=UP))
    if washer:
        shape += Cylinder(fasteners.WASHER[size][0] / 2, shift, align=UP)
    return shape


@cache
def nut_shape(size: str) -> Shape:
    return (extrude(RegularPolygon(fasteners.NUT_FLATS[size] / 3 ** 0.5, 6),
                    fasteners.NUT_HEIGHT[size])
            - Cylinder(int(size[1:]) / 2, 20))


@cache
def insert_shape(p: Params, size: str) -> Shape:
    """As wide as its hole: the knurls sink into the plastic around it."""
    od, length = (getattr(p, f"insert_{size.lower()}_{name}") for name in ("od", "len"))
    return (Cylinder((od - 0.4) / 2, length, align=DOWN)
            - Cylinder(int(size[1:]) / 2, length, align=DOWN))


@cache
def details(p: Params) -> dict[str, Detail]:
    found: dict[str, Detail] = {}
    for part in (_rings, _focus, _imu, _cradle, _arms, _turntable, _base, _tray):
        for name, detail in part(p):
            assert name not in found, name
            found[name] = detail
    return found


Named = Iterator[tuple[str, Detail]]
SIDES = (("left", 1), ("right", -1))


def _screw(item: str, frame: Frame, place: Location, washer: bool = False) -> Detail:
    size = item.split("x")[0]
    return Detail(item, frame, place, screw_shape(item, washer), f"{size} washer" if washer else "")


def _nut(size: str, frame: Frame, place: Location, way: Vector = Vector(0, 0, 1),
         drop: float = 0) -> Detail:
    return Detail(f"{size} nut", frame, place, nut_shape(size), way=way, drop=drop)


def _insert(p: Params, frame: Frame, place: Location) -> Detail:
    return Detail("M3 insert", frame, place, insert_shape(p, "M3"))


def _outward(side: int) -> str:
    return "+y" if side > 0 else "-y"


def _rings(p: Params) -> Named:
    top = tube_group.EAR_GAP / 2 + tube_group.EAR_T
    for ring, x in (("front", tube_group.ring_front_x(p)), ("rear", tube_group.ring_rear_x(p))):
        for name, side in SIDES:
            ear, foot = side * tube_group.EAR_Y, side * tube_group.FOOT_SCREW_Y
            yield (f"{ring} cap screw {name}",
                   _screw("M4x25", "rail", at(x, ear, top, "+z"), washer=True))
            yield (f"{ring} cap nut {name}",
                   _nut("M4", "rail", at(x, ear, 3.7 - top, "-z")))
            yield (f"{ring} ring screw {name}",
                   _screw("M4x25", "rail", at(x, foot, RAIL_Z0, "-z"), washer=True))
            yield (f"{ring} ring nut {name}",
                   _nut("M4", "rail", at(x, foot, RAIL_Z1 + tube_group.FOOT_FLOOR, "+z")))
        for half, turn, way in (("upper", 90, 1), ("lower", -90, -1)):
            yield (f"{ring} liner {half}",
                   Detail("tube_liner", "rail", Pos(x, 0, 0) * Rot(turn, 0, 0) * Rot(0, 90, 0),
                          tube_group.tube_liner(p), way=Vector(0, way, 0)))


def _focus(p: Params) -> Named:
    rear, _ = tube_ends(p)
    ears = p.focus_horn_side + p.servo_flange_to_horn
    middle, z = rear - p.knob_behind_tube - p.servo_axis_offset, -p.knob_below_axis
    for i, (a, b) in enumerate((a, b) for a in (-1, 1) for b in (-1, 1)):
        x, up = middle + a * p.servo_hole_pitch_len / 2, z + b * p.servo_hole_pitch_width / 2
        yield (f"focus servo screw {i + 1}",
               _screw("M3x12 socket", "rail", at(x, ears + p.servo_flange_t, up, "+y"), washer=True))
        yield (f"focus servo nut {i + 1}",
               _nut("M3", "rail", at(x, ears - tube_group.SERVO_GRIP, up, "-y")
                    * Rot(0, 0, 90)))
    for name, x in zip(("rear", "front"), tube_group.switch_rail_screws(p)):
        yield f"switch rail screw {name}", _screw("M3x10 socket", "rail", at(x, 40, 10, "+z"))
        yield f"switch rail insert {name}", _insert(p, "rail", at(x, 40, 6, "+z"))
    half = p.switch_width / 2
    for name, spot in tube_group.focus_switch_spots(p).items():
        x, z = spot
        body = Pos(x, 0, z + p.switch_hole_from_top) * vendor.switch(p)
        yield f"focus switch {name}", Detail("limit switch", "rail", Pos(0, 0, 0), body,
                                             way=Vector(0, -1, 0))
        for end, a in (("a", -1), ("b", 1)):
            hole = x + a * p.switch_hole_pitch / 2
            yield (f"focus switch {name} screw {end}",
                   _screw("M2x12", "rail", at(hole, -half, z, "-y")))
            yield (f"focus switch {name} nut {end}",
                   _nut("M2", "rail", at(hole, half + tube_group.SWITCH_WALL, z, "+y")))


def _imu(p: Params) -> Named:
    for board, y, pitch in (("accelerometer", 13, p.imu_accel_hole_pitch),
                            ("magnetometer", -13, p.imu_mag_hole_pitch)):
        for name, side in SIDES:
            spot = (IMU_X + 4, y + side * pitch / 2)
            yield (f"{board} screw {name}",
                   _screw("M3x8 brass", "rail", at(*spot, IMU_TOP + 1.6, "+z")))
            yield f"{board} insert {name}", _insert(p, "rail", at(*spot, IMU_TOP, "+z"))


def _cradle(p: Params) -> Named:
    for i, (x, z) in enumerate(tube_group.SECTOR_SCREWS, 1):
        outside = gears.SECTOR_Y - gears.WIDTH + 3.4
        yield f"sector screw {i}", _screw("M3x10", "cradle", at(x, outside, z, "-y"))
        yield f"sector insert {i}", _insert(p, "cradle", at(x, -CHEEK_Y1, z, "-y"))
    for name, x, end in (("rear", CRADLE_X0 + 9, -1), ("front", CRADLE_X1 - 9, 1)):
        yield f"rail clamp screw {name}", _screw("M4x10", "cradle", at(x, 0, RAIL_Z0 - 10, "-z"))
        yield (f"rail clamp nut {name}",
               _nut("M4", "cradle", at(x, 0, RAIL_Z0 - FIT_SLIDE / 2 - 3.5, "+z"),
                    way=Vector(end, 0, 0), drop=4))
    x, z = fork.polar(*tube_group.STOP_PIN)
    yield "stop pin", _screw("M5x20", "cradle",
                             at(x, -CHEEK_Y0 - tube_group.HEAD_DEPTH, z, "+y"))


def _arms(p: Params) -> Named:
    axle = Pos(-SETBACK, 0, AXLE_Z)
    bearing, spacer = vendor.bearing(p, "685"), fork.bearing_spacer(p)
    outside = gears.arm_outside(p)
    x = sum(fork.BRACE_X) / 2
    last = ARM_Y0 + fork.BEARING_STACK
    for name, side in SIDES:
        out = _outward(side)
        for spot, y, way in (("inner", ARM_Y0 + p.b685_w / 2, _outward(-side)),
                             ("outer", last - p.b685_w / 2, out)):
            yield (f"axle bearing {name} {spot}",
                   Detail("685", "turntable", axle * at(0, side * y, 0, way), bearing))
        for spot, y in (("inner", ARM_Y0 + p.b685_w), ("outer", last)):
            yield (f"axle bearing spacer {name} {spot}",
                   Detail("bearing_spacer", "cradle",
                          at(0, side * (y + fork.SHOULDER_T / 2), 0, out), spacer))
        yield (f"axle screw {name}",
               _screw("M5x40", "cradle", at(0, side * (last + fork.SHOULDER_T), 0, out)))
        yield (f"axle nut {name}",
               _nut("M5", "cradle", at(0, side * (CHEEK_Y0 + tube_group.NUT_DEPTH), 0,
                                       _outward(-side))))
        for spot, z in zip(("low", "high"), fork.BRACE_SCREWS_Z):
            yield (f"brace screw {name} {spot}",
                   _screw("M4x30", "turntable", axle * at(x, side * (outside - 4), z, out)))
            slot = axle * at(x, side * ARM_Y0, z, out) * Rot(0, 0, 90)
            yield (f"brace nut {name} {spot}",
                   _nut("M4", "turntable", slot * Pos(0, 0, -9 - fasteners.NUT_HEIGHT["M4"]),
                        way=Vector(0, 1, 0)))
        middle = side * (ARM_Y0 + outside) / 2
        for size, places in FOOT_BOLTS.items():
            for foot in places:
                seat = PLATE_Z0 + fasteners.HEAD[size][1] + 1
                key = f"{name} {size} {'rear' if foot < -20 else 'middle' if foot < 0 else 'front'}"
                yield (f"foot screw {key}",
                       _screw(f"{size}x20", "turntable", at(foot, middle, seat, "-z")))
                yield (f"foot nut {key}",
                       _nut(size, "turntable", Pos(foot, middle, PLATE_TOP + fork.FOOT_NUT_Z)
                            * Rot(0, 0, 0 if side > 0 else 180), way=Vector(0, 1, 0)))

    servo, depth = axle * fork.servo_place(p), outside - ARM_Y0
    for i, (a, b) in enumerate(((a, b) for a in (-1, 1) for b in (-1, 1)), 1):
        hole = servo * Pos(p.servo_axis_offset + a * p.servo_hole_pitch_len / 2,
                           b * p.servo_hole_pitch_width / 2, 0)
        yield (f"elevation servo screw {i}",
               _screw("M3x20 socket", "turntable", hole * Pos(0, 0, p.servo_flange_t), washer=True))
        yield (f"elevation servo nut {i}",
               _nut("M3", "turntable", hole * Pos(0, 0, 3 - depth) * Rot(180, 0, 90)))
    for name, low in (("low", True), ("high", False)):
        place = fork._switch_place(p, low)
        up = -1 if place.z_axis.direction.Y < 0 else 1
        for end, a in (("a", -1), ("b", 1)):
            yield (f"limit switch {name} screw {end}",
                   _screw("M2x12", "turntable", axle * place * Pos(
                       a * p.switch_hole_pitch / 2, 0, up * p.switch_width)
                       * Rot(0 if up > 0 else 180, 0, 0)))
    x, z = fork.pad_spot()
    face = gears.SECTOR_Y - gears.WIDTH
    yield "friction pad", Detail("friction_pad", "turntable",
                                 axle * at(x, face - fork.PAD_T / 2, z, "+y"), fork.friction_pad(p))
    yield "friction screw", _screw("M3x16 socket", "turntable",
                                   axle * at(x, face - fork.PAD_T - 16, z, "-y"))
    yield "friction insert", _insert(p, "turntable", axle * at(x, -outside, z, "-y"))


def _turntable(p: Params) -> Named:
    for i, angle in enumerate(ROLLER_ANGLES, 1):
        place = turntable._roller_place(angle)
        yield f"roller screw {i}", _screw("M4x20", "turntable", place * Pos(0, 0, -2))
        yield (f"roller nut {i}",
               _nut("M4", "turntable", place * Pos(0, 0, -17 - fasteners.NUT_HEIGHT["M4"]),
                    way=Vector(0, 1, 0)))
    for i, (a, b) in enumerate(((a, b) for a in (-1, 1) for b in (-1, 1)), 1):
        x = p.servo_axis_offset + a * p.servo_hole_pitch_len / 2 - gears.C_AZ
        y = b * p.servo_hole_pitch_width / 2
        yield (f"azimuth servo screw {i}",
               _screw("M3x12 socket", "turntable", at(x, y, PLATE_TOP + p.servo_flange_t, "+z"),
                      washer=True))
        yield f"azimuth servo nut {i}", _nut("M3", "turntable", at(x, y, PLATE_Z0 + turntable.SERVO_NUT_DEPTH, "-z"))
    bearing, spacer = vendor.bearing(p, "685"), turntable.center_spacer(p)
    yield "center bearing top", Detail("685", "turntable",
                                       at(0, 0, PLATE_TOP - p.b685_w / 2, "+z"), bearing)
    yield "center bearing bottom", Detail("685", "turntable",
                                          at(0, 0, PLATE_Z0 + p.b685_w / 2, "-z"), bearing)
    yield "center spacer inner", Detail("center_spacer", "fixed",
                                        at(0, 0, PLATE_Z0 + p.b685_w, "+z"), spacer)
    yield "center spacer top", Detail("center_spacer", "fixed", at(0, 0, PLATE_TOP, "+z"), spacer)


def _base(p: Params) -> Named:
    yield "center screw", _screw("M5x40", "fixed",
                                 at(0, 0, PLATE_TOP + turntable.CENTER_SHOULDER, "+z"))
    yield "center nut", _nut("M5", "fixed", at(0, 0, turntable.center_nut_z(p), "-z"))
    for i, angle in enumerate(turntable.RING_SCREW_ANGLES, 1):
        spoke = Rot(0, 0, angle)
        yield (f"gear ring screw {i}",
               _screw(f"{turntable.RING_SCREW} socket", "fixed",
                      spoke * at(turntable.RING_SCREWS_R, 0, turntable.pipe_stop(p) + 3.4, "-z")))
        yield (f"gear ring insert {i}",
               _insert(p, "fixed",
                       spoke * at(turntable.RING_SCREWS_R, 0, turntable.floor_top(p), "-z")))
    ear = turntable.COLLAR_GAP / 2 + turntable.COLLAR_EAR_T
    for i, down in enumerate(turntable.COLLAR_SCREWS, 1):
        x, z = turntable.collar_screw_x(p), turntable.pipe_stop(p) - down
        yield f"collar screw {i}", _screw("M5x30", "fixed", at(x, ear, z, "+y"), washer=True)
        yield f"collar nut {i}", _nut("M5", "fixed", at(x, 3 - ear, z, "-y"))


def _tray(p: Params) -> Named:
    for i, (x, y) in enumerate(turntable.TRAY_SCREWS, 1):
        yield f"tray screw {i}", _screw("M3x10", "turntable",
                                        at(x, y, PLATE_TOP + tray.FLOOR_T, "+z"))
        yield f"tray insert {i}", _insert(p, "turntable", at(x, y, PLATE_TOP, "+z"))
