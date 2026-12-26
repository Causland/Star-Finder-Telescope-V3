"""Everything that tilts with the telescope: rings, rail and cradle. Drawn in the tube frame."""

from math import cos, radians, sin

from build123d import (Circle, Cylinder, GridLocations, Plane, Polyline, Pos, Rectangle, Rot, Shape, Sketch,
                       SlotCenterToCenter, extrude, make_face)

import fasteners
from params import (CHEEK_Y0, CHEEK_Y1, CRADLE_X0, CRADLE_X1, FIT_SLIDE, IMU_TOP, IMU_X, LINER_T,
                    RAIL_W, RAIL_Z0, RAIL_Z1, RING_W, Params, tube_ends)
from registry import PrintedPart, register
from shapes import DOWN, at, hull, span

WALL = 6.0
EAR_T = 8.5  # each of the two ears a clamping screw pulls together
EAR_GAP = 1.0
EAR_Y = 37.5  # clamping screw, left and right of the tube; the right one passes the sector
FOOT_W = 36.0


def ring_radius(p: Params) -> float:
    return p.tube_od / 2 + LINER_T


def ring_profile(p: Params) -> Sketch:
    """Both halves of a tube ring seen from the front: x is left, y is up, tube at the origin."""
    inside = ring_radius(p)
    outer = Circle(inside + WALL) & Pos(0, RAIL_Z1 + 100) * Rectangle(200, 200)
    ears = Rectangle(2 * EAR_Y + 10, 2 * EAR_T + EAR_GAP)
    foot_h = -RAIL_Z1 - inside / 2
    foot = Pos(0, RAIL_Z1 + foot_h / 2) * Rectangle(FOOT_W, foot_h)
    split = Rectangle(200, EAR_GAP)
    return outer + ears + foot - Circle(inside) - split


FOOT_SCREW_Y = 7.0
FOOT_FLOOR = 3.0  # plastic under the nuts in the rings' feet; the screws end inside the nuts
PLATFORM_T = 8.0
SERVO_PLATE_T = 5.0
SERVO_GRIP = 3.0  # plastic between the focus servo's ears and the nuts
SWITCH_WALL = 4.0
SLOT_GAP = 6.0  # between the two slots, from the middle of one round end to the next
CRADLE_Z0, CRADLE_Z1 = -59.0, -28.0
CRADLE_CORNER = 5.0  # cut off the lower front edge, which passes close to the pinion
AXLE_BOSS_R = 12.0
NUT_DEPTH = 4.9  # axle nuts, flush with the inside of the cheeks
HEAD_DEPTH = 4.0  # head of the stop screw, flush too
DRIVER_D = 7.0  # holes that a screwdriver goes through
SECTOR_SCREWS = [(-9.0, -33.0), (20.0, -33.0), (-9.5, -53.0), (22.0, -53.0)]  # tube frame x, z
STOP_PIN = (24.0, -98.5)  # M5 screw that ends the travel: distance and direction from the axle


def ring_rear_x(p: Params) -> float:
    """Middle of the rear ring, against the focuser's rim."""
    return tube_ends(p)[0] + 0.2 + RING_W / 2


def ring_front_x(p: Params) -> float:
    """Middle of the front ring, against the black band, which stops the tube sliding forward."""
    return tube_ends(p)[1] - p.tube_band_len - 0.2 - RING_W / 2


def _ring_half(p: Params, x: float, upper: bool) -> Shape:
    side = Pos(0, 100 if upper else -100) * Rectangle(200, 200)
    seen_from_front = Plane(origin=(x - RING_W / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    half = extrude(seen_from_front * (ring_profile(p) & side), RING_W)
    for y in (-EAR_Y, EAR_Y):
        half -= at(x, y, 20, "+z") * fasteners.clearance_hole("M4", 40)
        if not upper:
            half -= at(x, y, -EAR_GAP / 2 - EAR_T, "-z") * fasteners.nut_pocket("M4", 3.7)
    if not upper:
        for y in (-FOOT_SCREW_Y, FOOT_SCREW_Y):
            half -= at(x, y, 0, "+z") * fasteners.clearance_hole("M4", 40)
            half -= at(x, y, 0, "+z") * fasteners.nut_pocket("M4", -RAIL_Z1 - FOOT_FLOOR)
    return half


def ring_front(p: Params) -> Shape:
    return _ring_half(p, ring_front_x(p), upper=False)


def cap(p: Params) -> Shape:
    """Upper half of the rear ring."""
    return _ring_half(p, ring_rear_x(p), upper=True)


def cap_imu(p: Params) -> Shape:
    """Upper half of the front ring, with a level platform for the accelerometer (left) and the
    magnetometer (right) ahead of it, away from the elevation servo."""
    x = ring_front_x(p)
    ring_top = ring_radius(p) + WALL
    half = _ring_half(p, x, upper=True)
    neck = span((x - RING_W / 2, x + RING_W / 2), (-12, 12), (ring_top - 4, IMU_TOP))
    platform = span((x - RING_W / 2, IMU_X + 14), (-26, 26), (IMU_TOP - PLATFORM_T, IMU_TOP))
    half += neck + platform
    for y, pitch in ((13, p.imu_accel_hole_pitch), (-13, p.imu_mag_hole_pitch)):
        for side in (-1, 1):
            hole = at(IMU_X + 4, y + side * pitch / 2, IMU_TOP, "+z")
            half -= hole * fasteners.insert_hole(p, "M3")
    return half


def ring_rear(p: Params) -> Shape:
    """Lower half of the rear ring, with the arm that holds the focus servo on the knob's axis."""
    rear, _ = tube_ends(p)
    ring_x = ring_rear_x(p)
    knob_x, knob_z = rear - p.knob_behind_tube, -p.knob_below_axis
    ears = p.focus_horn_side + p.servo_flange_to_horn
    half_len = p.servo_hole_pitch_len / 2 + 6.5
    middle = knob_x - p.servo_axis_offset
    beam_z0 = knob_z + p.servo_width / 2 + 0.8

    back = ring_x - RING_W / 2
    beam = span((middle - half_len, back), (30, ears), (beam_z0, -EAR_GAP / 2))
    # It prints standing on the ring's front, so everything that sticks out grows at 45 degrees.
    edge = back - 0.4
    top = Polyline((middle - half_len, -1), (middle - half_len, 6), (edge - 7, 6), (edge, -1),
                   (middle - half_len, -1))
    beam += at(0, ears, 0, "-y") * extrude(make_face(top), ears - 30)
    side = ears - 1  # the left arm passes close by
    beam += span((back - 1, ring_x + RING_W / 2), (EAR_Y + 4.5, side), (beam_z0, -EAR_GAP / 2))
    front, low = middle + half_len, knob_z - 11.2
    plate = span((middle - half_len, front), (ears - SERVO_PLATE_T, ears), (low, beam_z0))
    web = Polyline((front - 1, low), (front, low), (front + beam_z0 - low, beam_z0),
                   (front + beam_z0 - low, beam_z0 + 1), (front - 1, beam_z0 + 1), (front - 1, low))
    plate += at(0, side, 0, "-y") * extrude(make_face(web), SERVO_PLATE_T - 1)
    arm = beam + plate
    # Open end outward, the servo's case toward the rear.
    cut = at(knob_x, ears, knob_z, "+y") * Rot(0, 0, 180)
    arm -= cut * fasteners.servo_cutout(p, SERVO_PLATE_T)
    for hole in GridLocations(p.servo_hole_pitch_len, p.servo_hole_pitch_width, 2, 2):
        arm -= (at(middle, ears - SERVO_PLATE_T, knob_z, "-y") * hole * Rot(0, 0, 90)
                * fasteners.nut_pocket("M3", SERVO_PLATE_T - SERVO_GRIP))
    for x in switch_rail_screws(p):
        arm -= at(x, 40, 6, "+z") * fasteners.insert_hole(p, "M3")
    return _ring_half(p, ring_x, upper=False) + arm


def switch_rail_screws(p: Params) -> tuple[float, float]:
    middle = tube_ends(p)[0] - p.knob_behind_tube - p.servo_axis_offset
    return middle - 20, middle + 20


def focus_switch_spots(p: Params) -> dict[str, tuple[float, float]]:
    """Middle of the two switches' holes, x and z, roughly; the focuser's real travel decides."""
    knob_x = tube_ends(p)[0] - p.knob_behind_tube
    z = p.focus_block_top + 8
    return {"rear": (knob_x - 57, z), "front": (knob_x - 21, z)}


def switch_rail(p: Params) -> Shape:
    """Holds the two focus switches over the draw tube. Each slides along its own slot.

    It prints standing on its top.
    """
    screws = switch_rail_screws(p)
    knob_x = tube_ends(p)[0] - p.knob_behind_tube
    ears = p.focus_horn_side + p.servo_flange_to_horn
    x0, x1 = knob_x - 72, knob_x - 6
    bottom = p.focus_block_top + 1.5
    slot_z = bottom + 6.5
    top = slot_z + 9
    side = p.switch_width / 2
    body = span((screws[0] - 7, screws[1] + 7), (34, ears), (6, 10))
    body += span((screws[0] - 7, screws[1] + 7), (ears - 4, ears), (6, top))
    body += span((x0, x1), (side, ears), (top - 4, top))
    body += span((x0, x1), (side, side + SWITCH_WALL), (bottom, top))
    # The strip between the slots keeps the bridges over them short.
    slot = SlotCenterToCenter((x1 - x0 - 14 - SLOT_GAP) / 2, p.switch_hole_dia + 0.3)
    for way in (-1, 1):
        x = (x0 + x1) / 2 + way * (x1 - x0 - 14 + SLOT_GAP) / 4
        body -= at(x, side, slot_z, "-y") * extrude(slot, -SWITCH_WALL)
    # A slope from the outer wall to the edge of the foot, which would print over air.
    slope = Polyline((34, 9), (34, 10), (ears - 4, 10 + ears - 38), (ears - 3, 10 + ears - 38),
                     (ears - 3, 9), (34, 9))
    seen_from_front = Plane(origin=(screws[0] - 7, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    body += extrude(seen_from_front * make_face(slope), screws[1] - screws[0] + 14)
    for x in screws:
        body -= at(x, 40, 10, "+z") * fasteners.clearance_hole("M3", 4)
        body -= at(x, 40, top - 4, "+z") * fasteners.head_recess("M3", top - 14)
        body -= at(x, 40, top, "+z") * Cylinder(DRIVER_D / 2, 5, align=DOWN)
    return body


def rail(p: Params) -> Shape:
    rear_x, front_x = ring_rear_x(p), ring_front_x(p)
    bar = span((rear_x - 8, front_x + 8), (-RAIL_W / 2, RAIL_W / 2), (RAIL_Z0, RAIL_Z1))
    long = extrude(SlotCenterToCenter(10, fasteners.CLEARANCE["M4"]), -(RAIL_Z1 - RAIL_Z0))
    for y in (-FOOT_SCREW_Y, FOOT_SCREW_Y):
        bar -= at(rear_x, y, RAIL_Z1, "+z") * fasteners.clearance_hole("M4", RAIL_Z1 - RAIL_Z0)
        bar -= at(front_x - 1, y, RAIL_Z1, "+z") * long
    return bar


def cradle(p: Params) -> Shape:
    """U around the tube: the rail slides through its bottom, the axle screws' nuts sit in its sides."""
    play = FIT_SLIDE / 2
    body = span((CRADLE_X0, CRADLE_X1), (-CHEEK_Y1, CHEEK_Y1), (CRADLE_Z0, CRADLE_Z1))
    outline = Polyline((CRADLE_X0, CRADLE_Z1 - 1), (CRADLE_X1, CRADLE_Z1 - 1), (CRADLE_X1, -20),
                       (AXLE_BOSS_R, 0), (-AXLE_BOSS_R, 0), (CRADLE_X0, -20),
                       (CRADLE_X0, CRADLE_Z1 - 1))
    cheek = hull(make_face(outline), Circle(AXLE_BOSS_R))
    for y in (-CHEEK_Y0, CHEEK_Y1):
        body += at(0, y, 0, "-y") * extrude(cheek, CHEEK_Y1 - CHEEK_Y0)
    body -= span((CRADLE_X0, CRADLE_X1), (-RAIL_W / 2 - play, RAIL_W / 2 + play),
                 (RAIL_Z0 - play, RAIL_Z1 + play))
    for facing, y in (("-y", CHEEK_Y0), ("+y", -CHEEK_Y0)):  # open toward the tube
        body -= at(0, y, 0, facing) * fasteners.clearance_hole("M5", CHEEK_Y1 - CHEEK_Y0)
        body -= at(0, y, 0, facing) * fasteners.nut_pocket("M5", NUT_DEPTH)
    radius, angle = STOP_PIN
    x, z = radius * cos(radians(angle)), radius * sin(radians(angle))
    pin = at(x, -CHEEK_Y0, z, "+y")
    # The stop screw goes in from the left: room for its head over the floor, then the driver.
    body -= at(x, CHEEK_Y0, z, "+y") * fasteners.head_recess("M5", 2 * CHEEK_Y0)
    body -= at(x, CHEEK_Y1, z, "+y") * Cylinder(DRIVER_D / 2, 10, align=DOWN)
    body -= pin * fasteners.clearance_hole("M5", CHEEK_Y1 - CHEEK_Y0)
    body -= pin * fasteners.head_recess("M5", HEAD_DEPTH)
    for x, z in SECTOR_SCREWS:
        body -= at(x, -CHEEK_Y1, z, "-y") * fasteners.insert_hole(p, "M3")
    for x in (CRADLE_X0 + 9, CRADLE_X1 - 9):  # screws from below press on the rail
        floor = at(x, 0, RAIL_Z0 - play, "+z")
        body -= floor * fasteners.nut_pocket("M4", 3.5)
        body -= floor * fasteners.clearance_hole("M4", 20)
    corner = Polyline((CRADLE_X1, CRADLE_Z0), (CRADLE_X1 - CRADLE_CORNER, CRADLE_Z0),
                      (CRADLE_X1, CRADLE_Z0 + CRADLE_CORNER), (CRADLE_X1, CRADLE_Z0))
    return body - at(0, CHEEK_Y1, 0, "-y") * extrude(make_face(corner), 2 * CHEEK_Y1)


def tube_liner(p: Params) -> Shape:
    """Half of a soft sleeve between a ring and the tube."""
    outside = ring_radius(p)
    shell = Cylinder(outside, RING_W) - Cylinder(outside - LINER_T, RING_W)
    return shell & span((-100, 100), (0.5, 100), (-100, 100))


_FOCUS = ("tube_od", "tube_straight_len", "knob_behind_tube", "knob_below_axis", "focus_horn_side",
          "servo_width", "servo_len", "servo_flange_to_horn", "servo_axis_offset",
          "servo_hole_pitch_len", "servo_hole_pitch_width")
_CLAMP = {"M4x25": 4, "M4 nut": 4, "M4 washer": 4}

register(PrintedPart("ring_front", ring_front, ("tube_od", "tube_straight_len", "tube_band_len"),
                     _CLAMP, (0, 90, 0)))
register(PrintedPart("cap_imu", cap_imu, (
    "tube_od", "tube_straight_len", "tube_band_len", "imu_accel_len", "imu_mag_len",
    "imu_accel_hole_pitch", "imu_mag_hole_pitch", "insert_m3_od", "insert_m3_len"),
    {"M3 insert": 4, "M3x8 brass": 4}, (0, -90, 0)))
register(PrintedPart("ring_rear", ring_rear, _FOCUS + ("insert_m3_od", "insert_m3_len"),
                     _CLAMP | {"M3x12 socket": 4, "M3 nut": 4, "M3 washer": 4, "M3 insert": 2},
                     (0, 90, 0)))
register(PrintedPart("cap", cap, ("tube_od", "tube_straight_len"), {}, (0, 90, 0)))
register(PrintedPart("switch_rail", switch_rail, _FOCUS + (
    "focus_block_top", "switch_width", "switch_hole_dia"),
    {"M3x10 socket": 2, "M2x12": 4, "M2 nut": 4}, (180, 0, 0)))
register(PrintedPart("rail", rail, ("tube_straight_len", "tube_band_len")))
register(PrintedPart("cradle", cradle, ("tube_od", "insert_m3_od", "insert_m3_len"),
                     {"M5x40": 2, "M4x10": 2, "M4 nut": 2, "M3 insert": 4}, (0, 90, 0)))
register(PrintedPart("tube_liner", tube_liner, ("tube_od",), quantity=4, material="TPU"))
