"""Everything that tilts with the telescope: rings, rail and cradle. Drawn in the tube frame."""

from build123d import (Circle, Cone, Cylinder, Plane, Polyline, Pos, Rectangle, Rot, Shape, Sketch,
                       SlotCenterToCenter, extrude, make_face)

import fasteners
import finish
from params import (ARM_Y0, CHEEK_Y0, CHEEK_Y1, CRADLE_X0, CRADLE_X1, FIT_SLIDE, IMU_TOP, IMU_X,
                    RAIL_W, RAIL_Z0, RAIL_Z1, RING_W, Params, tube_ends)
from registry import PrintedPart, register
from shapes import DOWN, UP, at, hull, span

WALL = 6.0
EAR_T = 8.5  # each of the two ears a clamping screw pulls together
EAR_GAP = 1.0
CAP_NUT_DEPTH = 3.7  # nut pocket in the lower ear, from its bottom face
EAR_Y = 37.5  # clamping screw, left and right of the tube; the right one passes the sector
FOOT_W = 36.0


def ring_radius(p: Params) -> float:
    """On the bare tube, which slides through until the screws clamp it."""
    return (p.tube_od + FIT_SLIDE) / 2


def ring_profile(p: Params) -> Sketch:
    """Both halves of a tube ring seen from the front: x is left, y is up, tube at the origin."""
    inside = ring_radius(p)
    outer = Circle(inside + WALL) & Pos(0, RAIL_Z1 + 100) * Rectangle(200, 200)
    ears = Rectangle(2 * EAR_Y + 10, 2 * EAR_T + EAR_GAP)
    foot_h = -RAIL_Z1 - inside / 2
    foot = Pos(0, RAIL_Z1 + foot_h / 2) * Rectangle(FOOT_W, foot_h)
    split = Rectangle(200, EAR_GAP)
    return finish.round_corners(outer + ears + foot, 3) - Circle(inside) - split


FOOT_SCREW_Y = 7.0
FOOT_FLOOR = 3.0  # plastic under the nuts in the rings' feet; the screws end inside the nuts
PLATFORM_T = 8.0
SERVO_PLATE_T = 7.0
SWITCH_WALL = 4.0
SWITCH_EARLY = 2.8  # a focus switch clicks this far from the end of the travel, as on V2
SWITCH_ADJUST = 5.0  # each focus switch can be set this far either way along its slot
RIDGE_CLICK = 0.5  # the roller clicks this far below the top of the draw tube's ridge
CRADLE_Z0, CRADLE_Z1 = -59.6, -28.0
CRADLE_CORNER = 5.0  # cut off the lower front edge, which passes close to the pinion
AXLE_BOSS_R = 12.0
NUT_DEPTH = 4.9  # axle nuts, flush with the inside of the cheeks
LEFT_CHEEK_Y1 = 46.0  # thicker than the right one, which has the sector beside it
BOSS_R = 3.9  # touches only the inner ring of an axle bearing
SECTOR_SCREWS = [(-9.0, -33.0), (20.0, -33.0), (-9.5, -53.0), (22.0, -53.0)]  # tube frame x, z


def ring_rear_x(p: Params) -> float:
    """Middle of the rear ring, against the focuser's rim."""
    return tube_ends(p)[0] + 0.2 + RING_W / 2


def ring_front_x(p: Params) -> float:
    """Middle of the front ring, against the black band, which stops the tube sliding forward."""
    return tube_ends(p)[1] - p.tube_band_len - 0.2 - RING_W / 2


DOWN_FRONT, DOWN_BACK = (0, 90, 0), (0, -90, 0)  # print rotations: front or back face on the bed


def _ring_half(p: Params, x: float, upper: bool, printed: tuple[float, float, float],
               joined: Shape | None = None) -> Shape:
    """`joined` is what gets added to the half: edges near it stay sharp, or softening them
    would leave a notch under it."""
    side = Pos(0, 100 if upper else -100) * Rectangle(200, 200)
    seen_from_front = Plane(origin=(x - RING_W / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    half = extrude(seen_from_front * (ring_profile(p) & side), RING_W)
    bore = ring_radius(p) + 0.5

    def outside(edge) -> bool:  # on the front or back face, not round the tube
        on_face = all(abs(v.X - x) > RING_W / 2 - 1e-6 for v in edge.vertices())
        free = joined is None or joined.distance_to(edge) > 2 * finish.SOFT
        return on_face and free and edge.center().Y ** 2 + edge.center().Z ** 2 > bore ** 2
    half = finish.soften(half, printed, outside)
    for y in (-EAR_Y, EAR_Y):
        half -= at(x, y, 20, "+z") * fasteners.clearance_hole("M4", 40)
        if not upper:
            pocket = fasteners.nut_pocket("M4", CAP_NUT_DEPTH)
            half -= at(x, y, -EAR_GAP / 2 - EAR_T, "-z") * pocket
    if not upper:
        for y in (-FOOT_SCREW_Y, FOOT_SCREW_Y):
            half -= at(x, y, 0, "+z") * fasteners.clearance_hole("M4", 40)
            half -= at(x, y, 0, "+z") * fasteners.nut_pocket("M4", -RAIL_Z1 - FOOT_FLOOR)
    return half


def ring_front(p: Params) -> Shape:
    return _ring_half(p, ring_front_x(p), upper=False, printed=DOWN_FRONT)


def cap(p: Params) -> Shape:
    """Upper half of the rear ring, with a rail behind it for the two focus switches.

    The rail is an L that stands on the bed with the ring, so nothing in it hangs over air.
    """
    ring_x, rear = ring_rear_x(p), tube_ends(p)[0]
    spots = focus_switch_spots(p)
    # The slot's two ends, as far as each switch can be set past its spot.
    lo = spots["rear"][0] - p.switch_hole_pitch / 2 - SWITCH_ADJUST
    hi = spots["front"][0] + p.switch_hole_pitch / 2 + SWITCH_ADJUST
    x0, slot_z = lo - 7, switch_hole_z(p)
    bottom, top = slot_z - 6.5, slot_z + 9
    side, front = p.switch_width / 2, ring_x + RING_W / 2
    body = span((x0, front), (side, side + SWITCH_WALL), (bottom, top))
    body = finish.soften(body + span((x0, front), (side, side + 16), (top - 4, top)), DOWN_FRONT)
    # Clear of the focuser's rim, then 45 degrees down to the rail's lower edge.
    room, rim = p.focus_rim_od / 2 + 1, rear - 3
    body -= Pos((rim + front + 1) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(room, front + 1 - rim)
    body -= Pos(rim - room / 2, 0, 0) * Rot(0, 90, 0) * Cone(0, room, room)
    slot = SlotCenterToCenter(hi - lo, p.switch_hole_dia + 0.3)
    body -= at((lo + hi) / 2, side, slot_z, "-y") * extrude(slot, -SWITCH_WALL)
    return _ring_half(p, ring_x, upper=True, printed=DOWN_FRONT) + body


def cap_imu(p: Params) -> Shape:
    """Upper half of the front ring, with a level platform for the accelerometer (left) and the
    magnetometer (right) ahead of it, away from the elevation servo."""
    x = ring_front_x(p)
    ring_top = ring_radius(p) + WALL
    half = _ring_half(p, x, upper=True, printed=DOWN_BACK)
    neck = span((x - RING_W / 2, x + RING_W / 2), (-12, 12), (ring_top - 4, IMU_TOP))
    platform = finish.soften(
        span((x - RING_W / 2, IMU_X + 14), (-26, 26), (IMU_TOP - PLATFORM_T, IMU_TOP)), DOWN_BACK)
    half += neck + platform
    for side in (-1, 1):
        hole = at(IMU_X + 4, ACCEL_Y + side * p.imu_accel_hole_pitch / 2, IMU_TOP, "+z")
        half -= hole * fasteners.insert_hole(p, "M3", depth=ACCEL_HOLE_DEPTH)
    return half - mag_pocket(p)


ACCEL_Y, MAG_Y = 13.0, -13.0  # middle of each board
ACCEL_HOLE_DEPTH = 7.0  # an M3x8 through the 1.6 mm board reaches 6.4 deep
MAG_POCKET_DEPTH = 1.2  # its roof prints over air
MAG_ROOM = 0.3


def mag_pocket(p: Params) -> Shape:
    """The magnetometer has no holes: it is taped into this pocket, which is open toward the right
    edge of the platform for its pins."""
    half = p.imu_mag_side / 2 + MAG_ROOM
    return span((IMU_X + 4 - half, IMU_X + 4 + half), (-27, MAG_Y + half),
                (IMU_TOP - MAG_POCKET_DEPTH, IMU_TOP + 1))


def imu_boards(p: Params) -> Shape:
    """Stand-ins for the accelerometer, on top of the platform, and the magnetometer in its
    pocket."""
    accel = span((IMU_X - 12, IMU_X + 12), (ACCEL_Y - 11, ACCEL_Y + 11), (IMU_TOP, IMU_TOP + 6))
    side = p.imu_mag_side / 2
    floor = IMU_TOP - MAG_POCKET_DEPTH
    mag = span((IMU_X + 4 - side, IMU_X + 4 + side), (MAG_Y - side, MAG_Y + side),
               (floor, floor + p.imu_mag_t))
    return accel + mag


def ring_rear(p: Params) -> Shape:
    """Lower half of the rear ring, with the arm that holds the focus servo on the knob's axis."""
    rear, _ = tube_ends(p)
    ring_x = ring_rear_x(p)
    knob_x, knob_z = rear - p.knob_behind_tube, -p.knob_below_axis
    ears = p.focus_horn_side + p.servo_flange_to_horn
    half_len = p.servo_hole_pitch_len / 2 + 6.5
    middle = knob_x - p.servo_axis_offset
    # The servo goes in with the coupler on its horn: the widest passes the plate and the beam.
    room = max(p.servo_width, p.servo_horn_od, p.focus_coupler_od) / 2 + 0.8
    beam_z0 = knob_z + room

    back = ring_x - RING_W / 2
    beam = span((middle - half_len, back), (30, ears), (beam_z0, -EAR_GAP / 2))
    side = ears - 1  # the left arm passes close by
    beam += span((back - 1, ring_x + RING_W / 2), (EAR_Y + 4.5, side), (beam_z0, -EAR_GAP / 2))
    front, low = middle + half_len, knob_z - room - 1.5
    plate = span((middle - half_len, front), (ears - SERVO_PLATE_T, ears), (low, beam_z0))
    # It prints standing on the ring's front, so everything that sticks out grows at 45 degrees.
    web = Polyline((front - 1, low), (front, low), (front + beam_z0 - low, beam_z0),
                   (front + beam_z0 - low, beam_z0 + 1), (front - 1, beam_z0 + 1), (front - 1, low))
    plate += at(0, side, 0, "-y") * extrude(make_face(web), SERVO_PLATE_T - 1)
    arm = beam + plate
    # Open end outward, the servo's case toward the rear.
    cut = at(knob_x, ears, knob_z, "+y") * Rot(0, 0, 180)
    passes = span((-room, room), (-room, room), (-SERVO_PLATE_T, 0))  # horn and coupler
    arm -= cut * (fasteners.servo_cutout(p, SERVO_PLATE_T) + passes)
    # The plate's web lies under the left ear, so that nut slides in from the ring's front face,
    # and the screw's end passes through the web.
    nut_top = -EAR_GAP / 2 - EAR_T + CAP_NUT_DEPTH
    slot = at(ring_x, EAR_Y, nut_top, "+z") * Rot(0, 0, -90) * fasteners.nut_slot("M4", RING_W)
    slot += at(ring_x, EAR_Y, 20, "+z") * fasteners.clearance_hole("M4", 40)
    return _ring_half(p, ring_x, upper=False, printed=DOWN_FRONT, joined=arm) + arm - slot


def switch_hole_z(p: Params) -> float:
    """Height of the focus switches' holes over the tube's axis, levers down.

    A roller rests on the draw tube and clicks a little before it is on top of the ridge.
    """
    return p.drawtube_ridge_od / 2 - RIDGE_CLICK + p.switch_trip


def focus_switch_spots(p: Params) -> dict[str, tuple[float, float]]:
    """Middle of the two switches' holes, x and z, when set as the guide says.

    The ridge at the draw tube's rear end pushes the rollers; elsewhere they rest on the thinner
    draw tube in front of it or the thinner eyepiece behind it. Drawn all the way in, the ridge's
    front edge stops at the focuser's rear end: it reaches the front roller just before. Drawn all
    the way out, the draw tube's rear end reaches the rear roller just before. So each switch is
    pressed only near its end. The rollers are behind the holes.
    """
    ridge_in = tube_ends(p)[0] - p.focus_barrel_len
    end_out = ridge_in - p.focus_travel - p.drawtube_ridge_len
    z = switch_hole_z(p)
    return {"rear": (end_out + SWITCH_EARLY + p.switch_roller_back, z),
            "front": (ridge_in - SWITCH_EARLY + p.switch_roller_back, z)}


def rail(p: Params) -> Shape:
    rear_x, front_x = ring_rear_x(p), ring_front_x(p)
    bar = finish.soften(span((rear_x - 8, front_x + 8), (-RAIL_W / 2, RAIL_W / 2),
                             (RAIL_Z0, RAIL_Z1)), (0, 0, 0))
    long = extrude(SlotCenterToCenter(10, fasteners.CLEARANCE["M4"]), -(RAIL_Z1 - RAIL_Z0))
    for y in (-FOOT_SCREW_Y, FOOT_SCREW_Y):
        bar -= at(rear_x, y, RAIL_Z1, "+z") * fasteners.clearance_hole("M4", RAIL_Z1 - RAIL_Z0)
        bar -= at(front_x - 1, y, RAIL_Z1, "+z") * long
    return bar


def cradle(p: Params) -> Shape:
    """U around the tube: the rail slides through its bottom, the axle screws' nuts sit in its sides."""
    play = FIT_SLIDE / 2
    body = finish.soften(span((CRADLE_X0, CRADLE_X1), (-CHEEK_Y1, CHEEK_Y1),
                              (CRADLE_Z0, CRADLE_Z1)), DOWN_FRONT)
    outline = Polyline((CRADLE_X0, CRADLE_Z1 - 1), (CRADLE_X1, CRADLE_Z1 - 1), (CRADLE_X1, -20),
                       (AXLE_BOSS_R, 0), (-AXLE_BOSS_R, 0), (CRADLE_X0, -20),
                       (CRADLE_X0, CRADLE_Z1 - 1))
    cheek = hull(make_face(outline), Circle(AXLE_BOSS_R))
    for y in (-CHEEK_Y0, CHEEK_Y1):
        body += at(0, y, 0, "-y") * extrude(cheek, CHEEK_Y1 - CHEEK_Y0)
    # The left cheek reaches the bearing in the left arm, as the sector does on the right.
    body += at(0, LEFT_CHEEK_Y1, 0, "-y") * extrude(cheek, LEFT_CHEEK_Y1 - CHEEK_Y1)
    cone = ARM_Y0 - 1 - LEFT_CHEEK_Y1
    body += at(0, LEFT_CHEEK_Y1, 0, "+y") * Cone(AXLE_BOSS_R, AXLE_BOSS_R - cone, cone, align=UP)
    body += at(0, ARM_Y0, 0, "+y") * Cylinder(BOSS_R, 2, align=DOWN)
    body -= span((CRADLE_X0, CRADLE_X1), (-RAIL_W / 2 - play, RAIL_W / 2 + play),
                 (RAIL_Z0 - play, RAIL_Z1 + play))
    for facing, y in (("-y", CHEEK_Y0), ("+y", -CHEEK_Y0)):  # open toward the tube
        body -= at(0, y, 0, facing) * fasteners.clearance_hole("M5", ARM_Y0 - CHEEK_Y0)
        body -= at(0, y, 0, facing) * fasteners.nut_pocket("M5", NUT_DEPTH)
    for x, z in SECTOR_SCREWS:
        body -= at(x, -CHEEK_Y1, z, "-y") * fasteners.insert_hole(p, "M3")
    for x in (CRADLE_X0 + 9, CRADLE_X1 - 9):  # screws from below press on the rail
        floor = at(x, 0, RAIL_Z0 - play, "+z")
        body -= floor * fasteners.nut_pocket("M4", 3.5)
        body -= floor * fasteners.clearance_hole("M4", 20)
    corner = Polyline((CRADLE_X1, CRADLE_Z0), (CRADLE_X1 - CRADLE_CORNER, CRADLE_Z0),
                      (CRADLE_X1, CRADLE_Z0 + CRADLE_CORNER), (CRADLE_X1, CRADLE_Z0))
    return body - at(0, CHEEK_Y1, 0, "-y") * extrude(make_face(corner), 2 * CHEEK_Y1)


_FOCUS = ("tube_od", "tube_straight_len", "knob_behind_tube", "knob_below_axis", "focus_horn_side",
          "focus_coupler_od", "servo_horn_od", "servo_width", "servo_len", "servo_flange_to_horn",
          "servo_axis_offset", "servo_hole_pitch_len", "servo_hole_pitch_width")
_CLAMP = {"M4x20": 2, "M4x25": 2, "M4 nut": 4}

register(PrintedPart("ring_front", ring_front, ("tube_od", "tube_straight_len", "tube_band_len"),
                     _CLAMP, DOWN_FRONT))
register(PrintedPart("cap_imu", cap_imu, (
    "tube_od", "tube_straight_len", "tube_band_len", "imu_accel_hole_pitch",
    "imu_mag_side", "insert_m3_od", "insert_m3_len"),
    {"M3 insert": 2, "M3x8 brass": 2}, DOWN_BACK))
register(PrintedPart("ring_rear", ring_rear, _FOCUS + ("insert_m3_od", "insert_m3_len"),
                     _CLAMP | {"M3x10 socket": 4, "M3 washer": 4, "M3 insert": 4},
                     DOWN_FRONT))
register(PrintedPart("cap", cap, (
    "tube_od", "tube_straight_len", "focus_rim_od", "focus_barrel_len", "focus_travel",
    "drawtube_ridge_od", "drawtube_ridge_len", "switch_width", "switch_hole_dia", "switch_hole_pitch", "switch_trip",
    "switch_roller_back"), {"M2x12": 4, "M2 nut": 4}, DOWN_FRONT))
register(PrintedPart("rail", rail, ("tube_straight_len", "tube_band_len")))
register(PrintedPart("cradle", cradle, ("tube_od", "insert_m3_od", "insert_m3_len"),
                     {"M5x30": 2, "M5 nut": 2, "M4x10": 2, "M4 nut": 2, "M3 insert": 4},
                     DOWN_FRONT))
