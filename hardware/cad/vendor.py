"""Simple models of the bought and existing parts, for checking fits and clearances."""

from build123d import Box, Cylinder, GridLocations, Pos, Rot, Shape

from params import Params, tube_ends
from shapes import DOWN, UP


def _along_x(x0: float, x1: float, diameter: float) -> Shape:
    return Pos((x0 + x1) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(diameter / 2, x1 - x0)


def telescope(p: Params, focus: float = 0.5, camera_roll: float = 0) -> dict[str, Shape]:
    """The telescope in the tube frame. `focus` goes from 0 (drawn in) to 1 (drawn out)."""
    rear, front = tube_ends(p)
    barrel_end = rear - p.focus_barrel_len
    shift = (0.5 - focus) * p.focus_travel
    draw_end = rear - 131 + shift
    end = rear - p.rear_len + shift

    barrel = (_along_x(rear - 2, rear, p.focus_rim_od)
              + _along_x(barrel_end, rear - 2, p.focus_barrel_od)
              + Pos(barrel_end + 21, 0, p.focus_block_top / 2) * Box(42, 16, p.focus_block_top))
    knob = (Pos(rear - p.knob_behind_tube, -p.knob_side - p.knob_len / 2, -p.knob_below_axis)
            * Rot(90, 0, 0) * Cylinder(p.knob_od / 2, p.knob_len))
    prism = Pos(end + 23, 0, 0) * Box(46, 46, 46)
    camera = Pos(end + 23, 0, 0) * Cylinder(15, p.camera_height, align=UP)
    return {
        "tube": (_along_x(rear, front, p.tube_od)
                 + _along_x(front - p.tube_band_len, front, p.tube_band_od)),
        "front": _along_x(front, front + p.tube_front_len, p.tube_front_od),
        "focuser": barrel,
        "knob": knob,
        "drawtube": _along_x(draw_end, barrel_end + 20, p.drawtube_od),
        "eyepiece": Rot(camera_roll, 0, 0)
                    * (_along_x(end + 23, draw_end, p.eyepiece_od) + prism + camera),
    }


def stand_pipe(p: Params, length: float = 120) -> Shape:
    """Top of the stand pipe, its end at z = 0."""
    return Cylinder(p.pipe_od / 2, length, align=DOWN) - Cylinder(p.pipe_id / 2, length, align=DOWN)


def servo(p: Params) -> Shape:
    """Feedback 360. Output shaft on the z axis, horn face at z = 0, case below and toward +x."""
    flange_top = -p.servo_flange_to_horn
    case_top = flange_top + 9
    case = Pos(p.servo_axis_offset, 0, case_top) * Box(
        p.servo_len, p.servo_width, p.servo_height + case_top, align=DOWN)
    ears = Pos(p.servo_axis_offset, 0, flange_top) * Box(
        p.servo_flange_len, p.servo_width, p.servo_flange_t, align=DOWN)
    horn = Cylinder(p.servo_horn_od / 2, 3, align=DOWN) + Cylinder(4, -case_top, align=DOWN)
    holes = [Pos(p.servo_axis_offset, 0, 0) * spot * Cylinder(p.servo_hole_dia / 2, 100)
             for spot in GridLocations(p.servo_hole_pitch_len, p.servo_hole_pitch_width, 2, 2)]
    return case + (ears - holes) + horn


def bearing(p: Params, kind: str) -> Shape:
    """A ball bearing, axis on z, centered on the origin."""
    bore, od, width = (getattr(p, f"b{kind}_{name}") for name in ("id", "od", "w"))
    return Cylinder(od / 2, width) - Cylinder(bore / 2, width)


def esp32(p: Params) -> Shape:
    """Long side along x, USB port toward -x, resting on z = 0."""
    return Box(p.esp32_len, p.esp32_width, p.esp32_height, align=UP)


def battery(p: Params) -> Shape:
    """Long side along y, resting on z = 0."""
    return Box(p.battery_width, p.battery_len, p.battery_height, align=UP)


def switch(p: Params) -> Shape:
    """KW12-3 body without lever and pins, long side along x, lever side at z = 0."""
    body = Box(p.switch_len, p.switch_width, p.switch_height, align=DOWN)
    for side in (-1, 1):
        hole = Pos(side * p.switch_hole_pitch / 2, 0, -p.switch_hole_from_top) * Rot(90, 0, 0)
        body -= hole * Cylinder(p.switch_hole_dia / 2, 2 * p.switch_width)
    return body
