import pytest
from build123d import GeomType

import vendor


def cylinder_axis(shape, radius):
    """Position of the axis of the first cylindrical face with this radius."""
    for face in shape.faces().filter_by(GeomType.CYLINDER):
        if abs(face.radius - radius) < 1e-6:
            return face.axis_of_rotation.position
    raise AssertionError(f"no cylinder of radius {radius}")


def test_focus_knob_is_where_v2_has_it(p):
    position = cylinder_axis(vendor.telescope(p)["knob"], p.knob_od / 2)
    assert position.X == pytest.approx(45 - 181.4 / 2 - 31.3)
    assert position.Z == pytest.approx(-19.8)


def test_straight_tube_sits_ahead_of_the_axle(p):
    box = vendor.telescope(p)["tube"].bounding_box()
    assert (box.min.X, box.max.X) == pytest.approx((-45.7, 135.7), abs=1e-3)


def test_rear_end_moves_by_the_focus_travel(p):
    near = vendor.telescope(p, focus=0)["eyepiece"].bounding_box().min.X
    far = vendor.telescope(p, focus=1)["eyepiece"].bounding_box().min.X
    assert abs(near - far) == pytest.approx(p.focus_travel)
    assert (near + far) / 2 == pytest.approx(-45.7 - p.rear_len, abs=0.01)


def test_camera_points_up_until_rolled(p):
    assert vendor.telescope(p)["eyepiece"].bounding_box().max.Z == pytest.approx(91, abs=0.01)
    rolled = vendor.telescope(p, camera_roll=90)["eyepiece"].bounding_box()
    assert rolled.max.Z < 30


def test_servo_hangs_below_its_horn(p):
    box = vendor.servo(p).bounding_box()
    assert box.max.Z == pytest.approx(0, abs=1e-6)
    assert box.min.Z == pytest.approx(-45.6)
    # The output shaft is nearer one end; the other end reaches further along +x.
    assert box.max.X == pytest.approx(10.1 + 54.4 / 2)


@pytest.mark.parametrize("kind, od, width", [("624", 13, 5), ("685", 11, 5)])
def test_bearing_size(p, kind, od, width):
    size = vendor.bearing(p, kind).bounding_box().size
    assert (size.X, size.Z) == pytest.approx((od, width), abs=1e-6)
