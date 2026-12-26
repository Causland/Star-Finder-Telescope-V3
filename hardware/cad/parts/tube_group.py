"""Everything that tilts with the telescope: rings, rail and cradle. Drawn in the tube frame."""

from build123d import Circle, Pos, Rectangle, Sketch

from params import LINER_T, RAIL_Z1, Params

WALL = 6.0
EAR_T = 8.5  # each of the two ears a clamping screw pulls together
EAR_GAP = 1.0
EAR_Y = 39.7  # clamping screw, left and right of the tube
FOOT_W = 36.0


def ring_radius(p: Params) -> float:
    return p.tube_od / 2 + LINER_T


def ring_profile(p: Params) -> Sketch:
    """Both halves of a tube ring seen from the front: x is left, y is up, tube at the origin."""
    inside = ring_radius(p)
    outer = Circle(inside + WALL)
    ears = Rectangle(2 * EAR_Y + 11, 2 * EAR_T + EAR_GAP)
    foot_h = -RAIL_Z1 - inside / 2
    foot = Pos(0, RAIL_Z1 + foot_h / 2) * Rectangle(FOOT_W, foot_h)
    split = Rectangle(200, EAR_GAP)
    return outer + ears + foot - Circle(inside) - split
