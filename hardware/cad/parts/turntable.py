"""The azimuth axis: turntable, its gear and track, and the base on the stand. Mount frame."""

from build123d import Circle, Pos, Rectangle, Sketch

from params import FIT_SLIDE, Params

COLLAR_WALL = 7.0
COLLAR_GAP = 3.0
COLLAR_EAR_T = 9.0
COLLAR_EAR_LEN = 16.0


def collar_radius(p: Params) -> float:
    return (p.pipe_od + FIT_SLIDE) / 2


def collar_screw_x(p: Params) -> float:
    return collar_radius(p) + COLLAR_WALL + COLLAR_EAR_LEN / 2


def collar_profile(p: Params) -> Sketch:
    """The clamp around the stand pipe from above, cut open toward +x between two ears."""
    inside = collar_radius(p)
    outer = inside + COLLAR_WALL
    ears = Pos(outer + COLLAR_EAR_LEN / 2 - 3) * Rectangle(  # overlaps the ring by 6
        COLLAR_EAR_LEN + 6, 2 * COLLAR_EAR_T + COLLAR_GAP)
    gap = Pos(50) * Rectangle(100, COLLAR_GAP)
    return Circle(outer) + ears - Circle(inside) - gap
