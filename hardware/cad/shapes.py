"""Helpers for building shapes."""

from build123d import Align, Box, Location, Pos, Rot, Shape

UP = (Align.CENTER, Align.CENTER, Align.MIN)  # stands on z = 0
DOWN = (Align.CENTER, Align.CENTER, Align.MAX)  # hangs from z = 0

Range = tuple[float, float]


def span(x: Range, y: Range, z: Range) -> Shape:
    """A box between two values on each axis."""
    center = Pos(*(sum(pair) / 2 for pair in (x, y, z)))
    return center * Box(*(pair[1] - pair[0] for pair in (x, y, z)))


_TURN = {"+x": (0, 90, 0), "-x": (0, -90, 0), "+y": (-90, 0, 0), "-y": (90, 0, 0),
         "+z": (0, 0, 0), "-z": (180, 0, 0)}


def at(x: float, y: float, z: float, facing: str) -> Location:
    """Puts a cutter's open end at a point of a surface that faces this way."""
    return Pos(x, y, z) * Rot(*_TURN[facing])
