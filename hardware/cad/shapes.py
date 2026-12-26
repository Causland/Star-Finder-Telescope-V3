"""Helpers for building shapes."""

from build123d import Align, Box, Pos, Shape

UP = (Align.CENTER, Align.CENTER, Align.MIN)  # stands on z = 0
DOWN = (Align.CENTER, Align.CENTER, Align.MAX)  # hangs from z = 0

Range = tuple[float, float]


def span(x: Range, y: Range, z: Range) -> Shape:
    """A box between two values on each axis."""
    center = Pos(*(sum(pair) / 2 for pair in (x, y, z)))
    return center * Box(*(pair[1] - pair[0] for pair in (x, y, z)))
