"""Finishing touches: rounded outlines, softened edges and the recessed mark.

Parts finish their blank before cutting holes, pockets and openings, so that every fit stays sharp
and a size change can't make a fillet fail on a complicated shape.
"""

from collections.abc import Callable
from math import pi
from pathlib import Path

from build123d import (Circle, Edge, Location, Pos, Rot, Shape, Sketch, Text, Vector, chamfer, extrude,
                       fillet)

SOFT = 1.0  # mm, outside edges
CORNER = 4.0  # mm, free corners of outlines
MARK_FONT = Path(__file__).parents[2] / "ground/ground-ui/assets/fonts/Orbitron.ttf"
_FLAT = 1e-4


def round_corners(sketch: Sketch, radius: float = CORNER,
                  keep: Callable[[Vector], bool] = lambda v: True) -> Sketch:
    """Rounds the outside corners of a flat outline that `keep` accepts. Rounding an inside
    corner would add material where something else may go."""
    def outside(v: Vector) -> bool:
        return (sketch & Pos(v) * Circle(0.1)).area < 0.5 * pi * 0.1 ** 2
    return fillet([v for v in sketch.vertices() if outside(Vector(v)) and keep(Vector(v))],
                  radius)


def soften(shape: Shape, rotation: tuple[float, float, float],
           which: Callable[[Edge], bool] = lambda e: True, size: float = SOFT) -> Shape:
    """Softens the edges `which` accepts: fillets, except 45 degree chamfers on the bed.

    `rotation` is the part's print rotation; the face lowest after it lies on the bed, and a
    fillet along its edges would print over air.
    """
    down = (Rot(*rotation).inverse() * Pos(0, 0, -1)).position
    bed = max(Vector(v).dot(down) for v in shape.vertices())

    def on_bed(edge: Edge) -> bool:
        points = [Vector(v) for v in edge.vertices()] + [edge.position_at(0.5)]
        return all(point.dot(down) > bed - _FLAT for point in points)

    beside: dict[Edge, list] = {}
    for face in shape.faces():
        for edge in face.edges():
            beside.setdefault(edge, []).append(face)

    def convex(edge: Edge) -> bool:
        """Material on one side only: a fillet in an inside corner would add some."""
        faces = beside[edge]
        if len(faces) < 2 or faces[0].is_same(faces[1]):
            return False  # a seam, already smooth
        middle = edge.position_at(0.5)
        first, second = (face.normal_at(middle) for face in faces[:2])
        if (first - second).length < 1e-3:
            return False  # the faces meet smoothly
        return not shape.is_inside(middle + 0.01 * (first - second).normalized())

    chosen = [e for e in shape.edges() if which(e) and convex(e)]
    rounded = [e for e in chosen if not on_bed(e)]
    flat = [e for e in chosen if on_bed(e)]
    if rounded:
        shape = fillet(rounded, size)
        # The fillets trimmed the bed's edges: take them again, from the same spots.
        middles = [e.position_at(0.5) for e in flat]
        flat = [e for e in shape.edges() if on_bed(e)
                and any(e.distance_to(m) < size for m in middles)]
    # A little smaller than the fillets, whose round ends it would otherwise cut to nothing.
    return chamfer(flat, 0.8 * size) if flat else shape


def engraving(text: str, place: Location, height: float, depth: float) -> Shape:
    """The letters to cut out of a face: centered on `place`, capitals `height` tall, `depth`
    deep, `place`'s x along the line of text and its z out of the face."""
    probe = Text(text, 10, font_path=str(MARK_FONT))
    letters = Text(text, 10 * height / probe.bounding_box().size.Y, font_path=str(MARK_FONT))
    return place * extrude(letters, depth, dir=(0, 0, -1))
