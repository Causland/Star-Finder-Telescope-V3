"""Finds plastic that a printer would have to lay over air.

A part is cut into layers, and each layer is compared with the one below it. What sticks out by
more than a layer's slope is either a bridge, held at both ends, or an overhang.
"""

from dataclasses import dataclass
from math import cos, pi, sin

import numpy as np
from build123d import Shape
from scipy import ndimage

from fasteners import LAYER

PIXEL = LAYER  # so that a slope of 45 degrees moves by one pixel a layer
DIRECTIONS = [(cos(pi * i / 12), sin(pi * i / 12)) for i in range(12)]
NEIGHBORS = np.ones((3, 3), bool)
SMALLEST = 0.7  # mm; what sticks out less than this is only a steep slope


@dataclass(frozen=True)
class Unsupported:
    """One patch of a layer with nothing under it, in mm."""
    spot: tuple[float, float, float]  # its middle, in the part's print position
    area: float
    bridge: float  # longest strand held at both ends
    overhang: float  # how far the rest reaches from what holds it
    floating: bool  # starts in mid-air


def layers(shape: Shape) -> tuple[np.ndarray, np.ndarray]:
    """Which pixels of each layer are plastic, as [layer, y, x], and the first pixel's place."""
    points, faces = shape.tessellate(0.02, 0.2)
    corners = np.array([tuple(point) for point in points])[np.array(faces)]
    low, high = corners.min(axis=(0, 1)), corners.max(axis=(0, 1))
    origin = low - [2 * PIXEL - 0.0137, 2 * PIXEL - 0.0071, 0]  # pixels stay off straight edges
    across, deep, tall = (np.ceil((high - low) / [PIXEL, PIXEL, LAYER] - 1e-6).astype(int)
                          + [4, 4, 0])
    # Every surface that a vertical line crosses turns plastic into air or back.
    crossed = np.zeros((tall + 1, deep, across), bool)
    for a, b, c in corners:
        size = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
        if abs(size) < 1e-9:
            continue
        flat = np.array([a[:2], b[:2], c[:2]])
        first = np.ceil((flat.min(axis=0) - origin[:2]) / PIXEL).astype(int)
        last = np.floor((flat.max(axis=0) - origin[:2]) / PIXEL).astype(int)
        if (last < first).any():
            continue
        x = origin[0] + PIXEL * np.arange(first[0], last[0] + 1)[None, :]
        y = origin[1] + PIXEL * np.arange(first[1], last[1] + 1)[:, None]
        u = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / size
        v = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / size
        rows, columns = np.nonzero((u >= 0) & (v >= 0) & (u + v <= 1))
        z = (a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]))[rows, columns]
        level = np.clip(np.ceil((z - low[2]) / LAYER - 0.5), 0, tall).astype(int)
        np.logical_xor.at(crossed, (level, rows + first[1], columns + first[0]), True)
    return np.logical_xor.accumulate(crossed, axis=0)[:-1], origin


def _strands(layer: np.ndarray, below: np.ndarray, rows: np.ndarray, columns: np.ndarray,
             direction: tuple[float, float]) -> np.ndarray:
    """Length of the straight strand through each pixel; infinite if an end hangs free."""
    total = np.zeros(len(rows))
    for sign in (1, -1):
        length = np.full(len(rows), np.inf)
        going = np.arange(len(rows))
        for step in range(1, max(layer.shape)):
            y = np.rint(rows[going] + sign * step * direction[1]).astype(int)
            x = np.rint(columns[going] + sign * step * direction[0]).astype(int)
            held = below[y, x]  # the margin around a layer is empty, so y and x stay inside
            length[going[held]] = step * PIXEL
            going = going[layer[y, x] & ~held]
            if not len(going):
                break
        total += length
    return total


def _patch(layer: np.ndarray, below: np.ndarray, rows: np.ndarray, columns: np.ndarray,
           away: np.ndarray) -> tuple[float, float]:
    """Bridge and overhang of a patch. A slicer lays all its strands in one direction."""
    best = None
    for direction in DIRECTIONS:
        strands = _strands(layer, below, rows, columns, direction)
        free = ~np.isfinite(strands)
        bridge = float(strands[~free].max(initial=0))
        found = free.sum(), bridge, float(away[free].max(initial=0))
        best = min(best or found, found)
    return best[1], best[2]


def unsupported(shape: Shape) -> list[Unsupported]:
    """Everything that a part, standing as it prints, lays over air."""
    solid, origin = layers(shape)
    found = []
    for number in range(1, len(solid)):
        layer, below = solid[number], solid[number - 1]
        patches, count = ndimage.label(layer & ~ndimage.binary_dilation(below, NEIGHBORS),
                                       NEIGHBORS)
        if not count:
            continue
        away = ndimage.distance_transform_edt(~below) * PIXEL
        pieces, _ = ndimage.label(layer, NEIGHBORS)
        for patch, box in enumerate(ndimage.find_objects(patches), 1):
            rows, columns = np.nonzero(patches[box] == patch)
            rows, columns = rows + box[0].start, columns + box[1].start
            reach = away[rows, columns]
            floating = not below[pieces == pieces[rows[0], columns[0]]].any()
            if reach.max() < SMALLEST and not floating:
                continue
            bridge, overhang = ((0.0, float(reach.max())) if floating
                                else _patch(layer, below, rows, columns, reach))
            x, y = origin[:2] + PIXEL * np.array([columns.mean(), rows.mean()])
            found.append(Unsupported((round(x, 1), round(y, 1), round(number * LAYER, 1)),
                                     round(len(rows) * PIXEL ** 2, 1), round(bridge, 1),
                                     round(overhang, 1), floating))
    return found
