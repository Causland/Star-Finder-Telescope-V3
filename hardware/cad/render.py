"""Draw shapes to a PNG without a display."""

from collections.abc import Iterable
from copy import copy
from pathlib import Path

import numpy as np
from build123d import Shape
from PIL import Image, ImageDraw, ImageFont

Color = tuple[int, int, int]


def _camera(azimuth: float, elevation: float) -> np.ndarray:
    """Rows: right, up, toward the viewer. The viewer stands at this azimuth and elevation."""
    az, el = np.radians([azimuth, elevation])
    toward = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    right = np.array([-np.sin(az), np.cos(az), 0.0])
    return np.array([right, np.cross(toward, right), toward])


def mesh_of(shape: Shape) -> np.ndarray:
    """The shape's triangles: number, corner, x y z."""
    vertices, triangles = shape.tessellate(0.3, 0.4)
    return np.array([tuple(v) for v in vertices])[np.array(triangles)]


class Canvas:
    """Orthographic view that shapes are added to one by one; colors are chosen at the end."""

    def __init__(self, view: tuple[float, float], size: tuple[int, int], fit: list[np.ndarray],
                 margin: float = 0.02):
        """`view` is where the viewer stands: azimuth, elevation. The meshes in `fit` fill the
        picture, whose size is width, height."""
        self._camera = _camera(*view)
        flat = np.concatenate([mesh.reshape(-1, 3) for mesh in fit]) @ self._camera.T
        low, high = flat[:, :2].min(axis=0), flat[:, :2].max(axis=0)
        room = np.array(size) * (1 - 2 * margin)
        self.scale = (room / np.maximum(high - low, 1e-6)).min()  # pixels per mm
        self._offset = np.array(size) / 2 - self.scale * (low + high) / 2
        self.size = size
        self._shade = np.ones(size[::-1])
        self._depth = np.full(size[::-1], -np.inf)
        self._owner = np.full(size[::-1], -1)

    def copy(self) -> "Canvas":
        other = copy(self)
        other._shade, other._depth, other._owner = (
            self._shade.copy(), self._depth.copy(), self._owner.copy())
        return other

    def add(self, mesh: np.ndarray, number: int) -> None:
        light = np.array([0.35, 0.5, 0.79])
        corners = mesh @ self._camera.T
        normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
        lengths = np.linalg.norm(normals, axis=1)
        corners = corners * [self.scale, self.scale, 1] + [*self._offset, 0]
        # Leave out what faces away or lies outside the picture.
        low, high = corners.min(axis=1), corners.max(axis=1)
        seen = ((normals[:, 2] > 0) & (high[:, 0] > 0) & (low[:, 0] < self.size[0])
                & (high[:, 1] > 0) & (low[:, 1] < self.size[1]))
        corners, normals, lengths = corners[seen], normals[seen], lengths[seen]
        for corner, normal, length in zip(corners, normals, lengths):
            if length > 1e-9:
                shade = 0.45 + 0.55 * abs(normal @ light) / length
                _fill(self._shade, self._depth, self._owner, corner, shade, number)

    def spot(self, point: Iterable[float]) -> np.ndarray:
        """Where a point is in the picture, counted from the upper left corner."""
        x, y = (self._camera @ np.array(tuple(point)))[:2] * self.scale + self._offset
        return np.array([x, self.size[1] - y])

    def toward(self, way: Iterable[float]) -> float:
        """1 if a direction points at the viewer, -1 if it points away."""
        return float(self._camera[2] @ np.array(tuple(way)))

    @property
    def owner(self) -> np.ndarray:
        """The number of what each pixel shows, -1 for nothing; rows from the top down."""
        return self._owner[::-1]

    def image(self, colors: dict[int, Color], outline: float = 0) -> Image.Image:
        """With `outline`, dark lines around the shapes and where the depth jumps this much."""
        table = np.full((max(colors) + 2, 3), 255.0)  # the last one is the background
        for number, color in colors.items():
            table[number] = color
        picture = table[self._owner] * self._shade[..., None]
        if outline:
            edge = np.zeros(self._owner.shape, dtype=bool)
            depth = np.where(np.isfinite(self._depth), self._depth, -1e6)
            for axis in (0, 1):
                edge |= self._owner != np.roll(self._owner, 1, axis)
                edge |= np.abs(depth - np.roll(depth, 1, axis)) > outline
            edge[0], edge[:, 0] = False, False  # compared with the far side of the picture
            picture[edge] *= 0.35
        return Image.fromarray(picture[::-1].astype(np.uint8))


def render(items: list[tuple[Shape, Color]], path: Path, azimuth: float, elevation: float,
           size: int = 900) -> None:
    """All the shapes, filling a square picture."""
    meshes = [mesh_of(shape) for shape, _ in items]
    canvas = Canvas((azimuth, elevation), (size, size), meshes)
    for number, mesh in enumerate(meshes):
        canvas.add(mesh, number)
    canvas.image({number: color for number, (_, color) in enumerate(items)}).save(path)


def add_labels(image: Image.Image, spots: list[tuple[int, tuple[float, float]]],
               busy: np.ndarray) -> None:
    """Numbers in circles next to what they name, with a line to it.

    `busy` marks the pixels, from the top down, that a circle should not cover.
    """
    draw = ImageDraw.Draw(image)
    radius = image.width // 36
    font = ImageFont.load_default(radius * 1.35)
    taken: list[tuple[float, float]] = []
    for number, (x, y) in spots:
        best = None
        for distance in (2.2, 3.2, 4.5, 6, 8):
            for angle in np.radians(range(0, 360, 30)):
                cx, cy = x + distance * radius * np.cos(angle), y + distance * radius * np.sin(angle)
                if not all(radius < c < image.width - radius for c in (cx, cy)):
                    continue
                if any(np.hypot(cx - tx, cy - ty) < 2.4 * radius for tx, ty in taken):
                    continue
                r = int(radius)
                under = busy[int(cy) - r:int(cy) + r, int(cx) - r:int(cx) + r].mean()
                cost = 6 * under + 0.12 * distance
                if best is None or cost < best[0]:
                    best = cost, cx, cy
        _, cx, cy = best
        taken.append((cx, cy))
        draw.line((x, y, cx, cy), fill=(20, 20, 20), width=max(2, radius // 8))
        draw.ellipse((cx - radius, cy - radius, cx + radius, cy + radius), fill=(255, 255, 255),
                     outline=(20, 20, 20), width=max(2, radius // 8))
        draw.text((cx, cy), str(number), fill=(20, 20, 20), font=font, anchor="mm")


def _fill(shades: np.ndarray, depth: np.ndarray, owner: np.ndarray, corner: np.ndarray,
          shade: float, number: int) -> None:
    """Draw one triangle where it is nearer than what is already there."""
    height, width = depth.shape
    x0, y0 = np.clip(np.floor(corner[:, :2].min(axis=0)).astype(int), 0, (width, height))
    x1, y1 = np.clip(np.ceil(corner[:, :2].max(axis=0)).astype(int) + 1, 0, (width, height))
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = corner
    area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    if abs(area) < 1e-9 or x0 >= x1 or y0 >= y1:
        return
    y, x = np.mgrid[y0:y1, x0:x1] + 0.5
    v = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / area
    w = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / area
    z = az + v * (bz - az) + w * (cz - az)
    window = depth[y0:y1, x0:x1]
    drawn = (v >= 0) & (w >= 0) & (v + w <= 1) & (z > window)
    window[drawn] = z[drawn]
    shades[y0:y1, x0:x1][drawn] = shade
    owner[y0:y1, x0:x1][drawn] = number
