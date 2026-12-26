"""Draw shapes to a PNG without a display."""

from pathlib import Path

import numpy as np
from build123d import Shape, Vector
from PIL import Image, ImageDraw, ImageFont

Color = tuple[int, int, int]
Item = tuple[Shape, Color]


def _camera(azimuth: float, elevation: float) -> np.ndarray:
    """Rows: right, up, toward the viewer. The viewer stands at this azimuth and elevation."""
    az, el = np.radians([azimuth, elevation])
    toward = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    right = np.array([-np.sin(az), np.cos(az), 0.0])
    return np.array([right, np.cross(toward, right), toward])


class Drawing:
    """Orthographic view of the shapes, scaled so that those in `fit` (or all) fill the picture."""

    def __init__(self, items: list[Item], azimuth: float, elevation: float, size: int = 900,
                 fit: list[Shape] | None = None, margin: float = 0.02):
        self.size = size
        self._camera = _camera(azimuth, elevation)
        meshes = [(self._corners(shape), np.array(color, dtype=float)) for shape, color in items]

        framed = [self._corners(shape) for shape in fit] if fit else [mesh for mesh, _ in meshes]
        flat = np.concatenate([corners.reshape(-1, 3) for corners in framed])
        low, high = flat[:, :2].min(axis=0), flat[:, :2].max(axis=0)
        self._scale = (1 - 2 * margin) * size / (high - low).max()
        self._offset = size / 2 - self._scale * (low + high) / 2

        self._image = np.full((size, size, 3), 255.0)
        self._depth = np.full((size, size), -np.inf)
        self.owner = np.full((size, size), -1)  # which item each pixel shows, from the bottom up
        light = np.array([0.35, 0.5, 0.79])
        for number, (corners, color) in enumerate(meshes):
            normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            for corner, normal, length in zip(corners, normals, lengths):
                if length < 1e-9:
                    continue
                _fill(self._image, self._depth, self.owner,
                      corner * [self._scale, self._scale, 1] + [*self._offset, 0],
                      color * (0.45 + 0.55 * abs(normal @ light) / length), number)

    def _corners(self, shape: Shape) -> np.ndarray:
        vertices, triangles = shape.tessellate(0.3, 0.4)
        return (np.array([tuple(v) for v in vertices]) @ self._camera.T)[np.array(triangles)]

    def spot(self, point: Vector) -> tuple[float, float]:
        """Where a point is in the picture, counted from the upper left corner."""
        x, y = (self._camera @ np.array(tuple(point)))[:2] * self._scale + self._offset
        return x, self.size - y

    def outline(self, reach: float = 6.0) -> None:
        """Dark lines around the items and where something is far behind its neighbor."""
        edge = np.zeros(self.owner.shape, dtype=bool)
        depth = np.where(np.isfinite(self._depth), self._depth, -1e6)
        for axis in (0, 1):
            edge |= self.owner != np.roll(self.owner, 1, axis)
            edge |= np.abs(depth - np.roll(depth, 1, axis)) > reach
        edge[0], edge[:, 0] = False, False  # compared with the far side of the picture
        self._image[edge] *= 0.35

    def image(self) -> Image.Image:
        return Image.fromarray(self._image[::-1].astype(np.uint8))


def render(items: list[Item], path: Path, azimuth: float, elevation: float,
           size: int = 900) -> None:
    Drawing(items, azimuth, elevation, size).image().save(path)


def add_labels(image: Image.Image, spots: list[tuple[int, tuple[float, float]]],
               busy: np.ndarray) -> None:
    """Numbers in circles next to what they name, with a line to it.

    `busy` marks the pixels, from the top down, that a circle should not cover.
    """
    draw = ImageDraw.Draw(image)
    radius = image.width // 48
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


def _fill(image: np.ndarray, depth: np.ndarray, owner: np.ndarray, corner: np.ndarray,
          color: np.ndarray, number: int) -> None:
    """Draw one triangle where it is nearer than what is already there."""
    size = len(depth)
    x0, y0 = np.clip(np.floor(corner[:, :2].min(axis=0)).astype(int), 0, size)
    x1, y1 = np.clip(np.ceil(corner[:, :2].max(axis=0)).astype(int) + 1, 0, size)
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
    image[y0:y1, x0:x1][drawn] = color
    owner[y0:y1, x0:x1][drawn] = number
