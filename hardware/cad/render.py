"""Draw shapes to a PNG without a display."""

from pathlib import Path

import numpy as np
from build123d import Shape
from PIL import Image

Color = tuple[int, int, int]


def _camera(azimuth: float, elevation: float) -> np.ndarray:
    """Rows: right, up, toward the viewer. The viewer stands at this azimuth and elevation."""
    az, el = np.radians([azimuth, elevation])
    toward = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    right = np.array([-np.sin(az), np.cos(az), 0.0])
    return np.array([right, np.cross(toward, right), toward])


def render(items: list[tuple[Shape, Color]], path: Path, azimuth: float, elevation: float,
           size: int = 900) -> None:
    """Orthographic view of all the shapes, scaled to fill the picture."""
    camera = _camera(azimuth, elevation)
    meshes = []
    for shape, color in items:
        vertices, triangles = shape.tessellate(0.3, 0.4)
        points = np.array([tuple(v) for v in vertices]) @ camera.T
        meshes.append((points[np.array(triangles)], np.array(color, dtype=float)))

    flat = np.concatenate([corners.reshape(-1, 3) for corners, _ in meshes])
    low, high = flat[:, :2].min(axis=0), flat[:, :2].max(axis=0)
    scale = 0.96 * size / (high - low).max()
    offset = size / 2 - scale * (low + high) / 2

    image = np.full((size, size, 3), 255.0)
    depth = np.full((size, size), -np.inf)
    light = np.array([0.35, 0.5, 0.79])
    for corners, color in meshes:
        normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
        lengths = np.linalg.norm(normals, axis=1)
        for corner, normal, length in zip(corners, normals, lengths):
            if length < 1e-9:
                continue
            _fill(image, depth, corner * [scale, scale, 1] + [*offset, 0],
                  color * (0.45 + 0.55 * abs(normal @ light) / length))
    Image.fromarray(image[::-1].astype(np.uint8)).save(path)


def _fill(image: np.ndarray, depth: np.ndarray, corner: np.ndarray, color: np.ndarray) -> None:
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
