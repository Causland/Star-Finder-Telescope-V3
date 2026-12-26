from build123d import Box, Pos
from PIL import Image

from render import render

RED, BLUE = (220, 40, 40), (40, 40, 220)


def dominant(pixel):
    return max(range(3), key=lambda i: pixel[i])


def test_near_shape_hides_the_far_one(tmp_path):
    near, far = Pos(50, 0, 0) * Box(10, 10, 10), Box(10, 40, 40)
    path = tmp_path / "a.png"
    # Azimuth 0, elevation 0 looks from +x toward the origin.
    render([(far, BLUE), (near, RED)], path, azimuth=0, elevation=0, size=200)
    image = Image.open(path).convert("RGB")
    assert dominant(image.getpixel((100, 100))) == 0
    assert dominant(image.getpixel((100, 30))) == 2
    assert image.getpixel((2, 2)) == (255, 255, 255)


def test_left_is_on_the_right_when_seen_from_the_front(tmp_path):
    path = tmp_path / "b.png"
    render([(Pos(0, 50, 0) * Box(20, 20, 20), RED), (Pos(0, -50, 0) * Box(20, 20, 20), BLUE)],
           path, azimuth=0, elevation=0, size=200)
    image = Image.open(path).convert("RGB")
    assert dominant(image.getpixel((180, 100))) == 0
    assert dominant(image.getpixel((20, 100))) == 2
