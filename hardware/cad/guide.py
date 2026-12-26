"""Draw hardware/ASSEMBLY.pdf, the assembly booklet, from the list of steps.

    .venv/bin/python guide.py                # the whole booklet, in a few minutes
    .venv/bin/python guide.py fork "arm left"   # only these steps, as pictures in out/booklet/

Screws are drawn in their real size when it is printed on A4 without scaling. CAD_JOBS sets how
many steps are drawn at once.
"""

import os
import sys
from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass
from functools import cache
from hashlib import sha256
from itertools import islice
from math import cos, pi, sin
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import Cylinder, Pos, Rot, Shape
from PIL import Image, ImageDraw, ImageFont, PdfParser

import guide_text as words
from assembly import balancing_slide, box_gap, build
from details import insert_shape, nut_shape, screw_shape
from export import hardware_totals
from fasteners import CLEARANCE, KIT, TO_BUY, WASHER
from guide_text import PANELS, VIEWS, Panel
from params import Params, load
from parts import PARTS
from render import Canvas, Color, add_labels, mesh_of
from steps import BY_KEY, STEPS, Add, Piece, built, names, pieces, sequence

BOOKLET = Path(__file__).parent.parent / "ASSEMBLY.pdf"
SCRATCH = Path(__file__).with_name("out") / "booklet"

DPI = 150
PAGE = 1240, 1754  # A4
MM = DPI / 25.4  # pixels for a millimeter in real size
SHARP = 2  # everything is drawn this much bigger and then shrunk, for smooth edges
EDGE = 50
BAND = 120  # height of the title on top of a page
PANEL = PAGE[0] - 2 * EDGE, (PAGE[1] - BAND - 70) // 2
BOX = 190  # height of the parts box

THERE: Color = (222, 222, 226)
PRINTED: Color = (243, 146, 62)
OTHER: Color = (84, 146, 214)  # bought parts
SMALL: Color = (214, 56, 66)  # screws, nuts and inserts
UNIT: Color = (112, 190, 154)  # built in an earlier step
INK, PALE, BOX_FILL = (30, 30, 34), (120, 120, 128), (226, 239, 250)
ARROW, WARN = (20, 130, 60), (214, 40, 40)

PRINTED_NAMES = {part.name for part in PARTS}
CHAPTERS = [*(step.key for step in STEPS), "adjust"]
TITLES = {step.key: step.title for step in STEPS} | {"adjust": "Adjust it"}
NUMBER = {key: number for number, key in enumerate(CHAPTERS, 1)}


# --- Drawing by hand -----------------------------------------------------------------------------

def _font(size: float) -> ImageFont.FreeTypeFont:
    return ImageFont.load_default(size * SHARP)


def _write(pen: ImageDraw.ImageDraw, spot: tuple[float, float], text: str, size: float,
           color: Color = INK, anchor: str = "la", bold: bool = False) -> None:
    pen.text(spot, text, fill=color, font=_font(size), anchor=anchor,
             stroke_width=round(size * SHARP / 28) if bold else 0, stroke_fill=color)


def _wrap(text: str, size: float, width: float) -> list[str]:
    lines = [""]
    for word in text.split():
        longer = f"{lines[-1]} {word}".strip()
        if _font(size).getlength(longer) > width and lines[-1]:
            lines.append(word)
        else:
            lines[-1] = longer
    return lines


def _sheet(size: tuple[int, int]) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    image = Image.new("RGB", (size[0] * SHARP, size[1] * SHARP), "white")
    return image, ImageDraw.Draw(image)


def _shrink(image: Image.Image) -> Image.Image:
    return image.resize((image.width // SHARP, image.height // SHARP), Image.Resampling.LANCZOS)


def _arrow(pen: ImageDraw.ImageDraw, start: np.ndarray, end: np.ndarray, width: float) -> None:
    long = np.hypot(*(end - start))
    if long < 2 * width:
        return
    along = (end - start) / long
    side = np.array([-along[1], along[0]])
    head = min(3.2 * width, 0.6 * long)
    neck = end - along * head
    for extra, color in ((width * 0.7, (255, 255, 255)), (0, ARROW)):
        half, wide = width / 2 + extra, head * 0.55 + extra
        tip = end + along * extra * 1.4
        pen.polygon([tuple(point) for point in (
            start + side * half, neck + side * half, neck + side * wide - along * extra, tip,
            neck - side * wide - along * extra, neck - side * half, start - side * half)],
            fill=color)


def _icon(pen: ImageDraw.ImageDraw, x: float, y: float, size: float, kind: str) -> None:
    """A square picture of a tool, its upper left corner at x, y."""
    def at(*pairs: float) -> list[tuple[float, float]]:
        return [(x + size * a, y + size * b) for a, b in zip(pairs[::2], pairs[1::2])]

    thick = max(2, round(size * 0.07))
    if kind == "stop":
        pen.polygon(at(0.5, 0.06, 0.96, 0.9, 0.04, 0.9), fill=WARN)
        pen.polygon(at(0.5, 0.24, 0.8, 0.8, 0.2, 0.8), fill=(255, 255, 255))
        pen.line(at(0.5, 0.38, 0.5, 0.6), fill=INK, width=thick)
        pen.ellipse(at(0.46, 0.66, 0.54, 0.74), fill=INK)
        return
    pen.rounded_rectangle(at(0, 0, 1, 1), radius=size * 0.16, outline=INK, width=max(2, thick // 2),
                          fill=(255, 255, 255))
    if kind in ("driver", "small driver"):
        s = 1.0 if kind == "driver" else 0.68
        pen.line(at(0.5, 0.5, 0.5 - 0.3 * s, 0.5 + 0.3 * s), fill=PALE, width=round(thick * s))
        pen.line(at(0.5 + 0.32 * s, 0.5 - 0.32 * s, 0.5, 0.5), fill=WARN, width=round(3 * thick * s))
        pen.line(at(0.12, 0.8, 0.28, 0.8), fill=INK, width=thick // 2)
        pen.line(at(0.2, 0.72, 0.2, 0.88), fill=INK, width=thick // 2)
    elif kind == "hex":
        pen.line(at(0.14, 0.24, 0.8, 0.24, 0.8, 0.52), fill=INK, width=round(1.4 * thick),
                 joint="curve")
        pen.polygon([(x + size * (0.36 + 0.2 * cos(a * pi / 3)), y + size * (0.64 + 0.2 * sin(
            a * pi / 3))) for a in range(6)], fill=INK)
    elif kind == "iron":
        pen.line(at(0.86, 0.14, 0.56, 0.44), fill=(60, 90, 200), width=3 * thick)
        pen.line(at(0.56, 0.44, 0.34, 0.66), fill=PALE, width=round(1.4 * thick))
        pen.polygon(at(0.38, 0.7, 0.3, 0.62, 0.2, 0.8), fill=WARN)
    elif kind in ("glue", "lock"):
        color = (70, 150, 220) if kind == "glue" else (150, 70, 190)
        pen.polygon(at(0.5, 0.14, 0.7, 0.52, 0.3, 0.52), fill=color)
        pen.ellipse(at(0.27, 0.42, 0.73, 0.88), fill=color)
        if kind == "lock":
            pen.rectangle(at(0.4, 0.62, 0.6, 0.78), fill=(255, 255, 255))
            pen.arc(at(0.42, 0.5, 0.58, 0.72), 180, 360, fill=(255, 255, 255), width=thick // 2)
    elif kind == "people":
        for middle in (0.32, 0.68):
            pen.ellipse(at(middle - 0.1, 0.16, middle + 0.1, 0.36), fill=INK)
            pen.rounded_rectangle(at(middle - 0.14, 0.42, middle + 0.14, 0.86), radius=size * 0.1,
                                  fill=INK)
    elif kind == "done":
        pen.line(at(0.2, 0.52, 0.42, 0.74, 0.8, 0.26), fill=ARROW, width=2 * thick, joint="curve")
    elif kind == "turn":
        pen.arc(at(0.2, 0.2, 0.8, 0.8), 300, 210, fill=ARROW, width=round(1.4 * thick))
        pen.polygon(at(0.1, 0.56, 0.4, 0.5, 0.2, 0.32), fill=ARROW)


# Pieces of the model that stand for several real ones.
PACKS = {"rollers": 8, "imu": 2, "ballast": 40}


# --- Parts boxes ---------------------------------------------------------------------------------

def _color(name: str, item: str) -> Color:
    if item in PRINTED_NAMES or name.endswith("pinion"):
        return PRINTED
    return SMALL if _is_small(item) else OTHER


def _is_small(item: str) -> bool:
    return item.split()[-1] in ("nut", "insert", "washer") or item in KIT | TO_BUY and "x" in item


def _picture(shape: Shape, color: Color, room: tuple[int, int], view: tuple[float, float],
             real: bool = False) -> Image.Image:
    """The shape alone, no bigger than the room, in real size if asked for."""
    mesh = mesh_of(shape)
    if real:
        box = shape.bounding_box().size
        reach = np.array([[[0, 0, 0]] * 3]) + [box.X, box.Y, box.Z]
        room = tuple(int(max(reach.max() * MM * SHARP, 8)) + 8 for _ in range(2))
        canvas = Canvas(view, room, [mesh])
        # Fit chose its own scale: draw again in a picture that gives exactly the real one.
        factor = MM * SHARP / canvas.scale
        room = tuple(int(side * factor) + 1 for side in room)
    canvas = Canvas(view, room, [mesh], margin=0.01 if not real else 0.0)
    canvas.add(mesh, 0)
    image = canvas.image({0: color}, 2)
    drawn = np.nonzero(canvas.owner >= 0)
    return image.crop((drawn[1].min(), drawn[0].min(), drawn[1].max() + 1, drawn[0].max() + 1))


def _screw_picture(p: Params, item: str, washer: str = "") -> Image.Image:
    """Lying on its side, in real size."""
    size = item[:2]
    if item.endswith("washer"):
        wide, high = WASHER[size]
        ring = Cylinder(wide / 2, high) - Cylinder(CLEARANCE[size] / 2, high)
        return _picture(ring, SMALL, (0, 0), (35, 40), real=True)
    shape = (nut_shape(size) if item.endswith("nut") else
             insert_shape(p, size) if item.endswith("insert") else screw_shape(item, bool(washer)))
    if not item.endswith(("nut", "insert")):
        shape = Rot(0, 90, 0) * shape
        return _picture(shape, SMALL, (0, 0), (90, 0.01), real=True)
    return _picture(shape, SMALL, (0, 0), (35, 40), real=True)


@dataclass(frozen=True)
class Thing:
    """A line of a parts box."""
    count: int
    label: str
    picture: Image.Image


@cache
def _part_shape(name: str) -> Shape:
    return next(part for part in PARTS if part.name == name).build(load())


def _needed(p: Params, adds: Iterable[Add]) -> tuple[Counter[tuple[str, str, str]], list[str]]:
    """How many of each (label, item, washer), and the earlier steps to take the result of."""
    found: Counter[tuple[str, str, str]] = Counter()
    units = []
    for add in adds:
        if add.what.startswith("@"):
            units.append(add.what[1:])
            continue
        for name in names(p, add.what):
            small = pieces(p)[name][1]
            item = small.item if small else "pinion" if name.endswith("pinion") else name
            label = words.SHORT_NAMES.get(item, item.replace(" socket", " hex"))
            item = next((other for text, other, _ in found if text == label
                         and label in words.SHORT_NAMES.values()), item)
            found[label, item, small.washer if small else ""] += PACKS.get(item, 1)
    return found, units


def asked(p: Params) -> Counter[str]:
    """Screws, nuts, washers and inserts in the parts boxes of the whole booklet."""
    total: Counter[str] = Counter()
    for step in STEPS:
        for (_, item, washer), count in _needed(p, step.adds)[0].items():
            if _is_small(item):
                total[item] += count
            if washer:
                total[washer] += count
    return total


def _things(p: Params, key: str, first: int, panel: Panel, el: float) -> list[Thing]:
    step = BY_KEY.get(key)
    found, units = _needed(p, step.adds[first:first + panel.adds] if step else ())
    things = []
    room = 230 * SHARP, (BOX - 65) * SHARP
    for unit in units:
        whole = pieces(p, 0, detail=True)
        shape = [whole[name][0] for name in built(p, unit)]
        picture = _picture(shape[0] + shape[1:], UNIT, room, VIEWS[unit][0])
        things.append(Thing(1, f"step {NUMBER[unit]}", picture))
    for (label, item, washer), count in found.items():
        if _is_small(item):
            picture = _screw_picture(p, item, washer)
            if picture.height > room[1]:
                picture = picture.resize((picture.width * room[1] // picture.height, room[1]))
            label += " + washer" if washer else ""
        elif item in PRINTED_NAMES:
            picture = _picture(_part_shape(item), PRINTED, room,
                               words.PART_VIEWS.get(item, (35, 30)))
        else:
            shape = pieces(p, el, detail=True)[_one_of(p, step, item)][0]
            if item == "rollers":
                shape = shape.solids()[0]
            picture = _picture(shape, OTHER, room, (50, 25))
        things.append(Thing(count, label, picture))
    return things


def _one_of(p: Params, step, item: str) -> str:
    """A piece of a step that is this item."""
    for add in step.adds:
        if not add.what.startswith("@"):
            for name in names(p, add.what):
                small = pieces(p)[name][1]
                if (small.item if small else name) == item:
                    return name
    raise KeyError(item)


def _parts_box(image: Image.Image, pen: ImageDraw.ImageDraw, things: list[Thing], x: float
               ) -> None:
    """The blue box: what this picture needs."""
    if not things:
        return
    s = SHARP
    pad = 26 * s
    wide = [max(thing.picture.width, _font(30).getlength(f"{thing.count}x") + 8 * s
                + _font(19).getlength(thing.label)) for thing in things]
    limit = PANEL[0] * s - x - 10 * s
    total = sum(wide) + pad * (len(things) + 1)
    shrink = min(1, limit / total)
    pen.rounded_rectangle((x, 6 * s, x + total * shrink, BOX * s), radius=16 * s, fill=BOX_FILL,
                          outline=(120, 160, 200), width=2 * s)
    spot = x + pad * shrink
    for thing, width in zip(things, wide):
        width *= shrink
        picture = thing.picture
        if picture.width > width:
            picture = picture.resize((int(width), int(picture.height * width / picture.width)))
        clear = Image.fromarray(255 * (np.array(picture).min(axis=2) < 255).astype(np.uint8))
        middle = 14 * s + (BOX - 65) * s / 2
        image.paste(picture, (int(spot + (width - picture.width) / 2),
                              int(middle - picture.height / 2)), clear)
        _write(pen, (spot, (BOX - 12) * s), f"{thing.count}x", 30, bold=True, anchor="ls")
        _write(pen, (spot + _font(30).getlength(f"{thing.count}x") + 8 * s, (BOX - 12) * s),
               thing.label, 19, anchor="ls")
        spot += width + pad * shrink


# --- Pictures of the steps -----------------------------------------------------------------------

def _boxes(shape: Shape) -> list:
    return [solid.bounding_box() for solid in shape.solids()]


def _apart(shape: Shape, others: list[tuple[Shape, list]], gap: float) -> bool:
    mine = _boxes(shape)
    for other, boxes in others:
        if any(box_gap(a, b) < gap for a in mine for b in boxes) and shape.distance_to(other) < gap:
            return False
    return True


# How far some things are drawn from their place, where the usual distance would mislead.
SPREAD = {("cradle", "stop pin"): 34, ("base", "center nut"): 64}
# Things that stay where they are while the rest is set on them.
STANDS_STILL = {"stand pipe", "@stand"}


@dataclass
class Group:
    """The pieces of one `Add`, and how far from their place they are drawn."""
    adds: list[Piece]
    distance: float
    unit: bool
    what: str


def _panels(p: Params, key: str) -> list[tuple[list[str], list[Group]]]:
    """For each picture of a step: what is there already, and what is new."""
    if key == "adjust":
        return [(built(p, STEPS[-1].key), []) for _ in PANELS[key]]
    step = BY_KEY[key]
    moves = zip(step.adds, sequence(p, key, detail=True))
    everything = pieces(p, step.el, detail=True)
    there = built(p, step.onto) if step.onto else []
    found = []
    for panel in PANELS[key]:
        before, groups = list(there), []
        solid = [(everything[name][0], _boxes(everything[name][0])) for name in before]
        for add, (_, new) in islice(moves, panel.adds):
            distance = 0.0  # the first part of something new stays in its place
            if solid:
                lead = max(new, key=lambda piece: piece.shape.volume)
                distance = SPREAD.get((key, add.what)) or next(
                    (d for d in range(34 if add.what.startswith("@") else 16, 150, 6)
                     if _apart(Pos(lead.way * d) * lead.shape, solid, 10)), 60)
            groups.append(Group(new, distance, add.what.startswith("@"), add.what))
            for piece in new:
                moved = Pos(piece.way * distance) * piece.shape
                solid.append((moved, _boxes(moved)))
                there.append(piece.name)
        found.append((before, groups))
    assert next(moves, None) is None, f"{key}: PANELS leaves something out"
    return found


def draw_step(key: str) -> list[Image.Image]:
    """All pictures of a step."""
    p = load()
    el = BY_KEY[key].el if key in BY_KEY else 0
    everything = pieces(p, el, detail=True)
    index = {name: number for number, name in enumerate(everything)}
    meshes = {}

    def mesh(name: str, move: float = 0) -> np.ndarray:
        if name not in meshes:
            meshes[name] = mesh_of(everything[name][0])
        return meshes[name] + move

    panels = _panels(p, key)
    framed = [mesh(piece.name, np.array(tuple(piece.way)) * group.distance * far)
              for _, groups in panels for group in groups for piece in group.adds for far in (0, 1)]
    if not framed:
        framed = [mesh(name) for name in everything if name != "stand pipe"]
    room = PANEL[0] * SHARP, (PANEL[1] - BOX - 90) * SHARP
    everywhere = np.concatenate([part.reshape(-1, 3) for part in framed])
    coarse: dict[tuple, Canvas] = {}

    pictures, last = [], None
    first = 0
    for panel, (there, groups) in zip(PANELS[key], panels):
        fresh = [(piece, group) for group in groups for piece in group.adds]
        shown = set(names(p, panel.show)) if panel.show else set()

        frame = [_close_up(everywhere, [
            mesh(piece.name, np.array(tuple(piece.way)) * group.distance * far)
            for piece, group in fresh for far in (0, 1)] or [mesh(name) for name in shown],
            panel)]

        def background(view: tuple, small: bool) -> Canvas:
            size = (room[0] // 6, room[1] // 6) if small else room
            if small and view in coarse:
                return coarse[view]
            canvas = Canvas(view, size, frame, 0.03)
            for name in there:
                canvas.add(mesh(name), index[name])
            if small:
                coarse[view] = canvas
            return canvas

        coarse.clear()

        def score(view: tuple) -> float:
            if not fresh:
                owner = background(view, True).owner
                seen = sum((owner == index[name]).sum() for name in shown)
                return min(seen, 60) + seen / 1000 + (view == last) * 5  # stay unless it is hidden
            canvas = background(view, True).copy()
            alone = Canvas(view, canvas.size, frame, 0.03)
            total = 0.0
            for group in groups:
                for piece in group.adds:
                    moved = mesh(piece.name, np.array(tuple(piece.way)) * group.distance)
                    canvas.add(moved, index[piece.name])
                    alone.add(moved, index[piece.name])
            for group in groups:
                numbers = [index[piece.name] for piece in group.adds]
                full = np.isin(alone.owner, numbers).sum()
                seen = np.isin(canvas.owner, numbers).sum() / max(full, 1)
                facing = np.mean([canvas.toward(piece.way) for piece in group.adds])
                total += seen + (0.5 * facing if group.distance else 0)
            return total / len(groups) + (view == last) * 0.4

        view = max(VIEWS[key], key=score) if len(VIEWS[key]) > 1 else VIEWS[key][0]
        canvas = background(view, False)
        colors = dict.fromkeys(index.values(), THERE)
        for piece, group in fresh:
            canvas.add(mesh(piece.name, np.array(tuple(piece.way)) * group.distance),
                       index[piece.name])
            small = everything[piece.name][1]
            colors[index[piece.name]] = UNIT if group.unit else _color(
                piece.name, small.item if small else piece.name)
        for name in shown:
            small = everything[name][1]
            colors[index[name]] = _color(name, small.item if small else name)
        picture = canvas.image(colors, 5)
        pen = ImageDraw.Draw(picture)
        for group in groups:
            _group_arrows(pen, canvas, group)
        if shown and not fresh:
            _point_out(pen, canvas, [index[name] for name in shown], panel.spot)

        image, pen = _sheet(PANEL)
        image.paste(picture, (0, BOX * SHARP))
        number = len(pictures) + 1
        _write(pen, (0, 0), str(number), 88, bold=True)
        icons = (["turn"] if last and view != last else []) + _icons(panel.icons)
        size, gap = 84 * SHARP, 12 * SHARP
        for i, icon in enumerate(reversed(icons), 1):
            _icon(pen, PANEL[0] * SHARP - i * (size + gap), (PANEL[1] - 90) * SHARP - size - gap,
                  size, icon)
        _parts_box(image, pen, _things(p, key, first, panel, el), 110 * SHARP)
        lines = _wrap(panel.words, 30, PANEL[0] * SHARP)
        for i, line in enumerate(lines):
            _write(pen, (0, (PANEL[1] - 84 + 38 * i) * SHARP), line, 30, bold="stop" in panel.icons)
        pictures.append(_shrink(image))
        last = view
        first += panel.adds
    if len(pictures) % 2 and key in BY_KEY:
        view = VIEWS[key][0]
        done = built(p, key)
        colors = {}
        for name in done:
            small = everything[name][1]
            colors[index[name]] = _color(name, small.item if small else name)
        whole = Canvas(view, (room[0], room[1] + 60 * SHARP), [mesh(name) for name in done], 0.03)
        for name in done:
            whole.add(mesh(name), index[name])
        image, pen = _sheet(PANEL)
        image.paste(whole.image(colors, 5), (0, (BOX - 60) * SHARP))
        _icon(pen, 0, 20 * SHARP, 90 * SHARP, "done")
        pictures.append(_shrink(image))
    return pictures


def _close_up(everywhere: np.ndarray, new: list[np.ndarray], panel: Panel) -> np.ndarray:
    """Corners of the box a picture shows: what is new or pointed out, and enough around it."""
    low, high = everywhere.min(axis=0), everywhere.max(axis=0)
    points = np.concatenate([part.reshape(-1, 3) for part in new])
    middle = (points.min(axis=0) + points.max(axis=0)) / 2
    half = (points.max(axis=0) - points.min(axis=0)) / 2
    if panel.whole:
        middle, half = (low + high) / 2, (high - low) / 2
    elif panel.adds:
        half = np.maximum(half * 1.05, 0.5 * (high - low) / 2)
        middle = np.clip(middle, np.minimum(low + half, (low + high) / 2),
                         np.maximum(high - half, (low + high) / 2))
    else:
        half = np.maximum(half * 1.1, 55)
    signs = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    return middle + signs * half


def _icons(text: str) -> list[str]:
    return ["small driver" if icon == "small" else icon
            for icon in text.replace("small driver", "small").split()]


def _group_arrows(pen: ImageDraw.ImageDraw, canvas: Canvas, group: Group) -> None:
    if not group.distance:
        return
    pieces_ = [max(group.adds, key=lambda piece: piece.shape.volume)] if group.unit else group.adds
    for piece in pieces_:
        way = np.array(tuple(piece.way))
        corners = mesh_of(piece.shape).reshape(-1, 3)
        middle = (corners.min(axis=0) + corners.max(axis=0)) / 2
        front = (corners @ way).min()  # the end that goes in first
        lead = middle + way * (front - middle @ way)
        start = lead + way * group.distance
        # A screw's arrow ends where its head will be; anything else's nearly where it goes.
        head = np.array(tuple(piece.shape.location.position)) if (
            piece.detail and piece.detail.is_screw) else None
        end = lead + way * (0.12 * group.distance)
        if head is not None:
            seat = head @ way
            end = lead + way * min(max(seat - front, 0), group.distance - 8)
        big = piece.shape.bounding_box().diagonal > 45
        if group.what in STANDS_STILL:
            start, end = end, start
        _arrow(pen, canvas.spot(start), canvas.spot(end), (9 if big else 5) * SHARP)


def _point_out(pen: ImageDraw.ImageDraw, canvas: Canvas, numbers: list[int],
               place: tuple[float, float, float] | None) -> None:
    """Arrows to the visible ones, or to one place."""
    if place:
        spot = canvas.spot(place)
        _arrow(pen, spot + np.array([80, -95]) * SHARP, spot, 9 * SHARP)
        return
    owner = canvas.owner
    for number in numbers:
        rows, columns = np.nonzero(owner == number)
        if len(rows) < 150 * SHARP or len(numbers) > 6 and len(rows) < 600 * SHARP:
            continue
        spot = np.array([columns.mean(), rows.mean()])
        nearest = np.argmin((columns - spot[0]) ** 2 + (rows - spot[1]) ** 2)
        spot = np.array([columns[nearest], rows[nearest]], dtype=float)
        away = spot - np.array(canvas.size) / 2
        away = away / max(np.hypot(*away), 1)
        _arrow(pen, spot + away * 95 * SHARP, spot + away * 8 * SHARP, 8 * SHARP)


# --- Pages ---------------------------------------------------------------------------------------

def _titled(title: str, number: int | None = None) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    image, pen = _sheet(PAGE)
    s = SHARP
    pen.rectangle((0, 0, PAGE[0] * s, (BAND - 25) * s), fill=(38, 70, 110))
    x = EDGE * s
    if number:
        pen.ellipse((x, 12 * s, x + 72 * s, 84 * s), fill=(255, 255, 255))
        _write(pen, (x + 36 * s, 48 * s), str(number), 42, (38, 70, 110), "mm", bold=True)
        x += 96 * s
    _write(pen, (x, 48 * s), title, 42, (255, 255, 255), "lm", bold=True)
    return image, pen


def _step_pages(key: str, pictures: list[Image.Image]) -> list[Image.Image]:
    pages = []
    for i in range(0, len(pictures), 2):
        image, pen = _titled(TITLES[key], NUMBER[key])
        page = _shrink(image)
        pen = ImageDraw.Draw(page)
        for row, picture in enumerate(pictures[i:i + 2]):
            y = BAND + row * PANEL[1]
            page.paste(picture, (EDGE, y))
            if row:
                pen.line((EDGE, y - 8, PAGE[0] - EDGE, y - 8), fill=(190, 190, 196), width=2)
        pages.append(page)
    return pages


def _whole_mount(p: Params, view: tuple[float, float], size: tuple[int, int], labels: bool
                 ) -> tuple[Image.Image, set[int]]:
    numbers = {name: number for number, (group, *_) in enumerate(words.OVERVIEW, 1)
               for name in group}
    placed = build(p, el=30, slide=balancing_slide(p), detail=True)
    meshes = {name: mesh_of(part.shape) for name, part in placed.items()}
    canvas = Canvas(view, size, list(meshes.values()), 0.05)
    colors, groups = {}, {}
    for number, (name, mesh) in enumerate(meshes.items()):
        canvas.add(mesh, number)
        colors[number] = (PRINTED if name in PRINTED_NAMES or name.endswith("pinion") else
                          SMALL if name == "stop pin" else OTHER)
        groups[number] = numbers.get(name, 0)
    image = canvas.image(colors, 6)
    if not labels:
        return image, set()
    owner = np.array([*groups.values(), 0])[canvas.owner]
    marks = [(number, spot) for number in range(1, len(words.OVERVIEW) + 1)
             if (spot := _visible_spot(owner == number))]
    add_labels(image, marks, canvas.owner >= 0)
    return image, {number for number, _ in marks}


def _visible_spot(mask: np.ndarray) -> tuple[float, float] | None:
    """A point in the middle of the biggest part of what the mask shows."""
    rows, columns = np.nonzero(mask)
    if len(rows) < 60:
        return None
    cell = 24
    (row, column), _ = Counter(zip(rows // cell, columns // cell)).most_common(1)[0]
    inside = (rows // cell == row) & (columns // cell == column)
    return float(columns[inside].mean()), float(rows[inside].mean())


def _cover(p: Params) -> list[Image.Image]:
    s = SHARP
    image, pen = _sheet(PAGE)
    pen.rectangle((0, 0, PAGE[0] * s, 230 * s), fill=(38, 70, 110))
    _write(pen, (EDGE * s, 80 * s), "Star Finder Telescope V3", 62, (255, 255, 255), "lm", True)
    _write(pen, (EDGE * s, 160 * s), "How to build the mount", 40, (255, 255, 255), "lm")
    picture, _ = _whole_mount(p, words.OVERVIEW_VIEWS[0], (1140 * s, 1140 * s), False)
    image.paste(picture, (EDGE * s, 270 * s))
    _icon(pen, EDGE * s, 1500 * s, 130 * s, "stop")
    for i, line in enumerate(_wrap(words.WARNING, 30, 960 * s)):
        _write(pen, ((EDGE + 160) * s, (1505 + 42 * i) * s), line, 30)
    return [_shrink(image)]


def _overview(p: Params) -> list[Image.Image]:
    s = SHARP
    image, pen = _titled("What is what")
    seen = set()
    for i, view in enumerate(words.OVERVIEW_VIEWS):
        picture, visible = _whole_mount(p, view, (570 * s, 640 * s), True)
        image.paste(picture, ((EDGE + 570 * i) * s, (BAND + 10) * s))
        seen |= visible
    assert seen == set(range(1, len(words.OVERVIEW) + 1)), seen
    for i, (_, name, about) in enumerate(words.OVERVIEW):
        y = (BAND + 690 + 53 * i) * s
        pen.ellipse((EDGE * s, y - 20 * s, (EDGE + 40) * s, y + 20 * s), outline=INK, width=2 * s)
        _write(pen, ((EDGE + 20) * s, y), str(i + 1), 24, anchor="mm")
        _write(pen, ((EDGE + 62) * s, y), name, 29, anchor="lm", bold=True)
        _write(pen, ((EDGE + 440) * s, y), about, 29, anchor="lm")
    return [_shrink(image)]


def _tools(p: Params) -> list[Image.Image]:
    s = SHARP
    image, pen = _titled("Before you start")
    for i, (icon, name, about) in enumerate(words.TOOLS):
        y = BAND + 20 + 114 * i
        _icon(pen, EDGE * s, y * s, 96 * s, icon)
        _write(pen, ((EDGE + 130) * s, (y + 10) * s), name, 32, bold=True)
        _write(pen, ((EDGE + 130) * s, (y + 54) * s), about, 28)
    y = BAND + 20 + 114 * len(words.TOOLS) + 30
    for i, (color, name) in enumerate(((THERE, "already there"), (PRINTED, "printed"),
                                       (OTHER, "bought"), (SMALL, "screw, nut, insert"),
                                       (UNIT, "from an earlier step"))):
        x = EDGE + 380 * (i % 3)
        row = y + 62 * (i // 3)
        pen.rounded_rectangle((x * s, row * s, (x + 44) * s, (row + 44) * s), radius=8 * s,
                              fill=color, outline=INK, width=2 * s)
        _write(pen, ((x + 60) * s, (row + 22) * s), name, 28, anchor="lm")
    y += 170
    for tip in words.TIPS:
        pen.ellipse((EDGE * s, (y + 12) * s, (EDGE + 12) * s, (y + 24) * s), fill=INK)
        for line in _wrap(tip, 28, (PANEL[0] - 40) * s):
            _write(pen, ((EDGE + 34) * s, y * s), line, 28)
            y += 38
        y += 14
    return [_shrink(image)]


def _grid(title: str, cells: list[tuple[Image.Image, str, str]], columns: int, height: int
          ) -> list[Image.Image]:
    """Pages of pictures with a name and what each is for."""
    s = SHARP
    rows = (PAGE[1] - BAND - 30) // height
    wide = PANEL[0] // columns
    pages = []
    for start in range(0, len(cells), rows * columns):
        image, pen = _titled(title)
        for i, (picture, name, about) in enumerate(cells[start:start + rows * columns]):
            x, y = EDGE + wide * (i % columns), BAND + height * (i // columns)
            text = 34 * len(_wrap(about, 22, (wide - 24) * s)) + 50
            image.paste(picture, (int((x + wide / 2) * s - picture.width / 2),
                                  int((y + (height - 145) / 2) * s - picture.height / 2)))
            _write(pen, (x * s, (y + height - 140) * s), name, 26, bold=True)
            for j, line in enumerate(_wrap(about, 22, (wide - 24) * s)):
                _write(pen, (x * s, (y + height - 104 + 28 * j) * s), line, 22)
            assert text < 220, name
        pages.append(_shrink(image))
    return pages


def _pieces_pages(p: Params) -> list[Image.Image]:
    s = SHARP
    cells = []
    for name, about in words.PURPOSE.items():
        part = next(part for part in PARTS if part.name == name)
        picture = _picture(_part_shape(name), PRINTED, (230 * s, 190 * s),
                           words.PART_VIEWS.get(name, (35, 30)))
        cells.append((picture, f"{part.quantity}x {name}", about))
    return _grid("Printed pieces, and what each is for", cells, 4, 385)


def _bought_pages(p: Params) -> list[Image.Image]:
    s = SHARP
    shapes = {}
    for name, (shape, small) in pieces(p, detail=True).items():
        shapes.setdefault(words.SHORT_NAMES.get(small.item if small else name), shape)
    cells = []
    for label, count, about in words.BOUGHT:
        shape = shapes[label].solids()[0] if label == "624 bearing" else shapes[label]
        cells.append((_picture(shape, OTHER, (230 * s, 150 * s), (50, 25)),
                      f"{count}x {label}", about))
    page = _grid("Bought pieces", cells, 4, 320)[0].resize((PAGE[0] * s, PAGE[1] * s))
    pen = ImageDraw.Draw(page)
    totals = sorted((name, count) for name, count in hardware_totals(PARTS).items()
                    if _is_small(name))
    top = BAND + 2 * 320 + 10
    _write(pen, (EDGE * s, top * s),
           "Screws, nuts and inserts, in real size when printed at 100 %", 28, bold=True)
    for i, (name, count) in enumerate(totals):
        x, y = EDGE + 380 * (i % 3), top + 112 + 109 * (i // 3)
        picture = _screw_picture(p, name)
        _write(pen, (x * s, y * s), f"{count}x", 30, anchor="ls", bold=True)
        _write(pen, ((x + 70) * s, y * s), name.replace(" socket", " hex"), 22, anchor="ls")
        page.paste(picture, ((x + 70) * s, int((y - 28) * s - picture.height)))
    return [_shrink(page)]


FRONT_PAGES = {"cover": _cover, "overview": _overview, "tools": _tools, "printed": _pieces_pages,
               "bought": _bought_pages}


def draw(name: str) -> list[Image.Image]:
    if name in FRONT_PAGES:
        return FRONT_PAGES[name](load())
    return _step_pages(name, draw_step(name))


def fingerprint(p: Params) -> str:
    """Changes when the words, the steps or a size change, but not with the drawing code."""
    told = [PANELS, VIEWS, words.OVERVIEW, words.PURPOSE, words.BOUGHT, words.TOOLS, words.TIPS,
            words.WARNING, STEPS, p.sizes(),
            sorted((name, detail.item) for name, (_, detail) in pieces(p).items() if detail)]
    return sha256(repr(told).encode()).hexdigest()


def fingerprint_of(file: Path) -> str:
    with PdfParser.PdfParser(str(file)) as pdf:
        return pdf.info.Subject


def main(arguments: list[str]) -> None:
    chosen = arguments or [*FRONT_PAGES, *CHAPTERS]
    pages: list[Image.Image] = []
    with get_context("spawn").Pool(int(os.environ.get("CAD_JOBS", 3))) as pool:
        for name, drawn in zip(chosen, pool.imap(draw, chosen)):
            print(name, flush=True)
            if arguments:
                SCRATCH.mkdir(parents=True, exist_ok=True)
                for number, page in enumerate(drawn, 1):
                    page.save(SCRATCH / f"{name.replace(' ', '-')}-{number}.png")
            pages += drawn
    if arguments:
        return
    for number, page in enumerate(pages[1:], 2):
        pen = ImageDraw.Draw(page)
        pen.text((PAGE[0] / 2, PAGE[1] - 28), str(number), fill=PALE, anchor="mm",
                 font=ImageFont.load_default(24))
    pages[0].save(BOOKLET, save_all=True, append_images=pages[1:], resolution=DPI, quality=80,
                  title="Star Finder Telescope V3: how to build the mount",
                  subject=fingerprint(load()))
    print(f"{BOOKLET}: {len(pages)} pages")


if __name__ == "__main__":
    main(sys.argv[1:])
