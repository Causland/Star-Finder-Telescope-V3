"""Write hardware/ASSEMBLY.md and its pictures from the list of steps.

    .venv/bin/python guide.py            # the text only
    .venv/bin/python guide.py pictures   # and every picture, in a few minutes
    .venv/bin/python guide.py pictures "arm left" part:tray   # and only those of a step and a part

CAD_JOBS sets how many pictures are drawn at once.
"""

import os
import sys
from collections import Counter
from multiprocessing import get_context
from pathlib import Path

import numpy as np
from build123d import Pos, Shape
from PIL import Image, ImageDraw

from assembly import balancing_slide, box_gap, build
from guide_text import (BOUGHT, CLOSING, INTRO, OVERVIEW, PIECE_NAMES, PURPOSE, SPREAD, STEP_TEXT,
                        VIEWS)
from params import Params, load
from parts import PARTS
from render import Color, Drawing, add_labels
from steps import STEPS, Piece, names, pieces, sequence

GUIDE = Path(__file__).parent.parent / "ASSEMBLY.md"
PICTURES = Path(__file__).parent.parent / "assembly"

THERE: Color = (214, 214, 218)
PRINTED: Color = (238, 140, 60)
OTHER: Color = (80, 140, 205)  # bought parts
SMALL: Color = (205, 50, 60)  # screws, nuts and inserts
UNIT: Color = (110, 185, 150)  # built in an earlier step

PRINTED_NAMES = {part.name for part in PARTS}
NUMBER = {step.key: number for number, step in enumerate(STEPS, 1)}


def file_of(key: str, view: int = 1) -> str:
    return key.replace(" ", "-").replace("_", "-") + (f"-{view}" if view > 1 else "") + ".png"


def views(key: str) -> tuple[tuple[int, int], ...]:
    found = VIEWS[key]
    return found if isinstance(found[0], tuple) else (found,)


# --- Pictures ------------------------------------------------------------------------------------

def _color(piece: Piece, unit: bool) -> Color:
    if unit:
        return UNIT
    item = piece.detail.item if piece.detail else piece.name
    if item in PRINTED_NAMES or item.endswith("pinion"):
        return PRINTED
    return SMALL if item.split()[-1] in ("nut", "insert") or "x" in item.split()[0] else OTHER


def _boxes(shape: Shape) -> list:
    return [solid.bounding_box() for solid in shape.solids()]


def _apart(shape: Shape, others: list[tuple[Shape, list]], gap: float) -> bool:
    mine = _boxes(shape)
    for other, boxes in others:
        if any(box_gap(a, b) < gap for a in mine for b in boxes) and shape.distance_to(other) < gap:
            return False
    return True


def exploded(p: Params, key: str) -> tuple[list[Shape], list[tuple[list[Piece], float]]]:
    """What is there before a step, and what each `Add` brings with its distance from its place."""
    step = _step(key)
    adds, start = [], None
    solid: list[tuple[Shape, list]] = []
    for there, new in sequence(p, key, detail=True):
        everything = pieces(p, step.el, detail=True)
        if start is None:
            start = [everything[name][0] for name in there]
            solid = [(shape, _boxes(shape)) for shape in start]
        if not start and not adds:
            distance = 0.0  # the first part of something new stays in its place
        else:
            lead = max(new, key=lambda piece: piece.shape.volume)
            distance = next((d for d in range(12, 150, 6)
                             if _apart(Pos(lead.way * d) * lead.shape, solid, 7)), 60)
        distance = SPREAD.get((key, step.adds[len(adds)].what), distance)
        adds.append((new, distance))
        for piece in new:
            moved = Pos(piece.way * distance) * piece.shape
            solid.append((moved, _boxes(moved)))
    return start, adds


def _step(key: str):
    return STEPS[NUMBER[key] - 1]


def draw_step(p: Params, key: str) -> None:
    start, adds = exploded(p, key)
    step = _step(key)
    items = [(shape, THERE) for shape in start]
    owners = [0] * len(items)
    for number, (add, (new, distance)) in enumerate(zip(step.adds, adds), 1):
        for piece in new:
            items.append((Pos(piece.way * distance) * piece.shape,
                          _color(piece, add.what.startswith("@"))))
            owners.append(number)
    fresh = [shape for (shape, _), owner in zip(items, owners) if owner]
    unseen = set(range(1, len(adds) + 1))
    for view, (azimuth, elevation) in enumerate(views(key), 1):
        drawing = Drawing(items, azimuth, elevation, 2000, fit=fresh, margin=0.07)
        drawing.outline()
        owner = np.array([*owners, 0])[drawing.owner]  # the last one is the background
        image = drawing.image()
        marks = []
        for number, (new, distance) in enumerate(adds, 1):
            spot = _visible_spot(owner == number)
            if spot:
                marks.append((number, spot))
                _paths(image, drawing, new, distance)
        add_labels(image, marks, (owner > 0)[::-1])
        _save(image, 1000, file_of(key, view))
        unseen -= {number for number, _ in marks}
    if unseen:
        raise RuntimeError(f"{key}: {[step.adds[number - 1].what for number in unseen]} cannot be seen")


def _paths(image: Image.Image, drawing: Drawing, new: list[Piece], distance: float) -> None:
    """Dashed lines from where things are drawn to where they go."""
    pen = ImageDraw.Draw(image)
    if len(new) > 8:
        new = [max(new, key=lambda piece: piece.shape.volume)]
    for piece in new:
        center = piece.shape.bounding_box().center()
        a = np.array(drawing.spot(center))
        b = np.array(drawing.spot(center + piece.way * distance))
        count = int(np.hypot(*(b - a)) // 14)
        for i in range(0, count, 2):
            pen.line((*(a + (b - a) * i / count), *(a + (b - a) * (i + 1) / count)),
                     fill=(60, 60, 60), width=3)


def _visible_spot(mask: np.ndarray) -> tuple[float, float] | None:
    """A point on what the mask shows, well inside it; from the picture's upper left corner."""
    rows, columns = np.nonzero(mask)
    if len(rows) < 60:
        return None
    # The densest cell of a coarse grid, so that the line ends on the biggest visible piece.
    cell = 24
    cells = Counter(zip(rows // cell, columns // cell))
    (row, column), _ = cells.most_common(1)[0]
    inside = (rows // cell == row) & (columns // cell == column)
    return float(columns[inside].mean()), len(mask) - float(rows[inside].mean())


def draw_part(p: Params, name: str) -> None:
    part = next(part for part in PARTS if part.name == name)
    drawing = Drawing([(part.build(p), PRINTED)], *(views(name)[0] if name in VIEWS else (35, 30)), 640, margin=0.05)
    drawing.outline(3)
    _save(drawing.image(), 320, f"part-{file_of(name)}")


def draw_overview(p: Params) -> None:
    placed = build(p, el=30, slide=balancing_slide(p), detail=True)
    items, owners = [], []
    numbers = {name: number for number, (group, _) in enumerate(OVERVIEW, 1) for name in group}
    for name, part in placed.items():
        color = PRINTED if name in PRINTED_NAMES or name.endswith("pinion") else OTHER
        items.append((part.shape, color))
        owners.append(numbers.get(name, 0))
    unseen = set(range(1, len(OVERVIEW) + 1))
    for view, direction in enumerate(views("overview"), 1):
        drawing = Drawing(items, *direction, 2400, margin=0.05)
        drawing.outline()
        owner = np.array([*owners, 0])[drawing.owner]
        image = drawing.image()
        marks = [(number, spot) for number in range(1, len(OVERVIEW) + 1)
                 if (spot := _visible_spot(owner == number))]
        add_labels(image, marks, (drawing.owner >= 0)[::-1])
        _save(image, 1200, file_of("overview", view))
        unseen -= {number for number, _ in marks}
    if unseen:
        raise RuntimeError(f"overview: {unseen} cannot be seen")


def _save(image: Image.Image, size: int, name: str) -> None:
    PICTURES.mkdir(exist_ok=True)
    small = image.resize((size, size), resample=1).convert("RGB")
    drawn = np.array(small).min(axis=2) < 250
    rows, columns = np.nonzero(drawn.any(axis=1))[0], np.nonzero(drawn.any(axis=0))[0]
    edge = 12
    small = small.crop((max(columns[0] - edge, 0), max(rows[0] - edge, 0),
                        min(columns[-1] + edge, size), min(rows[-1] + edge, size)))
    small.quantize(160, dither=0).save(PICTURES / name, optimize=True)


# --- Text ----------------------------------------------------------------------------------------

def _plural(count: int, one: str) -> str:
    return f"{count} × {one}"


def _what(p: Params, what: str) -> tuple[str, str]:
    """Name and tool of a line in a step's list."""
    if what.startswith("@"):
        key = what[1:]
        return f"{_step(key).title.lower()}, from step {NUMBER[key]}", ""
    found = names(p, what)
    small = pieces(p)[found[0]][1]
    if small is None:
        text = " and ".join(PIECE_NAMES.get(name, f"`{name}`") for name in found)
        return text, ""
    items = Counter((pieces(p)[name][1].item, pieces(p)[name][1].washer) for name in found)
    texts = []
    for (item, washer), count in items.items():
        label = f"`{item}`" if item in PRINTED_NAMES else PIECE_NAMES.get(item, item)
        texts.append(_plural(count, label) + (", each with a washer" if washer else ""))
    item = small.item
    tool = ""
    if small.is_screw:
        tool = ("2.5 mm hex key" if "socket" in item else
                "small screwdriver" if item.startswith("M2") else "screwdriver")
    elif item.endswith("insert"):
        tool = "soldering iron"
    return ", ".join(texts), tool


def text(p: Params) -> str:
    lines = [INTRO, "## What each piece is for\n", *(f"![The whole mount](assembly/{file_of('overview', view)})\n"
                 for view in range(1, len(views("overview")) + 1)),
             "| | Piece | What it does |", "| --- | --- | --- |"]
    lines += [f"| {number} | {about[0]} | {about[1]} |"
              for number, (_, about) in enumerate(OVERVIEW, 1)]

    lines += ["\n### Printed pieces\n", "| | Name | Copies | What it is for | Step |",
              "| --- | --- | --- | --- | --- |"]
    used: dict[str, list[int]] = {}
    for step in STEPS:
        for add in step.adds:
            if not add.what.startswith("@"):
                for name in names(p, add.what):
                    small = pieces(p)[name][1]
                    item = small.item if small else "pinion" if name.endswith("pinion") else name
                    where = used.setdefault(item, [])
                    if NUMBER[step.key] not in where:
                        where.append(NUMBER[step.key])
    for part in PARTS:
        if part.name in PURPOSE:
            lines.append(f"| ![{part.name}](assembly/part-{file_of(part.name)}) | `{part.name}` "
                         f"| {part.quantity} | {PURPOSE[part.name]} "
                         f"| {', '.join(map(str, used[part.name]))} |")
    lines += ["\n### Bought pieces\n", "| Piece | How many | What it is for |",
              "| --- | --- | --- |"]
    lines += [f"| {name} | {count} | {about} |" for name, count, about in BOUGHT]

    for step in STEPS:
        lines.append(f"\n## Step {NUMBER[step.key]}: {step.title}\n")
        lines += [f"![Step {NUMBER[step.key]}](assembly/{file_of(step.key, view)})\n"
                  for view in range(1, len(views(step.key)) + 1)]
        lines += ["| | Add | Tool |", "| --- | --- | --- |"]
        for number, add in enumerate(step.adds, 1):
            what, tool = _what(p, add.what)
            lines.append(f"| {number} | {what} | {tool} |")
        lines.append("\n" + STEP_TEXT[step.key].strip().format_map(NUMBER))
    return "\n".join(lines) + "\n\n" + CLOSING.strip() + "\n"


def draw(name: str) -> str:
    p = load()
    if name == "overview":
        draw_overview(p)
    elif name.startswith("part:"):
        draw_part(p, name.removeprefix("part:"))
    else:
        draw_step(p, name)
    return name


def main(arguments: list[str]) -> None:
    GUIDE.write_text(text(load()))
    if not arguments:
        return
    parts = [f"part:{part.name}" for part in PARTS if part.name in PURPOSE]
    chosen = arguments[1:] or ["overview", *NUMBER, *parts]
    with get_context("spawn").Pool(int(os.environ.get("CAD_JOBS", 3))) as pool:
        for name in pool.imap_unordered(draw, chosen):
            print(name, flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
