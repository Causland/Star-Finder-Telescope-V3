"""Write the printed parts as STL and STEP files, the whole mount as STEP, and pictures of it.

    .venv/bin/python export.py              # everything, into out/
    .venv/bin/python export.py cradle rail  # only these parts
"""

import argparse
import sys
from collections import Counter
from collections.abc import Iterable
from pathlib import Path

from build123d import Compound, Pos, Rot, export_step, export_stl

from assembly import balancing_slide, build
from fasteners import KIT, TO_BUY
from params import Params, load
from parts import PARTS
from registry import PrintedPart
from render import render

OUT = Path(__file__).with_name("out")

# Name, elevation of the telescope, then where the viewer stands: azimuth, elevation.
VIEWS = (("mount-low-left", 0, 60, 25), ("mount-low-right", 0, -60, 25),
         ("mount-45-rear", 45, -130, 20), ("mount-80-left", 80, 60, 15),
         ("mount-below", 45, 30, -35))
GROUP_COLORS = {"tube": (230, 120, 60), "turntable": (120, 190, 140), "fixed": (150, 130, 190)}
BOUGHT_COLORS = {"tube": (70, 120, 190), "drawtube": (190, 190, 190), "imu": (40, 140, 60),
                 "camera": (40, 140, 60), "esp32": (40, 140, 60), "battery": (200, 170, 40),
                 "stand pipe": (150, 150, 150), "ballast": (170, 170, 170),
                 "rollers": (190, 190, 200)}
PINION_COLOR, DARK = (240, 200, 60), (55, 55, 62)

UNMEASURED = "-UNMEASURED"


def export_part(part: PrintedPart, p: Params, out: Path) -> list[Path]:
    """Write one part, turned for printing and resting on z = 0.

    While it depends on unconfirmed sizes, its file names say so.
    """
    unmeasured = p.unmeasured(part.needs)
    if unmeasured:
        print(f"{part.name}: not measured yet: {', '.join(unmeasured)}", file=sys.stderr)
    shape = Rot(*part.print_rotation) * part.build(p)
    shape = Pos(0, 0, -shape.bounding_box().min.Z) * shape

    out.mkdir(parents=True, exist_ok=True)
    for old in ("", UNMEASURED):
        for suffix in (".stl", ".step"):
            (out / f"{part.name}{old}{suffix}").unlink(missing_ok=True)
    stem = part.name + (UNMEASURED if unmeasured else "")
    stl, step = out / f"{stem}.stl", out / f"{stem}.step"
    export_stl(shape, stl, tolerance=0.02, angular_tolerance=0.2)
    export_step(shape, step)
    return [stl, step]


def export_assembly(p: Params, out: Path, detail: bool = True) -> Path:
    """The whole mount, level, with the tube where it balances."""
    parts = []
    for name, placed in build(p, slide=balancing_slide(p), detail=detail).items():
        shape = Compound(placed.shape.solids())
        shape.label = name.replace(" ", "_")
        parts.append(shape)
    out.mkdir(parents=True, exist_ok=True)
    file = out / "assembly.step"
    export_step(Compound(label="mount", children=parts), file)
    return file


def _color(name: str, group: str) -> tuple[int, int, int]:
    if name in {part.name for part in PARTS}:
        return GROUP_COLORS[group]
    return PINION_COLOR if "pinion" in name else BOUGHT_COLORS.get(name, DARK)


def export_pictures(p: Params, out: Path) -> list[Path]:
    slide = balancing_slide(p)
    files = []
    for name, el, azimuth, elevation in VIEWS:
        placed = build(p, el=el, slide=slide, detail=True)
        files.append(out / f"{name}.png")
        render([(part.shape, _color(key, part.group)) for key, part in placed.items()],
               files[-1], azimuth, elevation, size=1200)
    return files


def hardware_totals(parts: Iterable[PrintedPart]) -> dict[str, int]:
    totals: Counter[str] = Counter()
    for part in parts:
        for name, count in part.hardware.items():
            totals[name] += count * part.quantity
    return dict(totals)


def main(arguments: list[str]) -> None:
    parser = argparse.ArgumentParser(description="Write the mount's parts as STL and STEP files.")
    parser.add_argument("names", nargs="*", help="parts to write; all of them if left out")
    parser.add_argument("--out", type=Path, default=OUT)
    options = parser.parse_args(arguments)
    known = {part.name: part for part in PARTS}
    unknown = [name for name in options.names if name not in known]
    if unknown:
        sys.exit(f"no part named {', '.join(unknown)}; there are: {', '.join(known)}")

    p = load()
    chosen = [known[name] for name in options.names] or PARTS
    for part in chosen:
        files = export_part(part, p, options.out)
        print(f"{part.quantity} x {files[0].name} ({part.material})")
    if options.names:
        return

    print(export_assembly(p, options.out))
    for file in export_pictures(p, options.out):
        print(file)
    print("\nScrews, nuts, inserts and bearings (needed / in the kits):")
    for name, count in sorted(hardware_totals(PARTS).items()):
        print(f"  {name:14} {count:3} / {KIT[name] if name in KIT else 'buy'}")
    print("To buy: " + ", ".join(f"{count} {name}" for name, count in TO_BUY.items()))


if __name__ == "__main__":
    main(sys.argv[1:])
