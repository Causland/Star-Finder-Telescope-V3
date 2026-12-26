"""Write the printed parts as STL and STEP files."""

import sys
from pathlib import Path

from build123d import Pos, Rot, export_step, export_stl

from params import Params
from registry import PrintedPart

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
