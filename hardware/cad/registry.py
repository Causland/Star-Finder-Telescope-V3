"""The list of printed parts."""

from collections.abc import Callable
from dataclasses import dataclass, field

from build123d import Shape

from params import Params


@dataclass(frozen=True)
class PrintedPart:
    name: str
    build: Callable[[Params], Shape]
    needs: tuple[str, ...]  # measurements that must be right before printing
    hardware: dict[str, int] = field(default_factory=dict)  # fasteners.KIT names, per copy
    print_rotation: tuple[float, float, float] = (0, 0, 0)  # degrees, puts it flat on the bed
    quantity: int = 1
    material: str = "PETG"


PARTS: list[PrintedPart] = []


def register(part: PrintedPart) -> PrintedPart:
    PARTS.append(part)
    return part
