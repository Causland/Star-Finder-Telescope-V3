"""Sizes the mount is designed from.

Real-world sizes come from measurements.toml. Sizes the design chooses are the constants below.

Mount frame: origin on the azimuth axis at the roller track; x forward, y left, z up.
Tube frame:  origin where the elevation axle crosses the tube axis; x toward the lens, y left,
             z up.
"""

import tomllib
from pathlib import Path

DEFAULT = Path(__file__).with_name("measurements.toml")
CONFIRMED = {"measured", "standard"}
SOURCES = CONFIRMED | {"v2", "guess"}


class Params:
    """Real-world sizes by name, e.g. `p.tube_od`."""

    def __init__(self, values: dict[str, float], entries: dict[str, dict]):
        self._values = values
        self._entries = entries

    def __getattr__(self, name: str) -> float:
        if name.startswith("_") or name not in self._values:
            raise AttributeError(f"no measurement named {name!r}")
        return self._values[name]

    def source(self, name: str) -> str:
        return self._entries[name]["source"]

    def how(self, name: str) -> str:
        return self._entries[name]["how"]

    def names(self) -> tuple[str, ...]:
        return tuple(self._values)

    def unmeasured(self, names: tuple[str, ...]) -> list[str]:
        """The given names whose value was not confirmed on the real part."""
        return [name for name in names if self.source(name) not in CONFIRMED]


def load(path: Path = DEFAULT, **override: float) -> Params:
    """Read the measurements; `override` replaces values, to try other sizes."""
    entries = tomllib.loads(Path(path).read_text())
    for name, entry in entries.items():
        if entry["source"] not in SOURCES:
            raise ValueError(f"{name}: unknown source {entry['source']!r}")
    unknown = override.keys() - entries.keys()
    if unknown:
        raise KeyError(f"no measurement named {sorted(unknown)}")
    values = {name: float(entry["value"]) for name, entry in entries.items()} | override
    return Params(values, entries)
