"""Sizes the mount is designed from.

Real-world sizes come from measurements.toml. Sizes the design chooses are the constants below.

Mount frame: origin on the azimuth axis at the roller track; x forward, y left, z up.
Tube frame:  origin where the elevation axle crosses the tube axis; x toward the lens, y left,
             z up.
"""

import tomllib
from pathlib import Path

# --- Elevation axle, in the mount frame ---
PLATE_Z0, PLATE_T, PLATE_R = 1.0, 12.0, 82.0  # turntable: bottom, thickness, radius
PLATE_TOP = PLATE_Z0 + PLATE_T
AXLE_ABOVE_PLATE = 150.0
AXLE_Z = PLATE_TOP + AXLE_ABOVE_PLATE
SETBACK = 92.0  # axle behind the azimuth axis
EL_CONTACT = -56.0  # direction from the axle to the elevation pinion, clear of the focus knob

# --- Elevation travel, relative to the mount ---
EL_MIN, EL_MAX = -5.0, 80.0
SWITCH_LOW, SWITCH_HIGH = -7.0, 82.0
STOP_LOW, STOP_HIGH = -10.0, 85.0

# --- Tube group, in the tube frame ---
TUBE_X = 45.0  # middle of the straight tube, ahead of the axle because the rear is heavier
SLIDE_MIN, SLIDE_MAX = -15.0, 10.0  # how far the rail can move the tube to balance it
RING_W = 15.0
RAIL_W = 24.0
CRADLE_X0, CRADLE_X1 = -14.0, 28.0
RAIL_Z0, RAIL_Z1 = -52.6, -34.0
CHEEK_Y0, CHEEK_Y1 = 33.0, 40.0  # cradle sides, left and right
IMU_X, IMU_TOP = 145.0, 46.0

# --- Fork and turntable, in the mount frame ---
ARM_Y0 = 51.0  # inner face of the left arm; the right one mirrors it
FOOT_X = (-41.0, 12.0)  # the M6 screws up into each arm
ROLLER_R = 74.0
ROLLER_ANGLES = (45.0, 157.5, 202.5, 315.0)  # the rear pair carries most of the weight

# --- Fits, set from the test prints ---
FIT_BEARING = 0.1  # added to a bearing pocket's diameter
FIT_SLIDE = 0.3  # added to a hole something slides into
TAPE_T = 1.0  # felt or rubber tape between the rings and the tube

DEFAULT = Path(__file__).with_name("measurements.toml")
CONFIRMED = {"measured", "standard"}
SOURCES = CONFIRMED | {"cad", "v2", "guess"}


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

    def sizes(self) -> tuple[float, ...]:
        """Every value except the weights."""
        return tuple(value for name, value in self._values.items()
                     if not name.startswith("mass_"))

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


def tube_ends(p: Params) -> tuple[float, float]:
    """Rear and front end of the straight tube along the tube frame's x axis."""
    return TUBE_X - p.tube_straight_len / 2, TUBE_X + p.tube_straight_len / 2
