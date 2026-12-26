import pytest
from build123d import import_step

import export
from assembly import build
from fasteners import KIT, TO_BUY
from parts import PARTS
from registry import PrintedPart

# Not drawn in the assembly: test prints, and small parts hidden inside others.
NOT_DRAWN = {"coupon_ring", "coupon_collar", "coupon_holes", "coupon_gears", "pinion",
             "tube_liner", "bearing_spacer", "center_spacer", "friction_pad"}


def test_totals_count_every_copy():
    part = PrintedPart("x", None, (), {"M3x10": 2}, quantity=3)
    other = PrintedPart("y", None, (), {"M3x10": 1, "M4 nut": 1})
    assert export.hardware_totals([part, other]) == {"M3x10": 7, "M4 nut": 1}


def test_the_kits_hold_enough():
    available = KIT | TO_BUY
    totals = export.hardware_totals(PARTS)
    assert not [name for name in totals if name not in available]
    assert not {name: count for name, count in totals.items() if count > available[name]}
    assert {name: totals[name] for name in TO_BUY} == TO_BUY


def test_every_nut_has_its_screw():
    totals = export.hardware_totals(PARTS)
    for size in ("M4", "M5", "M6"):
        screws = sum(count for name, count in totals.items() if name.startswith(f"{size}x"))
        assert totals[f"{size} nut"] <= screws, size


def test_no_steel_on_the_imu_platform():
    platform = next(part for part in PARTS if part.name == "cap_imu")
    assert all("brass" in name or "insert" in name for name in platform.hardware)


def test_every_printed_part_is_in_the_assembly(p):
    assert {part.name for part in PARTS} - set(build(p)) == NOT_DRAWN


def test_assembly_file_has_every_part(p, tmp_path):
    file = export.export_assembly(p, tmp_path, detail=False)
    labels = {child.label for child in import_step(file).children}
    assert labels == {name.replace(" ", "_") for name in build(p)}


def test_unknown_part_name_is_refused(tmp_path):
    with pytest.raises(SystemExit) as stopped:
        export.main(["no_such_part", "--out", str(tmp_path)])
    assert "no_such_part" in str(stopped.value)
    assert not list(tmp_path.iterdir())
