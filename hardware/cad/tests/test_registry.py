import pytest
from build123d import Box, Rot, import_step

from export import export_part
from parts import PARTS
from registry import PrintedPart


def cube(needs):
    return PrintedPart("cube", lambda p: Box(10, 20, 30), needs, {}, (90, 0, 0))


def test_unmeasured_part_is_marked(tmp_path, capsys, p):
    files = export_part(cube(("tube_od",)), p, tmp_path)
    assert {f.name for f in files} == {"cube-UNMEASURED.stl", "cube-UNMEASURED.step"}
    assert all(f.stat().st_size > 0 for f in files)
    assert "tube_od" in capsys.readouterr().err


def test_measured_part_has_a_plain_name(tmp_path, capsys, p):
    files = export_part(cube(("b685_od",)), p, tmp_path)
    assert {f.name for f in files} == {"cube.stl", "cube.step"}
    assert capsys.readouterr().err == ""


def test_measuring_a_part_removes_its_marked_files(tmp_path, p):
    export_part(cube(("tube_od",)), p, tmp_path)
    export_part(cube(()), p, tmp_path)
    assert {f.name for f in tmp_path.iterdir()} == {"cube.stl", "cube.step"}


def test_export_rests_on_the_bed_in_print_orientation(tmp_path, p):
    export_part(cube(()), p, tmp_path)
    box = import_step(tmp_path / "cube.step").bounding_box()
    assert box.min.Z == pytest.approx(0, abs=1e-6)
    assert box.size.Z == pytest.approx(20)


def test_part_names_are_unique():
    names = [part.name for part in PARTS]
    assert len(names) == len(set(names))


@pytest.mark.parametrize("part", PARTS, ids=lambda part: part.name)
def test_needs_name_real_measurements(part, p):
    assert part.needs, "a printed part depends on at least one measurement"
    for name in part.needs:
        p.source(name)


@pytest.mark.parametrize("part", PARTS, ids=lambda part: part.name)
def test_part_is_printable(part, p):
    shape = Rot(*part.print_rotation) * part.build(p)
    assert shape.is_valid
    assert len(shape.solids()) == 1
    size = shape.bounding_box().size
    assert size.X <= 210 and size.Y <= 210 and size.Z <= 230
