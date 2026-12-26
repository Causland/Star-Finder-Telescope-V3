import pytest

from params import load


def test_values_come_from_the_measurements_file(p):
    assert p.tube_od == 53.8
    assert p.source("tube_od") == "v2"


def test_override_replaces_value():
    assert load(tube_od=54.8).tube_od == 54.8


def test_unknown_override_is_rejected():
    with pytest.raises(KeyError):
        load(tube_odd=1)


def test_unknown_source_is_rejected(tmp_path):
    bad = tmp_path / "m.toml"
    bad.write_text('tube_od = { value = 1, source = "hearsay", how = "" }\n')
    with pytest.raises(ValueError, match="tube_od"):
        load(bad)


def test_unmeasured_lists_only_names_not_yet_confirmed(p):
    assert p.unmeasured(("tube_od", "b685_od")) == ["tube_od"]
