import re
from pathlib import Path

import measure
from measure import CHECKLIST, checklist


def test_checklist_asks_for_everything_not_measured(p):
    text = checklist(p)
    assert "`mass_tube`" in text
    assert "`tube_od`" not in text      # read from a CAD model drawn from measurements
    assert "`b685_od`" not in text      # fixed by a standard


def test_committed_checklist_is_current(p):
    assert CHECKLIST.read_text() == checklist(p), "run: .venv/bin/python measure.py"


def test_only_asks_for_sizes_that_something_depends_on(p):
    folder = Path(measure.__file__).parent
    code = " ".join(file.read_text() for file in [*folder.glob("*.py"), *folder.glob("parts/*.py")])
    asked = [name for name in p.names() if p.source(name) != "standard"]
    assert [name for name in asked if not re.search(rf"\b{name}\b", code)] == []
