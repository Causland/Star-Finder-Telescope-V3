from measure import CHECKLIST, checklist


def test_checklist_asks_for_everything_not_measured(p):
    text = checklist(p)
    assert "`tube_od`" in text
    assert "`b685_od`" not in text      # fixed by a standard


def test_committed_checklist_is_current(p):
    assert CHECKLIST.read_text() == checklist(p), "run: .venv/bin/python measure.py"
