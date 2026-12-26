import re

import guide
from guide_text import PURPOSE, STEP_TEXT
from parts import PARTS
from steps import STEPS


def test_committed_guide_is_current(p):
    assert guide.GUIDE.read_text() == guide.text(p), "run: .venv/bin/python guide.py pictures"


def test_every_picture_in_the_guide_exists():
    """And none is left over from a step or a part that is gone."""
    used = set(re.findall(r"\(assembly/([^)]+)\)", guide.GUIDE.read_text()))
    assert used == {file.name for file in guide.PICTURES.iterdir()}


def test_every_printed_piece_and_step_is_explained():
    assert set(PURPOSE) == {part.name for part in PARTS if not part.name.startswith("coupon")}
    assert set(STEP_TEXT) == {step.key for step in STEPS}
