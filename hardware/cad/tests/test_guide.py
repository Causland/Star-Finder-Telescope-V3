import pytest

import guide
from export import hardware_totals
from guide_text import BOUGHT, PANELS, PURPOSE, TOOLS, VIEWS
from parts import PARTS
from steps import STEPS


def test_committed_booklet_is_current(p):
    assert guide.fingerprint_of(guide.BOOKLET) == guide.fingerprint(p), \
        "run: .venv/bin/python guide.py"


def test_every_printed_piece_is_explained():
    assert set(PURPOSE) == {part.name for part in PARTS if not part.name.startswith("coupon")}


@pytest.mark.parametrize("step", STEPS, ids=lambda step: step.key)
def test_pictures_show_everything_the_step_adds(step):
    assert sum(panel.adds for panel in PANELS[step.key]) == len(step.adds)


def test_every_chapter_has_pictures_and_viewpoints():
    assert set(PANELS) == set(VIEWS) == set(guide.CHAPTERS)


def test_every_icon_is_explained():
    used = {icon for panels in PANELS.values() for panel in panels
            for icon in guide._icons(panel.icons)}
    assert used <= {icon for icon, _, _ in TOOLS}


def test_bought_page_counts_the_bearings_like_the_parts_list():
    counts = {label: count for label, count, _ in BOUGHT}
    totals = hardware_totals(PARTS)
    assert (counts["624 bearing"], counts["685 bearing"]) == (totals["624"], totals["685"])


def test_parts_boxes_hold_exactly_the_parts_list(p):
    """All blue boxes together ask for as many screws, nuts and inserts as there are."""
    asked = guide.asked(p)
    totals = {name: count for name, count in hardware_totals(PARTS).items()
              if name not in ("624", "685")}
    assert asked == totals
