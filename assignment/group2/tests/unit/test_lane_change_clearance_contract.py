"""Exhaustive clearance truth table for the issue-#24 observation contract."""
from __future__ import annotations

import itertools
import math

import pytest

from group2_autonomy.planning.lane_change import _clearance_reason

COVERAGES = [True, False, None, 1]
CLEARS = [True, False, None, 1]
GAPS = [None, float("nan"), -1, 0, 14.99, 15, 30]
CLOSINGS = [None, float("nan"), -1, 0, 4.99, 5, 20]
CASES = list(itertools.product(COVERAGES, CLEARS, GAPS, CLOSINGS))
MINIMUM = 15.0


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _legacy_clearance_reason(gap, clear, coverage, minimum, closing_speed, side):
    """The pre-#24-B4 implementation, copied verbatim for the negative control."""
    if coverage is not True:
        return f"{side}_coverage_invalid"
    if gap is None:
        return None if clear is True else f"{side}_clearance_unproven"
    if not _finite(gap) or float(gap) < 0:
        return f"{side}_gap_invalid"
    if float(gap) < minimum:
        return f"{side}_gap_below_minimum"
    if not _finite(closing_speed) or float(closing_speed) < 0:
        return f"{side}_closing_speed_invalid"
    if float(closing_speed) > 1e-9 and float(gap) / float(closing_speed) < 3.0:
        return f"{side}_ttc_below_3s"
    return None


def _expected(gap, clear, coverage, minimum, closing_speed, side):
    """Independent statement of the strict contract (do not call the production code)."""
    if coverage is not True:
        return f"{side}_coverage_invalid"
    if not isinstance(clear, bool):
        return f"{side}_clearance_inconsistent"
    if gap is None:
        if clear is not True:
            return f"{side}_clearance_unproven"
        if closing_speed is not None:
            return f"{side}_clearance_inconsistent"
        return None
    if clear is True:
        return f"{side}_clearance_inconsistent"
    if not _finite(gap) or float(gap) < 0:
        return f"{side}_gap_invalid"
    if float(gap) < minimum:
        return f"{side}_gap_below_minimum"
    if not _finite(closing_speed) or float(closing_speed) < 0:
        return f"{side}_closing_speed_invalid"
    if float(closing_speed) > 1e-9 and float(gap) / float(closing_speed) < 3.0:
        return f"{side}_ttc_below_3s"
    return None


@pytest.mark.parametrize(("coverage", "clear", "gap", "closing"), CASES)
def test_clearance_truth_table_entry(coverage, clear, gap, closing):
    assert _clearance_reason(gap, clear, coverage, MINIMUM, closing, "front") == (
        _expected(gap, clear, coverage, MINIMUM, closing, "front")
    )


def test_legacy_implementation_differs_on_exactly_the_146_contract_rows():
    differing = []
    same = 0
    for coverage, clear, gap, closing in CASES:
        old = _legacy_clearance_reason(gap, clear, coverage, MINIMUM, closing, "front")
        new = _clearance_reason(gap, clear, coverage, MINIMUM, closing, "front")
        if old != new:
            differing.append((coverage, clear, gap, closing, old, new))
        else:
            same += 1
    assert len(CASES) == 784
    assert len(differing) == 146
    assert same == 638
    assert all(new == "front_clearance_inconsistent" for *_, _old, new in differing)


def test_side_prefix_is_applied_to_every_reason():
    for side in ("front", "rear", "source_front", "source_rear"):
        assert _clearance_reason(10.0, False, True, MINIMUM, 0.0, side) == (
            f"{side}_gap_below_minimum"
        )
        assert _clearance_reason(20.0, True, True, MINIMUM, 0.0, side) == (
            f"{side}_clearance_inconsistent"
        )
        assert _clearance_reason(None, True, True, MINIMUM, 1.0, side) == (
            f"{side}_clearance_inconsistent"
        )
