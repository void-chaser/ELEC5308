"""A4: exhaust the clearance truth table and compare current vs proposed semantics."""
from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(CONTROLLER)]

from group2_autonomy.planning.lane_change import _clearance_reason

COVERAGES = [True, False, None, 1]
CLEARS = [True, False, None, 1]
GAPS = [None, float("nan"), -1, 0, 14.99, 15, 30]
CLOSINGS = [None, float("nan"), -1, 0, 4.99, 5, 20]
TRACES = [
    "docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left/webots/ego_trace.jsonl",
    "docs/issue22-evidence/issue22-r3-20261023-a/front_and_rear_far_B_right/ego_trace.jsonl",
    "docs/issue22-evidence/issue22-r2-20261023-a/open_lane_B_left/ego_trace.jsonl",
]


def finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def expected_reason(coverage, clear, gap, closing, minimum=15.0, side="front"):
    if coverage is not True:
        return f"{side}_coverage_invalid"
    if not isinstance(clear, bool):
        return f"{side}_clearance_inconsistent"
    if gap is None:
        if clear is not True:
            return f"{side}_clearance_unproven"
        if closing is not None:
            return f"{side}_clearance_inconsistent"
        return None
    if clear is True:
        return f"{side}_clearance_inconsistent"
    if not finite(gap) or float(gap) < 0:
        return f"{side}_gap_invalid"
    if float(gap) < minimum:
        return f"{side}_gap_below_minimum"
    if not finite(closing) or float(closing) < 0:
        return f"{side}_closing_speed_invalid"
    if float(closing) > 1e-9 and float(gap) / float(closing) < 3.0:
        return f"{side}_ttc_below_3s"
    return None


def main() -> int:
    rows = []
    differing = 0
    for coverage, clear, gap, closing in itertools.product(COVERAGES, CLEARS, GAPS, CLOSINGS):
        current = _clearance_reason(gap, clear, coverage, 15.0, closing, "front")
        expected = expected_reason(coverage, clear, gap, closing)
        diff = current != expected
        differing += diff
        rows.append({
            "coverage": ({"nan": "NaN"}.get(repr(coverage), coverage) if not isinstance(coverage, str) else coverage),
            "clear": clear,
            "gap": ("NaN" if isinstance(gap, float) and math.isnan(gap) else gap),
            "closing": ("NaN" if isinstance(closing, float) and math.isnan(closing) else closing),
            "current": current,
            "expected": expected,
            "differs": diff,
        })

    combos = {}
    for path in TRACES:
        for line in (ROOT / path).read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            status = row.get("front_ttc_status")
            if status is None:
                continue
            key = (row.get("front_gap_m") is None, status)
            combos[key] = combos.get(key, 0) + 1

    out = {
        "artifact": "clearance_truth_table",
        "minimum_gap_m": 15.0,
        "domain": {
            "coverage": COVERAGES,
            "clear": CLEARS,
            "gap": ["None", "NaN", -1, 0, 14.99, 15, 30],
            "closing": ["None", "NaN", -1, 0, 4.99, 5, 20],
        },
        "rows": rows,
        "row_count": len(rows),
        "differing_rows": differing,
        "current_semantics": (
            "coverage must be True; gap=None is clear iff clear is True (closing ignored); "
            "numeric gap ignores clear entirely; then finite/non-negative gap, >=15 m, "
            "finite/non-negative closing, TTC>=3 s"
        ),
        "proposed_semantics": (
            "coverage must be True; clear must be a strict bool; gap=None requires clear=True "
            "AND closing=None; a numeric gap requires clear=False; then the existing floor, "
            "closing and TTC checks. Contradictions use {side}_clearance_inconsistent."
        ),
        "builder_output_combinations": (
            "lane_change_observation._lane_clearance only emits "
            "(gap=None, closing=None, clear=True, coverage=True) when no actor is in the lane, "
            "or (gap=numeric, closing=numeric, clear=False, coverage=True) when an actor is. "
            "Ambiguity/projection failure returns before the observation is built. "
            "No existing builder path can produce a contradiction, so tightening cannot "
            "cause a false rejection of a builder-qualified observation."
        ),
        "observed_trace_combinations": [
            {"gap_is_none": key[0], "front_ttc_status": key[1], "count": count}
            for key, count in sorted(combos.items(), key=lambda item: str(item[0]))
        ],
    }
    (EVIDENCE / "artifacts" / "clearance_truth_table.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False, default=str) + "\n", encoding="utf-8")
    print(f"rows={len(rows)} differing={differing}")
    for row in rows:
        if row["differs"]:
            print("DIFF", row)
    print("TRACE_COMBOS", out["observed_trace_combinations"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
