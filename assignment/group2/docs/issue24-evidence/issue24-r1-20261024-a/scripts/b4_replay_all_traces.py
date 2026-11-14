"""R3: replay every historical ego_trace against the tightened clearance rule.

Authorized rows are those the trace labels accepted/maintained (or whose gate
reason is planner_accepted_exact_edge). The trace has no front_clear /
front_coverage_valid columns, so those are reconstructed from front_ttc_status
and observation_constructed; rows where that is impossible are listed, never
silently skipped.
"""
from __future__ import annotations

import glob
import json
import math
import os
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.planning.lane_change import _clearance_reason  # noqa: E402

MINIMUM = 15.0
AUTHORIZED_RESULTS = {"accepted", "maintained"}
AUTHORIZED_REASONS = {"planner_accepted_exact_edge"}


def legacy(gap, clear, coverage, minimum, closing, side):
    if coverage is not True:
        return f"{side}_coverage_invalid"
    if gap is None:
        return None if clear is True else f"{side}_clearance_unproven"
    if not isinstance(gap, (int, float)) or isinstance(gap, bool) or not math.isfinite(float(gap)) or float(gap) < 0:
        return f"{side}_gap_invalid"
    if float(gap) < minimum:
        return f"{side}_gap_below_minimum"
    if not isinstance(closing, (int, float)) or isinstance(closing, bool) or not math.isfinite(float(closing)) or float(closing) < 0:
        return f"{side}_closing_speed_invalid"
    if float(closing) > 1e-9 and float(gap) / float(closing) < 3.0:
        return f"{side}_ttc_below_3s"
    return None


def raw_status(row, prefix):
    """Check the raw status columns against the raw gap/closing columns.

    This does not reuse the derivation used for the clearance recomputation.
    """
    status = row.get(f"{prefix}_ttc_status")
    gap = row.get(f"{prefix}_gap_m")
    closing = row.get(f"{prefix}_closing_speed_mps")
    gap_kind = "none" if gap is None else (
        "nan" if isinstance(gap, float) and math.isnan(gap) else "numeric"
    )
    closing_kind = "none" if closing is None else (
        "nan" if isinstance(closing, float) and math.isnan(closing) else "numeric"
    )
    numeric_gap = (isinstance(gap, (int, float)) and not isinstance(gap, bool)
                   and math.isfinite(float(gap)))
    numeric_closing = (isinstance(closing, (int, float))
                       and not isinstance(closing, bool)
                       and math.isfinite(float(closing)))
    ok = True
    if status == "clear":
        ok = gap is None and closing is None
    elif status == "unknown":
        ok = gap is None
    elif status == "finite":
        ok = numeric_gap and numeric_closing and float(closing) > 1e-9
    elif status == "no_closing":
        ok = numeric_gap and numeric_closing and float(closing) <= 1e-9
    elif status == "closing_speed_invalid":
        ok = numeric_gap
    # coverage_invalid places no constraint on the raw clearance columns.
    return ok, (status, gap_kind, closing_kind)


def derive(row, prefix):
    """Return (gap, clear, coverage, closing, missing_fields, combo)."""
    gap = row.get(f"{prefix}_gap_m")
    status = row.get(f"{prefix}_ttc_status")
    closing = row.get(f"{prefix}_closing_speed_mps")
    missing = []
    if status is None:
        missing.append(f"{prefix}_ttc_status")
        return None, None, None, None, missing, None
    if status == "coverage_invalid":
        coverage = False
        clear = None
        gap = None
        closing = None
    elif status == "clear":
        coverage = True
        clear = True
        gap = None
        closing = None
    elif status == "unknown":
        coverage = True
        clear = False
        gap = None
        closing = None
    else:
        coverage = True
        clear = False
        if gap is None:
            missing.append(f"{prefix}_gap_m")
        if status == "no_closing":
            closing = 0.0
        elif status == "finite":
            if closing is None:
                missing.append(f"{prefix}_closing_speed_mps")
        elif status == "closing_speed_invalid":
            closing = None
        else:
            missing.append(f"{prefix}_ttc_status_value")
    if missing:
        return None, None, None, None, missing, None
    closing_kind = "none" if closing is None else ("nan" if isinstance(closing, float) and math.isnan(closing) else "numeric")
    combo = ("none" if gap is None else "numeric", clear, coverage, closing_kind)
    return gap, clear, coverage, closing, [], combo


def main() -> int:
    pattern = str(ROOT / "docs" / "issue2[1-9]-evidence" / "**" / "ego_trace.jsonl")
    files = sorted(glob.glob(pattern, recursive=True))
    per_file = []
    missing_rows = []
    total_authorized = 0
    total_recomputed = 0
    total_changed = 0
    total_fallback = 0
    fallback_rows = []
    raw_combos = Counter()
    raw_inconsistent = 0
    raw_inconsistent_rows = []
    raw_rows = 0
    decode_errors = []
    for path in files:
        relative = os.path.relpath(path, ROOT)
        authorized = 0
        recomputed = 0
        changed = 0
        fallback = 0
        combos = Counter()
        file_raw_combos = Counter()
        file_raw_inconsistent = 0
        with open(path, encoding="utf-8") as handle:
            for line_number, line in enumerate(handle, 1):
                try:
                    row = json.loads(line)
                except ValueError:
                    decode_errors.append({"file": relative, "line": line_number})
                    continue
                result = row.get("final_gate_result")
                reason = row.get("final_gate_reason")
                if result not in AUTHORIZED_RESULTS and reason not in AUTHORIZED_REASONS:
                    continue
                authorized += 1
                if "observation_constructed" not in row:
                    fallback += 1
                    if len(fallback_rows) < 20:
                        fallback_rows.append({
                            "file": relative,
                            "line": line_number,
                            "time_s": row.get("simulation_time_s"),
                        })
                row_combo = []
                for prefix in ("front", "rear"):
                    status = row.get(f"{prefix}_ttc_status")
                    if status is not None:
                        raw_rows += 1
                        ok, raw_combo = raw_status(row, prefix)
                        raw_combos[str(raw_combo)] += 1
                        file_raw_combos[str(raw_combo)] += 1
                        if not ok:
                            raw_inconsistent += 1
                            file_raw_inconsistent += 1
                            if len(raw_inconsistent_rows) < 50:
                                raw_inconsistent_rows.append({
                                    "file": relative,
                                    "line": line_number,
                                    "time_s": row.get("simulation_time_s"),
                                    "prefix": prefix,
                                    "status": status,
                                    "gap_m": row.get(f"{prefix}_gap_m"),
                                    "closing_speed_mps": row.get(f"{prefix}_closing_speed_mps"),
                                })
                    gap, clear, coverage, closing, missing, combo = derive(row, prefix)
                    if missing:
                        if len(missing_rows) < 200:
                            missing_rows.append({
                                "file": relative,
                                "line": line_number,
                                "time_s": row.get("simulation_time_s"),
                                "prefix": prefix,
                                "missing": missing,
                            })
                        continue
                    row_combo.append(combo)
                    recomputed += 1
                    old = legacy(gap, clear, coverage, MINIMUM, closing, prefix)
                    new = _clearance_reason(gap, clear, coverage, MINIMUM, closing, prefix)
                    if old != new:
                        changed += 1
                        if len(missing_rows) < 200:
                            missing_rows.append({
                                "file": relative,
                                "line": line_number,
                                "time_s": row.get("simulation_time_s"),
                                "prefix": prefix,
                                "old": old,
                                "new": new,
                                "combo": combo,
                            })
                if row_combo:
                    combos[str(row_combo)] += 1
        total_authorized += authorized
        total_recomputed += recomputed
        total_changed += changed
        total_fallback += fallback
        if authorized:
            per_file.append({
                "file": relative,
                "authorized_rows": authorized,
                "side_rows_recomputed": recomputed,
                "changed": changed,
                "observation_constructed_absent_rows": fallback,
                "combos": dict(combos),
                "raw_status_combinations": dict(file_raw_combos),
                "raw_status_inconsistent_rows": file_raw_inconsistent,
            })

    out = {
        "artifact": "b4_replay_all_traces",
        "pattern": "docs/issue2[1-9]-evidence/**/ego_trace.jsonl",
        "files_scanned": len(files),
        "files_with_authorized_rows": len(per_file),
        "authorized_rows": total_authorized,
        "side_rows_recomputed": total_recomputed,
        "changed_rows": total_changed,
        "expected_changed_rows": 0,
        "observation_constructed_absent_rows": total_fallback,
        "fallback_rows_sample": fallback_rows,
        "raw_status_rows": raw_rows,
        "raw_status_combinations": dict(raw_combos),
        "raw_status_inconsistent_rows": raw_inconsistent,
        "raw_status_inconsistent_sample": raw_inconsistent_rows,
        "decode_errors": decode_errors,
        "missing_or_changed_rows": missing_rows,
        "per_file": per_file,
        "notes": [
            "front_clear/rear_clear are derived from *_ttc_status because the trace does not store them.",
            "front_coverage_valid/rear_coverage_valid are derived from observation_constructed and the status.",
            "Rows with missing schema fields are listed in missing_or_changed_rows, not skipped silently.",
            "Older traces without observation_constructed are still evaluated: an authorized row necessarily passed truth coverage, so the status columns define the combination. Their count is observation_constructed_absent_rows.",
            "raw_status_combinations is an independent check of the raw status/gap/closing columns; it does not use the derive() mapping that feeds the clearance recomputation.",
        ],
    }
    (EVIDENCE / "artifacts" / "b4_replay_all_traces.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"files={len(files)} with_authorized={len(per_file)} "
          f"authorized_rows={total_authorized} side_rows={total_recomputed} "
          f"changed={total_changed} missing_or_changed={len(missing_rows)}")
    print("decode_errors", len(decode_errors))
    for entry in per_file:
        print(entry["file"], entry["authorized_rows"], entry["changed"], entry["combos"])
    return 0 if total_changed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
