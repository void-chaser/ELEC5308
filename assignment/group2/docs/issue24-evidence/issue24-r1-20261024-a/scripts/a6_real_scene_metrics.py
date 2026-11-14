"""A6: real-scene metrics for H6 (centre gap), H7 (tracking) and H9 (offset growth)."""
from __future__ import annotations

import glob
import json
import math
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = Path(__file__).resolve().parents[1]

EGO_REAR_OVERHANG_M = 0.8775
EGO_FRONT_OVERHANG_M = 3.6775
PRIUS_REAR_OVERHANG_M = 0.70
PRIUS_FRONT_OVERHANG_M = 3.50
ARRIVAL_TOLERANCE_M = 1.5
DETAILED = [
    ("normal_F_left", "docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left/webots/ego_trace.jsonl"),
    ("front_and_rear_far_B_right",
     "docs/issue22-evidence/issue22-r3-20261023-a/front_and_rear_far_B_right/ego_trace.jsonl"),
    ("open_lane_B_left", "docs/issue22-evidence/issue22-r2-20261023-a/open_lane_B_left/ego_trace.jsonl"),
    ("front_and_rear_far_F_left",
     "docs/issue22-evidence/issue22-r3-20261023-a/front_and_rear_far_F_left/webots/ego_trace.jsonl"),
    ("front_gap_below_15_B_right",
     "docs/issue22-evidence/issue22-r3-20261023-a/front_gap_below_15_B_right/webots/ego_trace.jsonl"),
    ("issue29_approach_8mps",
     "docs/issue29-evidence/issue29-round4-20261023-d1/approach-8mps/ego_trace.jsonl"),
]


def read_rows(path):
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            yield json.loads(line)


def execution_stats(rows):
    executing = [row for row in rows if row.get("planner_state") == "EXECUTING"]
    if not executing:
        return None
    offsets = [float(row["lateral_offset_m"]) for row in executing
               if row.get("lateral_offset_m") is not None]
    heading_errors = [abs(float(row["ego_heading_error_rad"])) for row in executing
                      if row.get("ego_heading_error_rad") is not None]
    start_sign = 1.0 if offsets[0] >= 0.0 else -1.0
    violations = []
    previous = None
    for row in executing:
        offset = row.get("lateral_offset_m")
        if offset is None:
            previous = None
            continue
        if previous is not None:
            delta = abs(float(offset)) - abs(float(previous["lateral_offset_m"]))
            if delta > 1e-3:
                heading_change = math.degrees(
                    float(row["ego_heading_rad"]) - float(previous["ego_heading_rad"])
                )
                violations.append({
                    "time_s": row["simulation_time_s"],
                    "previous_time_s": previous["simulation_time_s"],
                    "offset_m": float(offset),
                    "previous_offset_m": float(previous["lateral_offset_m"]),
                    "abs_increase_m": delta,
                    "heading_rad": float(row["ego_heading_rad"]),
                    "heading_change_deg": heading_change,
                    "heading_error_deg": (None if row.get("ego_heading_error_rad") is None
                                           else math.degrees(float(row["ego_heading_error_rad"]))),
                    "speed_mps": row.get("ego_speed_mps"),
                    "in_arrival_segment": abs(float(offset)) <= ARRIVAL_TOLERANCE_M,
                    "crossed_target": (1.0 if float(offset) >= 0.0 else -1.0) != start_sign,
                    "cause": (
                        "post_arrival_overshoot" if (
                            (1.0 if float(offset) >= 0.0 else -1.0) != start_sign
                            and abs(float(offset)) <= ARRIVAL_TOLERANCE_M)
                        else "heading_change_coupled" if abs(heading_change) >= 0.5
                        else "lateral_motion_away_from_centre"
                    ),
                })
        previous = row
    first, last = offsets[0], offsets[-1]
    quarter = offsets[len(offsets) // 4]
    middle = offsets[len(offsets) // 2]
    three_quarter = offsets[(3 * len(offsets)) // 4]
    residual = sum(offsets[-5:]) / min(5, len(offsets))
    return {
        "execution_rows": len(executing),
        "start_time_s": executing[0]["simulation_time_s"],
        "end_time_s": executing[-1]["simulation_time_s"],
        "offset_start_m": first,
        "offset_quarter_m": quarter,
        "offset_middle_m": middle,
        "offset_three_quarter_m": three_quarter,
        "offset_end_m": last,
        "arrival_residual_mean_last5_m": residual,
        "max_abs_offset_m": max(abs(value) for value in offsets),
        "max_abs_heading_error_deg": (max(heading_errors) * 180.0 / math.pi
                                       if heading_errors else None),
        "offset_growth_violations": violations,
    }


def gap_stats(rows):
    front = [float(row["front_gap_m"]) for row in rows
             if isinstance(row.get("front_gap_m"), (int, float))]
    rear = [float(row["rear_gap_m"]) for row in rows
            if isinstance(row.get("rear_gap_m"), (int, float))]
    return {
        "rows_with_front_gap": len(front),
        "min_front_centre_gap_m": min(front) if front else None,
        "min_front_bumper_gap_m": (min(front) - EGO_FRONT_OVERHANG_M - PRIUS_REAR_OVERHANG_M
                                    if front else None),
        "rows_with_rear_gap": len(rear),
        "min_rear_centre_gap_m": min(rear) if rear else None,
        "min_rear_bumper_gap_m": (min(rear) - EGO_REAR_OVERHANG_M - PRIUS_FRONT_OVERHANG_M
                                   if rear else None),
        "centre_gap_semantics": (
            "nearest target-lane actor centre to ego origin along the lane; "
            "actor origins are rear-axle poses as well"
        ),
        "bumper_conversion": {
            "ego_front_overhang_m": EGO_FRONT_OVERHANG_M,
            "ego_rear_overhang_m": EGO_REAR_OVERHANG_M,
            "prius_front_overhang_m": PRIUS_FRONT_OVERHANG_M,
            "prius_rear_overhang_m": PRIUS_REAR_OVERHANG_M,
            "source": "examples/webots_demo/tools/generate_issue22_city_matrix.py:40-47",
            "fifteen_metre_centre_front_bumper_gap_m": (
                15.0 - EGO_FRONT_OVERHANG_M - PRIUS_REAR_OVERHANG_M
            ),
            "fifteen_metre_centre_rear_bumper_gap_m": (
                15.0 - EGO_REAR_OVERHANG_M - PRIUS_FRONT_OVERHANG_M
            ),
            "ego_length_m": EGO_FRONT_OVERHANG_M + EGO_REAR_OVERHANG_M,
            "prius_length_m": PRIUS_FRONT_OVERHANG_M + PRIUS_REAR_OVERHANG_M,
        },
    }


def scan_all_runs():
    """Find every run that actually executed a change, grouped by direction/side."""
    summary = {}
    pattern = str(ROOT / "docs" / "issue22-evidence" / "**" / "ego_trace.jsonl")
    for path in glob.glob(pattern, recursive=True):
        relative = os.path.relpath(path, ROOT)
        count = 0
        offsets = []
        direction = side = scenario = None
        with open(path, encoding="utf-8") as handle:
            for line in handle:
                if '"planner_state":"EXECUTING"' not in line:
                    continue
                row = json.loads(line)
                count += 1
                direction = row.get("direction") or direction
                side = row.get("side") or side
                scenario = row.get("scenario_id") or scenario
                if isinstance(row.get("lateral_offset_m"), (int, float)):
                    offsets.append(float(row["lateral_offset_m"]))
        if count:
            key = f"{direction}_{side}"
            entry = summary.setdefault(key, {"runs": [], "total_execution_rows": 0})
            entry["runs"].append({
                "path": relative,
                "scenario_id": scenario,
                "execution_rows": count,
                "offset_first_m": offsets[0] if offsets else None,
                "offset_last_m": offsets[-1] if offsets else None,
            })
            entry["total_execution_rows"] += count
    return summary


def main() -> int:
    runs = {}
    for name, relative in DETAILED:
        path = ROOT / relative
        if not path.exists():
            runs[name] = {"missing": relative}
            continue
        rows = list(read_rows(path))
        runs[name] = {
            "trace": relative,
            "execution": execution_stats(rows),
            "gaps": gap_stats(rows),
            "direction": next((row.get("direction") for row in rows if row.get("direction")), None),
            "side": next((row.get("side") for row in rows if row.get("side")), None),
        }

    out = {
        "artifact": "a6_real_scene_metrics",
        "runs": runs,
        "all_issue22_runs_with_execution": scan_all_runs(),
        "notes": {
            "arrival_residual": "mean of the last five EXECUTING lateral_offset_m values",
            "offset_growth_threshold_m": 0.001,
            "arrival_tolerance_m": ARRIVAL_TOLERANCE_M,
        },
    }
    (EVIDENCE / "artifacts" / "real_scene_metrics.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    for name, data in runs.items():
        if "execution" not in data or data["execution"] is None:
            print(f"{name}: no execution")
            continue
        ex = data["execution"]
        print(f"{name}: exec_rows={ex['execution_rows']} start={ex['offset_start_m']:.4f} "
              f"end={ex['offset_end_m']:.4f} residual={ex['arrival_residual_mean_last5_m']:.4f} "
              f"max_abs={ex['max_abs_offset_m']:.3f} "
              f"max_heading_err_deg={ex['max_abs_heading_error_deg']:.2f} "
              f"growth={len(ex['offset_growth_violations'])}")
        for violation in ex["offset_growth_violations"]:
            print("  GROWTH", {k: violation[k] for k in
                  ("time_s", "offset_m", "abs_increase_m", "heading_change_deg", "cause")})
        gaps = data["gaps"]
        print(f"  gaps front(n={gaps['rows_with_front_gap']}) min_centre={gaps['min_front_centre_gap_m']} "
              f"min_bumper={gaps['min_front_bumper_gap_m']} rear(n={gaps['rows_with_rear_gap']}) "
              f"min_centre={gaps['min_rear_centre_gap_m']} min_bumper={gaps['min_rear_bumper_gap_m']}")
    print("EXECUTION_BY_DIRECTION_SIDE:", json.dumps(out["all_issue22_runs_with_execution"], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
