"""Check the six round-2 acceptance criteria on one runner output directory.

Usage: python check_acceptance.py <run-dir> [--console <console.log>]
"""
from __future__ import annotations

import json
import sys
from pathlib import Path


def _load_json(path: Path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _read_text(path: Path) -> str:
    raw = path.read_bytes()
    if raw[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return raw.decode("utf-16")
    return raw.decode("utf-8-sig", "replace")


def _trace_rows(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]


def main(argv: list[str]) -> int:
    run_dir = Path(argv[1])
    console = (Path(argv[3]) if len(argv) > 3 and argv[2] == "--console"
               else run_dir.with_suffix(".console.log"))
    rows = _trace_rows(run_dir / "webots" / "ego_trace.jsonl")
    analysis = _load_json(run_dir / "issue21_analysis" / "summary.json") or {}
    acceptance = _load_json(run_dir / "webots" / "acceptance_summary.json") or {}

    console_text = _read_text(console) if console.is_file() else ""
    status = None
    exit_code = None
    for line in console_text.splitlines():
        text = line.strip()
        if text.startswith('"status"'):
            status = text.split(":", 1)[1].strip().strip('",')
        if text.startswith('"bounded_runner_exit_code"'):
            try:
                exit_code = int(text.split(":", 1)[1].strip().strip(","))
            except ValueError:
                pass

    oracle = acceptance.get("lane_change_completion_oracle") or {}
    completion_time = oracle.get("identity_completion_feedback_time_s")

    def near_completion(row) -> bool:
        if completion_time is None:
            return False
        stamp = row.get("simulation_time_s")
        return isinstance(stamp, (int, float)) and abs(float(stamp) - float(completion_time)) <= 1.0

    window = [row for row in rows if near_completion(row)]
    window_stops = [row["simulation_time_s"] for row in window if row.get("emergency_stop") is True]
    window_holds = [row["simulation_time_s"] for row in window
                    if row.get("lane_change_phase") == "HOLD"
                    or float(row.get("target_speed_mps") or 0.0) == 0.0]
    zero_obstacle = [row for row in rows
                     if (row.get("speed_limit_sources") or {}).get("obstacles_mps") == 0]
    nearest = [row["speed_limit_sources"]["obstacle_nearest"] for row in rows
               if (row.get("speed_limit_sources") or {}).get("obstacle_nearest")]
    visibility_recorded = [item for item in nearest
                           if "ground_contact_visible" in item]
    visibility_false = [item for item in visibility_recorded
                        if item.get("ground_contact_visible") is False]
    faults = [row["simulation_time_s"] for row in rows
              if row.get("test_fault_injected") is not None]

    checks = {
        "1_console_status": {
            "status": status,
            "bounded_runner_exit_code": exit_code,
            "pass": bool(status not in (None, "RUNNER_FAILED") and exit_code == 0),
        },
        "2_issue21_analysis": {
            "status": analysis.get("status"),
            "safety_status": analysis.get("safety_status"),
            "invariant_violation_count": analysis.get("invariant_violation_count"),
            "pass": bool(analysis.get("status") == "PASS"
                         and analysis.get("safety_status") == "PASS"
                         and analysis.get("invariant_violation_count") == 0),
        },
        "3_completion_oracle": {
            "complete": oracle.get("complete"),
            "identity_completion_feedback_rows": oracle.get("identity_completion_feedback_rows"),
            "completion_time_s": completion_time,
            "pass": bool(oracle.get("complete") is True
                         and (oracle.get("identity_completion_feedback_rows") or 0) >= 1),
        },
        "4_no_stop_or_hold_near_completion": {
            "window_rows": len(window),
            "emergency_stop_rows": window_stops,
            "hold_or_zero_target_rows": window_holds[:20],
            "pass": bool(window and not window_stops and not window_holds),
        },
        "5_no_parked_car_stop": {
            "obstacles_mps_zero_cycles": len(zero_obstacle),
            "obstacle_nearest_rows": len(nearest),
            "visibility_field_rows": len(visibility_recorded),
            "visibility_false_rows": len(visibility_false),
            "distinct_obstacles": sorted({(item.get("class_name"),
                                           round(float(item.get("distance_m") or 0.0), 1))
                                          for item in nearest}),
            "pass": bool(not zero_obstacle and visibility_recorded),
        },
        "6_no_fault_injection": {
            "non_null_rows": faults,
            "pass": not faults,
        },
    }
    overall = all(item["pass"] for item in checks.values())
    print(json.dumps({"run_dir": str(run_dir), "overall": overall, "checks": checks}, indent=2))
    return 0 if overall else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
