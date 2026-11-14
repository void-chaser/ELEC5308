"""Phase 4 acceptance check for the issue #29 round-3 Webots runs.

Reads one run directory plus its console log and reports, from the raw
artefacts:

1. the runner verdict and exit code (quoted verbatim from the console tail);
2. the analyzer verdict (status / safety_status / invariant count);
3. the verifier verdict and the lane-change completion oracle;
4. the trace around the completion: emergency stops and HOLD cycles within
   +-1 s, and the whole-run HOLD count;
5. every cycle whose obstacle channel produced 0 m/s, with the geometry the
   planner reported, plus whether the range-scan fusion was active with the
   fields the trace contract requires;
6. the wall-clock / simulation ratio against the round-2 baseline.

Usage::

    python phase4_check.py --run <run dir> --console <console log> --out <json>
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys

ROUND2_REALTIME_FACTOR = 0.204
COMPLETION_WINDOW_S = 1.0


def read_json(path):
    try:
        return json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def console_verdict(path):
    """Return the last JSON object printed by the runner, or None."""
    text = pathlib.Path(path).read_text(encoding="utf-8", errors="replace")
    candidates = []
    depth = 0
    start = None
    for index, character in enumerate(text):
        if character == "{":
            if depth == 0:
                start = index
            depth += 1
        elif character == "}":
            depth -= 1
            if depth == 0 and start is not None:
                candidates.append(text[start:index + 1])
                start = None
    for candidate in reversed(candidates):
        try:
            value = json.loads(candidate)
        except ValueError:
            continue
        if isinstance(value, dict) and "status" in value:
            return value
    return None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True)
    parser.add_argument("--console", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    run = pathlib.Path(args.run)
    webots = run / "webots" if (run / "webots").exists() else run
    acceptance = read_json(webots / "acceptance_summary.json")
    process = read_json(webots / "process.json")
    analysis = read_json(run / "issue21_analysis" / "summary.json")
    verdict = console_verdict(args.console)

    trace_path = webots / "ego_trace.jsonl"
    rows = []
    if trace_path.exists():
        with trace_path.open(encoding="utf-8") as handle:
            for line in handle:
                line = line.strip()
                if line:
                    rows.append(json.loads(line))

    completion = (acceptance or {}).get("lane_change_completion_oracle") or {}
    completed_at = completion.get("completion_time_s") or completion.get("simulation_time_s")
    if completed_at is None:
        completed_at = next((float(row["simulation_time_s"]) for row in rows
                             if row.get("completed_lane_change_identity")), None)

    zero_cycles = []
    hold_cycles = []
    window_cycles = []
    fusion_cycles = 0
    lidar_fields_ok = 0
    fusion_totals = {"associated_detections": 0, "unassociated_camera_detections": 0,
                     "dropped_detections": 0, "lidar_only_count": 0}
    for row in rows:
        sources = row.get("speed_limit_sources") or {}
        fusion = sources.get("range_fusion")
        obstacle_speed = sources.get("obstacles_mps")
        if isinstance(fusion, dict):
            fusion_cycles += 1
            required = {"nearest_in_corridor", "associated_detections",
                        "unassociated_camera_detections", "dropped_detections",
                        "lidar_only_count"}
            if required.issubset(fusion):
                lidar_fields_ok += 1
            for key in fusion_totals:
                fusion_totals[key] += int(fusion.get(key) or 0)
        if obstacle_speed == 0.0:
            zero_cycles.append({
                "simulation_time_s": row["simulation_time_s"],
                "obstacle_nearest": sources.get("obstacle_nearest"),
                "planner_state": row.get("planner_state"),
                "lane_change_phase": row.get("lane_change_phase"),
                "fusion": fusion,
            })
        if row.get("lane_change_phase") == "HOLD":
            hold_cycles.append(row["simulation_time_s"])
        if completed_at is not None and abs(float(row["simulation_time_s"]) - completed_at) <= COMPLETION_WINDOW_S:
            window_cycles.append({
                "simulation_time_s": row["simulation_time_s"],
                "emergency_stop": row.get("emergency_stop"),
                "lane_change_phase": row.get("lane_change_phase"),
                "target_speed_mps": row.get("target_speed_mps"),
            })

    wall = (process or {}).get("wall_time_s")
    simulation_time = rows[-1]["simulation_time_s"] if rows else None
    realtime_factor = (simulation_time / wall) if wall else None

    checks = {
        "runner_final_pass_exit_zero": bool(
            verdict and verdict.get("status") == "FINAL_PASS"
            and verdict.get("bounded_runner_exit_code") == 0),
        "analyzer_pass_zero_invariants": bool(
            analysis and analysis.get("status") == "PASS"
            and analysis.get("safety_status") == "PASS"
            and analysis.get("invariant_violation_count") == 0),
        "verifier_complete": bool(completion.get("complete") is True),
        "completion_window_no_stop_no_hold": bool(
            window_cycles and all(
                item["emergency_stop"] is False and item["lane_change_phase"] != "HOLD"
                for item in window_cycles
            )),
        "no_hold_in_run": len(hold_cycles) == 0,
        "no_zero_speed_obstacle_cycles": len(zero_cycles) == 0,
        "range_fusion_in_trace": fusion_cycles > 0 and lidar_fields_ok == fusion_cycles,
        "no_slowdown_against_round2": bool(
            realtime_factor is not None
            and realtime_factor >= ROUND2_REALTIME_FACTOR * 0.70),
    }

    report = {
        "run": args.run,
        "console_verdict": verdict,
        "runner_exit_code": (verdict or {}).get("bounded_runner_exit_code"),
        "analyzer": {
            "status": (analysis or {}).get("status"),
            "safety_status": (analysis or {}).get("safety_status"),
            "invariant_violation_count": (analysis or {}).get("invariant_violation_count"),
            "sample_count": (analysis or {}).get("sample_count"),
        },
        "verifier": {
            "status": (acceptance or {}).get("status"),
            "complete": completion.get("complete"),
            "completion_time_s": completed_at,
        },
        "trace": {
            "rows": len(rows),
            "zero_speed_cycles": len(zero_cycles),
            "zero_cycle_details": zero_cycles[:10],
            "hold_cycles": len(hold_cycles),
            "completion_window_cycles": len(window_cycles),
            "completion_window_stops": [
                item for item in window_cycles if item["emergency_stop"]
                or item["lane_change_phase"] == "HOLD"
            ],
            "range_fusion_cycles": fusion_cycles,
            "range_fusion_fields_complete": lidar_fields_ok,
            "range_fusion_totals": fusion_totals,
        },
        "timing": {
            "wall_time_s": wall,
            "simulation_time_s": simulation_time,
            "realtime_factor": realtime_factor,
            "round2_realtime_factor": ROUND2_REALTIME_FACTOR,
        },
        "checks": checks,
        "overall": all(checks.values()),
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=2) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps({key: report[key] for key in
                      ("checks", "overall", "verifier", "timing", "trace")}, indent=2)[:4000])
    return 0 if report["overall"] else 1


if __name__ == "__main__":
    sys.exit(main())
