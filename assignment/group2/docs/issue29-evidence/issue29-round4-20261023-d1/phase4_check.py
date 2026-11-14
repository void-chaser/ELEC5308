"""Round-4 phase 4.1/4.2 checks on the final-head regression runs."""
from __future__ import annotations

import argparse
import json
import pathlib
import sys


def read_rows(path):
    with pathlib.Path(path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def _adapter_report(run_dir: pathlib.Path) -> dict:
    return json.loads((run_dir / "adapter_report.json").read_text(encoding="utf-8"))


def adapter_status(run_dir: pathlib.Path):
    return _adapter_report(run_dir).get("status")


def adapter_assertion(run_dir: pathlib.Path, name: str):
    report = _adapter_report(run_dir)
    summary = report.get("bounded_runner_summary") or {}
    for item in summary.get("assertions", []):
        if item.get("assertion") == name:
            return item
    return None


def check_normal(run_dir: pathlib.Path) -> dict:
    trace = run_dir / "webots" / "ego_trace.jsonl"
    rows = list(read_rows(trace))
    summary = json.loads((run_dir / "issue21_analysis" / "summary.json")
                         .read_text(encoding="utf-8"))
    completion = next((row for row in rows if row.get("completion_feedback")), None)
    completion_time = (None if completion is None
                       else float(completion["simulation_time_s"]))
    window = [row for row in rows if completion_time is not None
              and abs(float(row["simulation_time_s"]) - completion_time) <= 1.0]
    zero_speed = [row for row in rows
                  if (row.get("speed_limit_sources") or {}).get("obstacles_mps") == 0.0]
    fusion = [(row.get("speed_limit_sources") or {}).get("range_fusion") for row in rows]
    fusion = [item for item in fusion if item]
    dropped = sum(int(item.get("dropped_detections") or 0) for item in fusion)
    skipped = [item for item in fusion if item.get("skipped_reason")]
    skipped_reasons = {}
    for item in skipped:
        skipped_reasons[item["skipped_reason"]] = skipped_reasons.get(
            item["skipped_reason"], 0) + 1
    completed_rows = [row for row in rows if row.get("final_gate_result") == "completed"]
    process = json.loads((run_dir / "webots" / "process.json").read_text(encoding="utf-8"))
    wall = float(process["wall_time_s"])
    sim = float(rows[-1]["simulation_time_s"]) if rows else 0.0
    return {
        "run_dir": str(run_dir),
        "cycles": len(rows),
        "runner_exit_code": process.get("exit_code"),
        "timed_out": process.get("timed_out"),
        "webots_wall_time_s": wall,
        "simulation_time_s": sim,
        "realtime_factor": sim / wall if wall else None,
        "analyzer_status": summary.get("status"),
        "analyzer_safety_status": summary.get("safety_status"),
        "invariant_violation_count": summary.get("invariant_violation_count"),
        "runner_status": adapter_status(run_dir),
        "verifier_completion": adapter_assertion(run_dir, "lane_change_complete"),
        "completion_time_s": completion_time,
        "completion_window_cycles": len(window),
        "completion_window_emergency_stops": sum(1 for row in window
                                                 if row.get("emergency_stop") is True),
        "completion_window_hold": sum(1 for row in window
                                      if row.get("lane_change_phase") == "HOLD"),
        "whole_run_hold": sum(1 for row in rows
                              if row.get("lane_change_phase") == "HOLD"),
        "zero_obstacle_speed_cycles": len(zero_speed),
        "fusion_cycles": len(fusion),
        "dropped_detections": dropped,
        "skipped_fusion_cycles": len(skipped),
        "skipped_reasons": skipped_reasons,
        "completed_label_rows": len(completed_rows),
        "completed_rows": [{"t": row["simulation_time_s"],
                            "reason": row.get("final_gate_reason")}
                           for row in completed_rows],
    }


def check_deny(run_dir: pathlib.Path) -> dict:
    summary = json.loads((run_dir / "issue21_analysis" / "summary.json")
                         .read_text(encoding="utf-8"))
    assertions = {item["assertion"]: item
                  for item in summary.get("scenario_assertions", [])}
    rows = list(read_rows(run_dir / "webots" / "ego_trace.jsonl"))
    return {
        "run_dir": str(run_dir),
        "analyzer_status": summary.get("status"),
        "safety_status": summary.get("safety_status"),
        "invariant_violation_count": summary.get("invariant_violation_count"),
        "minimum_waiting_body_clearance_m":
            summary.get("minimum_waiting_body_clearance_to_permission_boundary_m"),
        "minimum_body_clearance_m":
            summary.get("minimum_body_clearance_to_permission_boundary_m"),
        "wait_before_boundary": assertions.get("wait_before_boundary"),
        "completed_label_rows": [{"t": row["simulation_time_s"],
                                  "reason": row.get("final_gate_reason")}
                                 for row in rows
                                 if row.get("final_gate_result") == "completed"],
        "sample_count": summary.get("sample_count"),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--normal", required=True)
    parser.add_argument("--deny", default=None)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    report = {"normal_F_left": check_normal(pathlib.Path(args.normal))}
    if args.deny:
        report["no_permission_runtime_deny"] = check_deny(pathlib.Path(args.deny))
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
