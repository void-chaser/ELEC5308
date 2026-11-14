"""Diagnose why the dynamic-rear actor_gap_window trigger did or did not fire."""
from __future__ import annotations

import json
import sys
from pathlib import Path


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def stable_history(end, recent, actor, window, target, speed_tol, derivative_tol):
    samples = [row for row in recent
               if row.get("def") == actor and end - row["simulation_time_s"] <= window]
    if len(samples) < 3:
        return False, "fewer_than_3_samples", None
    if samples[0]["simulation_time_s"] > end - window:
        return False, "no_full_0.5s_history", samples[0]["simulation_time_s"]
    for row in samples:
        derivative = row.get("position_derivative_along_lane_mps")
        if derivative is None or abs(derivative - target) > derivative_tol:
            return False, "derivative_out_of_tolerance", row["simulation_time_s"]
        if abs(row["velocity_along_lane_mps"] - target) > speed_tol:
            return False, "speed_out_of_tolerance", row["simulation_time_s"]
    return True, "ok", samples[0]["simulation_time_s"]


def main():
    run_dir = Path(sys.argv[1])
    config = json.loads((run_dir / "scenario.json").read_text(encoding="utf-8"))
    trigger = config["request_trigger"]
    trace = read_jsonl(run_dir / "ego_trace.jsonl")
    motion = read_jsonl(run_dir / "actor_motion.jsonl")
    events = read_jsonl(run_dir / "supervisor_runtime.jsonl")
    actor = trigger["actor_def"]
    tangent = trigger["lane_tangent_xy"]
    low, high = trigger["gap_window_m"]
    target = trigger["rear_speed_mps"]
    speed_tol = trigger.get("speed_tolerance_mps", 0.5)
    derivative_tol = trigger.get("derivative_tolerance_mps", 1.0)
    ego_window = trigger.get("ego_speed_window_mps", [0, 100])
    window = trigger.get("stable_window_s", 0.5)
    reasons = {}
    in_window = 0
    first_in_window = None
    index = 0
    for row in trace:
        while index < len(motion) and motion[index]["simulation_time_s"] <= row["simulation_time_s"]:
            index += 1
        if index == 0:
            continue
        actor_row = motion[index - 1]
        ego = row["ego_position_xy_m"]
        delta = ((actor_row["position_xy_m"][0] - ego[0]) * tangent[0]
                 + (actor_row["position_xy_m"][1] - ego[1]) * tangent[1])
        gap = -delta
        if not low <= gap <= high:
            continue
        in_window += 1
        ego_speed = abs(float(row["ego_speed_mps"]) * tangent[0]
                        + 0.0)
        okay, reason, detail = stable_history(
            actor_row["simulation_time_s"], motion[:index], actor,
            window, target, speed_tol, derivative_tol)
        if not (ego_window[0] <= ego_speed <= ego_window[1]):
            okay, reason = False, "ego_speed_out_of_window"
        if delta >= 0:
            okay, reason = False, "actor_not_behind"
        if abs(actor_row["velocity_along_lane_mps"] - target) > speed_tol:
            okay, reason = False, "projected_speed_out_of_tolerance"
        reasons[reason] = reasons.get(reason, 0) + 1
        if first_in_window is None:
            first_in_window = {"t": row["simulation_time_s"], "gap": gap,
                               "ego_speed": row["ego_speed_mps"], "reason": reason,
                               "stable_detail_age": detail}
    report = {
        "actor": actor,
        "gap_window_m": [low, high],
        "stable_window_s": window,
        "trigger_written": any(row.get("event") == "production_navigation_request_written"
                               for row in events),
        "ticks_inside_gap_window": in_window,
        "blocking_reason_counts": reasons,
        "first_in_window_sample": first_in_window,
    }
    out = run_dir / "trigger_diagnosis.json"
    out.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
