"""Summarise one Issue #22 Tier A run for RUN_LOG.md (read-only)."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path


def read_jsonl(path):
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8", errors="replace").splitlines()
            if line.strip()]


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def r1_checks(motion, packets, actor_def):
    by_time = {}
    for packet in packets:
        payload = packet.get("payload") or {}
        if (packet.get("channel") != 42
                or payload.get("source") != "webots_supervisor_world_truth"
                or not finite(payload.get("timestamp_s"))):
            continue
        by_time.setdefault(round(float(payload["timestamp_s"]), 6), []).append(payload)
    max_speed_error = 0.0
    max_derivative_error = 0.0
    correlated = 0
    rows = 0
    for row in motion:
        if row.get("def") != actor_def:
            continue
        derivative = row.get("position_derivative_along_lane_mps")
        if finite(derivative):
            max_derivative_error = max(
                max_derivative_error,
                abs(float(row["velocity_along_lane_mps"]) - float(derivative)))
        for payload in by_time.get(round(float(row["simulation_time_s"]), 6), []):
            actor = next((item for item in payload.get("actors", [])
                          if item.get("def") == actor_def), None)
            if actor is None:
                continue
            rows += 1
            error = max(abs(float(row["supervisor_velocity_xy_mps"][0]) - float(actor["vx_mps"])),
                        abs(float(row["supervisor_velocity_xy_mps"][1]) - float(actor["vy_mps"])))
            max_speed_error = max(max_speed_error, error)
            correlated += error <= 1e-4
            break
    return {
        "motion_rows": len([row for row in motion if row.get("def") == actor_def]),
        "packet_matched_rows": rows,
        "packet_speed_matches_1e-4": correlated,
        "max_abs_packet_vs_motion_speed_mps": max_speed_error,
        "max_abs_getvelocity_vs_derivative_mps": max_derivative_error,
    }


def dynamic_summary(events, trace):
    branch = "rear_ttc_below_3s"
    trigger = next((row for row in events
                    if row.get("event") == "production_navigation_request_written"), None)
    branch_rows = [row for row in trace if row.get("final_gate_reason") == branch]
    best = []
    current = []
    previous = None
    for row in trace:
        if row.get("final_gate_reason") == branch:
            stamp = float(row["simulation_time_s"])
            if previous is not None and (stamp <= previous or stamp - previous > 0.12):
                current = []
            current.append(row)
            previous = stamp
            if len(current) > len(best):
                best = list(current)
        else:
            current = []
            previous = None
    gaps = [float(row["rear_gap_m"]) for row in trace if finite(row.get("rear_gap_m"))]
    return {
        "trigger_time_s": None if trigger is None else trigger.get("simulation_time_s"),
        "first_branch_row_time_s": None if not branch_rows else branch_rows[0]["simulation_time_s"],
        "branch_row_count": len(branch_rows),
        "longest_branch_span_s": (0.0 if not best else
                                  float(best[-1]["simulation_time_s"])
                                  - float(best[0]["simulation_time_s"])),
        "last_rear_gap_m": gaps[-1] if gaps else None,
        "min_rear_gap_m": min(gaps) if gaps else None,
    }


def first_denied(trace):
    for row in trace:
        if row.get("final_gate_result") == "denied":
            return {key: row.get(key) for key in (
                "simulation_time_s", "packet_timestamp_s", "observation_timestamp_s",
                "packet_age_s", "front_gap_m", "rear_gap_m", "front_closing_speed_mps",
                "rear_closing_speed_mps", "front_ttc_s", "rear_ttc_s",
                "final_gate_reason", "builder_denial_reason", "coverage_valid")}
    return None


def fault_summary(events, trace):
    started = [row for row in events if row.get("event") == "fault_started"]
    recovered = [row for row in events if row.get("event") == "fault_recovered"]
    start = started[0]["simulation_time_s"] if started else None
    end = recovered[0]["simulation_time_s"] if recovered else None
    during = [row for row in trace if start is not None and end is not None
              and start <= float(row["simulation_time_s"]) <= end]
    unsafe = [row for row in during
              if row.get("final_gate_result") in ("accepted", "maintained")]
    hold = [row for row in during if row.get("emergency_stop") is True]
    fresh_after = [row for row in trace if end is not None
                   and float(row["simulation_time_s"]) > end
                   and row.get("coverage_valid") is True
                   and finite(row.get("packet_age_s"))
                   and 0 <= float(row["packet_age_s"]) <= 0.15]
    executing = [row for row in trace if row.get("planner_state") == "EXECUTING"]
    return {
        "started_time_s": start,
        "recovered_time_s": end,
        "during_fault_rows": len(during),
        "authorized_rows_during_fault": len(unsafe),
        "emergency_stop_rows": len(hold),
        "hold_span_s": (0.0 if not hold else
                        float(hold[-1]["simulation_time_s"])
                        - float(hold[0]["simulation_time_s"])),
        "first_executing_time_s": None if not executing else executing[0]["simulation_time_s"],
        "first_fresh_packet_after_recovery_s": None if not fresh_after else
        fresh_after[0]["simulation_time_s"],
        "coverage_invalid_rows": sum(1 for row in trace if row.get("coverage_valid") is not True),
        "registry_mismatch_rows": sum(1 for row in trace
                                      if row.get("final_gate_reason")
                                      == "truth_actor_registry_mismatch"),
    }


def main():
    run_dir = Path(sys.argv[1])
    summary = json.loads((run_dir / "acceptance_summary.json").read_text(encoding="utf-8"))
    config = json.loads((run_dir / "scenario.json").read_text(encoding="utf-8"))
    trace = read_jsonl(run_dir / "ego_trace.jsonl")
    motion = read_jsonl(run_dir / "actor_motion.jsonl")
    packets = read_jsonl(run_dir / "publisher_packets.jsonl")
    events = read_jsonl(run_dir / "supervisor_runtime.jsonl")
    actor = next((item["def"] for item in config.get("actors", [])
                  if item.get("control_mode") == "physics_solid_constant_velocity"), None)
    report = {
        "scenario_id": summary.get("scenario_id"),
        "status": summary.get("status"),
        "runtime_status": summary.get("runtime_status"),
        "wall_time_s": summary.get("webots_process", {}).get("wall_time_s"),
        "timed_out": summary.get("webots_process", {}).get("timed_out"),
        "exit_code": summary.get("webots_process", {}).get("exit_code"),
        "trace_rows": len(trace),
        "simulation_time_s": None if not trace else trace[-1]["simulation_time_s"],
        "oracles": {key: summary.get(key, {}).get("status") for key in (
            "publisher_packet_oracle", "communication_smoke",
            "receiver_publisher_correlation", "independent_traffic_geometry_oracle",
            "dynamic_actor_motion_oracle", "rejection_measurement_gate_oracle",
            "lane_change_completion_oracle")},
        "expected_gate_branch_observed": summary.get(
            "expected_gate_branch_observed_by_log_or_oracle"),
    }
    if summary.get("scenario_id", "").startswith("dynamic_rear_ttc_"):
        report["dynamic"] = dynamic_summary(events, trace)
        if actor:
            report["r1"] = r1_checks(motion, packets, actor)
        report["actor_motion_oracle"] = summary.get("dynamic_actor_motion_oracle")
    report["first_denied"] = first_denied(trace)
    if config.get("faults"):
        report["fault"] = fault_summary(events, trace)
    report["traffic"] = {
        key: summary.get("independent_traffic_geometry_oracle", {}).get(key)
        for key in ("expected_actor_roles_observed",
                    "expected_front_and_rear_ids_observed",
                    "expected_adjacent_actor_excluded_from_target_lane",
                    "sample_count")}
    out = run_dir / "tier_a_summary.json"
    out.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
