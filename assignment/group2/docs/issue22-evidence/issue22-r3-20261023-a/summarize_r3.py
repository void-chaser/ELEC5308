"""Extract the round-3 key numbers for RUN_LOG.md."""
from __future__ import annotations

import json
from pathlib import Path

BASE = Path(__file__).resolve().parent
CASES = [
    "front_and_rear_far_F_left",
    "front_and_rear_far_B_right",
    "front_gap_below_15_B_right",
    "rear_gap_below_15_F_right",
    "publisher_pause_during_execution_B_left",
]


def read_jsonl(path):
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            rows.append(json.loads(line))
    return rows


def first(rows, predicate):
    return next((row for row in rows if predicate(row)), None)


def t(value):
    return None if value is None else round(float(value), 4)


def main():
    out = {}
    for case in CASES:
        run = BASE / case
        summary = json.loads((run / "acceptance_summary.json").read_text(encoding="utf-8"))
        rows = read_jsonl(run / "ego_trace.jsonl")
        rec = {
            "verifier_status": summary.get("status"),
            "wall_time_s": t((summary.get("webots_process") or {}).get("wall_time_s")),
            "timed_out": (summary.get("webots_process") or {}).get("timed_out"),
            "trace_rows": len(rows),
        }
        acceptance = first(rows, lambda r: r.get("final_gate_reason") == "planner_accepted_exact_edge"
                           and r.get("final_gate_result") in ("accepted", "maintained"))
        if acceptance:
            rec["first_acceptance"] = {
                "simulation_time_s": t(acceptance.get("simulation_time_s")),
                "front_gap_m": t(acceptance.get("front_gap_m")),
                "rear_gap_m": t(acceptance.get("rear_gap_m")),
                "planner_state": acceptance.get("planner_state"),
            }
        completion = first(rows, lambda r: r.get("completion_feedback") is True)
        if completion:
            rec["completion_feedback_s"] = t(completion.get("simulation_time_s"))
        denial = first(rows, lambda r: r.get("final_gate_result") == "denied")
        if denial:
            rec["first_denial"] = {
                key: denial.get(key) for key in (
                    "simulation_time_s", "packet_timestamp_s", "observation_timestamp_s",
                    "packet_age_s", "final_gate_reason", "front_gap_m", "rear_gap_m",
                    "coverage_valid")
            }
        rec["denied_rows"] = sum(1 for r in rows if r.get("final_gate_result") == "denied")
        stale = first(rows, lambda r: r.get("final_gate_reason") in (
            "truth_snapshot_stale_or_future", "observation_timestamp_invalid"))
        if stale:
            rec["first_stale_gate"] = {
                key: stale.get(key) for key in (
                    "simulation_time_s", "packet_timestamp_s", "observation_timestamp_s",
                    "packet_age_s", "final_gate_reason", "coverage_valid")
            }
        rec["hold_span_s"] = (
            [t(first(rows, lambda r: r.get("lane_change_phase") == "HOLD")["simulation_time_s"]),
             t([r for r in rows if r.get("lane_change_phase") == "HOLD"][-1]["simulation_time_s"])]
            if any(r.get("lane_change_phase") == "HOLD" for r in rows) else None)

        for key, keep in (
            ("independent_traffic_geometry_oracle", ("sample_count",)),
            ("rejection_measurement_gate_oracle",
             ("status", "expected_branch", "continuous_danger_window_times_s",
              "continuous_danger_window_span_s", "final_gate_denied_rows_in_window",
              "all_window_gates_are_expected_denials")),
            ("lane_change_completion_oracle",
             ("complete", "identity_completion_feedback_rows",
              "identity_completion_feedback_time_s", "stable_target_lane_span_s",
              "max_stable_lateral_error_m", "exact_edge_acceptance_rows")),
            ("dynamic_actor_motion_oracle",
             ("status", "sample_count", "packet_correlated_sample_count",
              "stable_window_s", "max_abs_getvelocity_vs_derivative_error_mps")),
            ("receiver_publisher_correlation",
             ("correlated_observation_rows", "span_s", "age_max_s")),
            ("publisher_packet_oracle",
             ("valid_channel_42_coverage_packets", "span_s")),
            ("fault_recovery_oracle",
             ("fault_id", "started", "recovered")),
        ):
            value = summary.get(key)
            if isinstance(value, dict):
                rec[key] = {k: value.get(k) for k in keep if k in value}
                if key == "independent_traffic_geometry_oracle":
                    rec[key]["packet_correlation_failure_count"] = len(
                        value.get("packet_correlation_failures") or [])
                if key == "independent_traffic_geometry_oracle" and value.get("samples"):
                    sample = value["samples"][0]
                    rec[key]["first_sample"] = {
                        k: sample.get(k) for k in (
                            "simulation_time_s", "role", "actor_id", "gap_m",
                            "closing_speed_mps", "ttc_s")
                    }
            elif isinstance(value, list):
                rec[key] = [
                    {k: item.get(k) for k in (
                        "fault_id", "started", "recovered", "expected_gate_branch_observed",
                        "path_preserved_during_fault",
                        "same_execution_resumed_after_recovery",
                        "fresh_complete_packets_after_recovery",
                        "during_fault_trace_rows", "active_path_sha256_values")
                     if k in item}
                    for item in value
                ]

        runtime = run / "supervisor_runtime.jsonl"
        if runtime.is_file():
            events = read_jsonl(runtime)
            rec["fault_events"] = [
                {"event": e.get("event"), "simulation_time_s": t(e.get("simulation_time_s")),
                 "fault_id": e.get("fault_id")}
                for e in events if str(e.get("event", "")).startswith("fault_")
            ]
            request = first(events, lambda e: e.get("event") == "production_navigation_request_written")
            if request:
                rec["request_written_s"] = t(request.get("simulation_time_s"))
        out[case] = rec

    normal = BASE / "normal_F_left"
    if (normal / "adapter_report.json").is_file():
        report = json.loads((normal / "adapter_report.json").read_text(encoding="utf-8"))
        out["normal_F_left"] = {
            "adapter_status": report.get("status"),
            "assertions": (report.get("bounded_runner_summary") or {}).get("assertions"),
        }
        check = BASE / "normal_F_left_check.json"
        if check.is_file():
            out["normal_F_left"]["phase4_check"] = json.loads(check.read_text(encoding="utf-8"))

    (BASE / "r3_summary.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
