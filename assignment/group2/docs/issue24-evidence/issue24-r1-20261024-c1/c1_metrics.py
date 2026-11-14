"""Summarize the six phase-C runs into one metrics artifact."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUN = Path(__file__).resolve().parents[0]
GRAPH = json.loads((ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json")
                   .read_text(encoding="utf-8"))
CASES = [
    "open_lane_F_right", "open_lane_F_left", "open_lane_B_left",
    "open_lane_B_right", "publisher_pause_before_edge_execution_F",
    "publisher_pause_during_execution_B_left",
]
AUTHORIZED_RESULTS = {"accepted", "maintained"}
AUTHORIZED_REASONS = {"planner_accepted_exact_edge"}


def authorized(row):
    return (row.get("final_gate_result") in AUTHORIZED_RESULTS
            or row.get("final_gate_reason") in AUTHORIZED_REASONS)


def load(case):
    base = RUN / case
    rows = [json.loads(line) for line in (base / "ego_trace.jsonl").read_text(
        encoding="utf-8").splitlines()]
    analysis = json.loads((base / "issue24_offset_analysis.json").read_text(encoding="utf-8"))
    scenario = json.loads((base / "scenario.json").read_text(encoding="utf-8"))
    acceptance = json.loads((base / "acceptance_summary.json").read_text(encoding="utf-8"))
    return base, rows, analysis, scenario, acceptance


def source_station(scenario):
    waypoint_id = scenario.get("lane_change", {}).get("from_waypoint_id")
    return float(GRAPH["waypoints"][waypoint_id]["road_s_m"])


def open_lane_metrics(case):
    base, rows, analysis, scenario, acceptance = load(case)
    authorization = next((row for row in rows if authorized(row)), None)
    convergence = analysis["checks"]["execution_convergence"]
    return {
        "case": case,
        "verifier_status": acceptance.get("status"),
        "analysis_overall": analysis["overall"],
        "analysis_checks": {key: value["status"] for key, value in analysis["checks"].items()},
        "authorization_time_s": None if authorization is None else authorization["simulation_time_s"],
        "authorization_gate": None if authorization is None else authorization["final_gate_result"],
        "execution_start_offset_m": convergence.get("start_offset_m"),
        "execution_end_offset_m": convergence.get("end_offset_m"),
        "arrival_residual_m": convergence.get("arrival_residual_m"),
        "increase_steps": convergence.get("increase_steps"),
        "max_single_step_increase_m": convergence.get("max_single_step_increase_m"),
        "crossed_zero": convergence.get("crossed_zero"),
        "max_lane_tangent_heading_error_deg": analysis["heading_error"]["max_abs_deg"],
        "change_edge_source_road_s_m": source_station(scenario),
        "execution_rows": convergence.get("rows"),
        "authorized_rows": analysis["checks"]["authorized_freshness"]["authorized_rows"],
    }


def pause_before_metrics():
    case = "publisher_pause_before_edge_execution_F"
    base, rows, analysis, scenario, acceptance = load(case)
    start = float(scenario["faults"][0]["start_condition"]["at_s"])
    end = start + float(scenario["faults"][0]["duration_s"])
    window = [row for row in rows if start <= float(row["simulation_time_s"]) < end]
    authorized_window = [row for row in window if authorized(row)]
    denied = [row for row in window if row.get("final_gate_result") == "denied"]
    first_denied = denied[0] if denied else None
    finite_offsets = [row["lateral_offset_m"] for row in window
                      if row.get("lateral_offset_m") is not None]
    null_offsets = [row for row in window if row.get("lateral_offset_m") is None]
    recovery = next((row for row in rows
                     if float(row["simulation_time_s"]) >= end and authorized(row)), None)
    return {
        "case": case,
        "verifier_status": acceptance.get("status"),
        "analysis_overall": analysis["overall"],
        "analysis_checks": {key: value["status"] for key, value in analysis["checks"].items()},
        "fault_window_s": [start, end],
        "authorized_rows_in_window": len(authorized_window),
        "first_denial_time_s": None if first_denied is None else first_denied["simulation_time_s"],
        "first_denial_reason": None if first_denied is None else first_denied.get("final_gate_reason"),
        "window_rows": len(window),
        "window_finite_offset_rows": len(finite_offsets),
        "window_null_offset_rows": len(null_offsets),
        "window_offset_min_m": min(finite_offsets) if finite_offsets else None,
        "window_offset_max_m": max(finite_offsets) if finite_offsets else None,
        "window_zero_offset_rows": sum(1 for value in finite_offsets if value == 0.0),
        "window_builder_denials": sorted({row.get("builder_denial_reason") for row in window
                                          if row.get("builder_denial_reason")}),
        "recovery_authorized_time_s": None if recovery is None else recovery["simulation_time_s"],
        "observation_constructed_window": sorted({row.get("observation_constructed") for row in window}),
    }


def pause_during_metrics():
    case = "publisher_pause_during_execution_B_left"
    base, rows, analysis, scenario, acceptance = load(case)
    hold = [row for row in rows if row.get("lane_change_phase") == "HOLD"]
    hold_start = float(hold[0]["simulation_time_s"]) if hold else None
    hold_end = float(hold[-1]["simulation_time_s"]) if hold else None
    start_pos = hold[0]["ego_position_xy_m"] if hold else None
    end_pos = hold[-1]["ego_position_xy_m"] if hold else None
    displacement = (None if start_pos is None or end_pos is None
                    else math.hypot(float(end_pos[0]) - float(start_pos[0]),
                                    float(end_pos[1]) - float(start_pos[1])))
    after = [row for row in rows if hold and float(row["simulation_time_s"]) > hold_end]
    recovery = next((row for row in after if row.get("lane_change_phase") == "ACTIVE"), None)
    before = [row for row in rows
              if hold and float(row["simulation_time_s"]) < hold_start
              and row.get("lane_change_phase") == "ACTIVE"]
    identities = sorted({str(row.get("active_lane_change_identity")) for row in rows})
    completion = next((row for row in rows if row.get("completion_feedback")), None)
    return {
        "case": case,
        "verifier_status": acceptance.get("status"),
        "analysis_overall": analysis["overall"],
        "analysis_checks": {key: value["status"] for key, value in analysis["checks"].items()},
        "hold_start_s": hold_start,
        "hold_end_s": hold_end,
        "hold_duration_s": (None if hold_start is None else hold_end - hold_start),
        "hold_rows": len(hold),
        "hold_displacement_m": displacement,
        "hold_target_speed_zero_rows": sum(1 for row in hold
                                           if row.get("target_speed_mps") == 0.0),
        "hold_brake_full_rows": sum(1 for row in hold if row.get("brake") == 1.0),
        "hold_emergency_stop_rows": sum(1 for row in hold if row.get("emergency_stop") is True),
        "identity_before_hold": sorted({str(row.get("active_lane_change_identity"))
                                        for row in before}),
        "identity_during_hold": sorted({str(row.get("active_lane_change_identity"))
                                        for row in hold}),
        "identity_after_hold": sorted({str(row.get("active_lane_change_identity"))
                                       for row in after}),
        "hold_gate_reasons": sorted({row.get("final_gate_reason") for row in hold
                                     if row.get("final_gate_reason")}),
        "hold_offset_finite_rows": sum(1 for row in hold
                                       if row.get("lateral_offset_m") is not None),
        "hold_offset_null_rows": sum(1 for row in hold
                                     if row.get("lateral_offset_m") is None),
        "hold_offset_min_m": (min(row["lateral_offset_m"] for row in hold
                                  if row.get("lateral_offset_m") is not None)
                              if any(row.get("lateral_offset_m") is not None for row in hold) else None),
        "hold_offset_max_m": (max(row["lateral_offset_m"] for row in hold
                                  if row.get("lateral_offset_m") is not None)
                              if any(row.get("lateral_offset_m") is not None for row in hold) else None),
        "identities_seen": identities,
        "recovery_active_time_s": None if recovery is None else recovery["simulation_time_s"],
        "completion_feedback_time_s": (None if completion is None
                                       else completion["simulation_time_s"]),
        "completion_feedback": None if completion is None else completion.get("completion_feedback"),
    }


def main():
    metrics = {
        "artifact": "issue24_phase_c_metrics",
        "run_root": str(RUN),
        "open_lane": [open_lane_metrics(case) for case in CASES[:4]],
        "pause_before": pause_before_metrics(),
        "pause_during": pause_during_metrics(),
    }
    (RUN / "phase_c_metrics.json").write_text(
        json.dumps(metrics, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(metrics, indent=1)[:12000])
    return 0


if __name__ == "__main__":
    sys.exit(main())
