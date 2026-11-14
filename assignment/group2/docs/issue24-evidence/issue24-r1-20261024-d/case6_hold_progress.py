"""Reproducible measurements for the case-6 hold/progress/recovery statement.

The phase-C report claimed "0 planner progress" during HOLD. This script
measures what the trace can actually support: commanded motion, physical
displacement, frozen-path stability, identity stability and completion.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
C1 = ROOT / "docs" / "issue24-evidence" / "issue24-r1-20261024-c1"
CASE = "publisher_pause_during_execution_B_left"
AUTHORIZED = ("accepted", "maintained")


def main():
    run_dir = C1 / CASE
    rows = [json.loads(line) for line in
            (run_dir / "ego_trace.jsonl").open(encoding="utf-8")]
    hold = [row for row in rows if row.get("lane_change_phase") == "HOLD"]
    times = [float(row["simulation_time_s"]) for row in hold]
    positions = [(float(row["ego_position_xy_m"][0]), float(row["ego_position_xy_m"][1]))
                 for row in hold]
    stations = [float(row["observed_source_road_s_m"]) for row in hold
                if row.get("observed_source_road_s_m") is not None]
    offsets = [float(row["lateral_offset_m"]) for row in hold
               if row.get("lateral_offset_m") is not None]

    def distinct(key):
        return len({json.dumps(row.get(key), sort_keys=True) for row in hold})

    after = [row for row in rows if float(row["simulation_time_s"]) > max(times)]
    active_after = [row for row in after if row.get("lane_change_phase") == "ACTIVE"]
    summary_path = run_dir / "acceptance_summary.json"
    verifier = json.loads(summary_path.read_text(encoding="utf-8-sig"))
    faults = verifier.get("fault_recovery_oracle", [])
    completion = verifier.get("lane_change_completion_oracle", {})

    payload = {
        "artifact": "issue24_case6_hold_progress",
        "case": CASE,
        "hold": {
            "rows": len(hold),
            "start_s": min(times),
            "end_s": max(times),
            "duration_s": max(times) - min(times),
            "commanded_speed_mps_values": sorted({float(row["target_speed_mps"]) for row in hold}),
            "brake_values": sorted({float(row["brake"]) for row in hold}),
            "emergency_stop_values": sorted({bool(row["emergency_stop"]) for row in hold}),
            "planner_state_values": sorted({str(row.get("planner_state")) for row in hold}),
            "distinct_lane_change_phase": distinct("lane_change_phase"),
            "distinct_edge_key": distinct("edge_key"),
            "distinct_active_identity": distinct("active_lane_change_identity"),
            "distinct_route_epoch": distinct("route_epoch"),
            "distinct_execution_start_station": distinct("execution_start_source_road_s_m"),
            "distinct_frozen_path": distinct("frozen_world_path_m"),
            "distinct_planned_local_path": distinct("planned_local_path_m"),
            "recovery_count_values": sorted({int(row.get("lane_change_recovery_count") or 0)
                                             for row in hold}),
            "physical_path_length_m": sum(math.dist(positions[i - 1], positions[i])
                                          for i in range(1, len(positions))),
            "physical_straight_line_m": math.dist(positions[0], positions[-1]),
            "observed_station_delta_m": (max(stations) - min(stations)) if stations else None,
            "observed_station_start_m": stations[0] if stations else None,
            "observed_station_end_m": stations[-1] if stations else None,
            "lateral_offset_start_m": offsets[0] if offsets else None,
            "lateral_offset_end_m": offsets[-1] if offsets else None,
            "authorized_rows_during_hold": sum(
                1 for row in hold if row.get("final_gate_result") in AUTHORIZED),
            "gate_results": sorted({str(row.get("final_gate_result")) for row in hold}),
            "builder_denial_reasons": sorted({str(row.get("builder_denial_reason")) for row in hold}),
        },
        "recovery": {
            "first_active_after_hold_s": (float(active_after[0]["simulation_time_s"])
                                          if active_after else None),
            "rows_after_hold": len(after),
            "trace_end_s": float(rows[-1]["simulation_time_s"]),
            "seconds_of_trace_after_recovery": (
                float(rows[-1]["simulation_time_s"]) - float(active_after[0]["simulation_time_s"])
                if active_after else None),
            "completion_feedback_values": sorted(
                {json.dumps(row.get("completion_feedback"), sort_keys=True) for row in after}),
            "completed_identity_values": sorted(
                {json.dumps(row.get("completed_lane_change_identity"), sort_keys=True)
                 for row in rows}),
        },
        "verifier": {
            "status": verifier.get("status"),
            "fault_path_sha256_values": faults[0].get("active_path_sha256_values") if faults else None,
            "path_preserved_during_fault": faults[0].get("path_preserved_during_fault") if faults else None,
            "same_execution_resumed_after_recovery": (
                faults[0].get("same_execution_resumed_after_recovery") if faults else None),
            "completion_complete": completion.get("complete"),
            "completion_feedback_rows": completion.get("identity_completion_feedback_rows"),
            "acceptance_precedes_completion_feedback": completion.get(
                "acceptance_precedes_completion_feedback"),
        },
    }
    target = ROOT / "docs/issue24-evidence/issue24-r1-20261024-d" / "case6_hold_progress.json"
    target.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload["hold"], indent=2))
    print(json.dumps(payload["recovery"], indent=2))
    print(json.dumps(payload["verifier"], indent=2))


if __name__ == "__main__":
    main()
