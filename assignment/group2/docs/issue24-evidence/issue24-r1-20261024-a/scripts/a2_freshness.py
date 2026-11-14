"""A2: trace the freshness clock chain and reproduce the stale-state cases offline.

Read-only. Uses the shipped observation builder and planner; no Webots process.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
TESTS = ROOT / "examples" / "webots_demo" / "tests"
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
sys.path[:0] = [str(CONTROLLER), str(TESTS), str(TOOLS)]

import test_lane_change_observation as fixtures

from group2_autonomy.planning.lane_change import LaneChangePlanner


def build(now_s, state_time, truth_time):
    _record, request, state, snapshot, builder, *_ = fixtures._fixture(direction="F", side="left")
    state = type(state)(**vars(state) | {"timestamp": state_time})
    snapshot = type(snapshot)(
        snapshot.source, truth_time, snapshot.sequence, snapshot.actors,
        snapshot.actor_ids, snapshot.expected_actor_ids, snapshot.coverage_valid,
    )
    result = builder.build(request, state, now_s=now_s, actor_snapshot=snapshot)
    return result.denial_reason, result.observation.lateral_offset_m, result.diagnostics


def main() -> int:
    cases = []

    def record(name, now_s, state_time, truth_time, expectation):
        denial, offset, diagnostics = build(now_s, state_time, truth_time)
        row = {
            "case": name,
            "now_s": now_s,
            "state_timestamp_s": state_time,
            "truth_timestamp_s": truth_time,
            "packet_age_s": diagnostics.get("packet_age_s"),
            "observation_age_s": diagnostics.get("observation_age_s"),
            "denial": denial,
            "lateral_offset_m": offset,
            "expected": expectation,
            "matches_expectation": denial == expectation if expectation != "qualified" else denial is None,
        }
        cases.append(row)
        print(f"{name:52s} now={now_s:7.2f} state={state_time:7.2f} truth={truth_time:7.2f} "
              f"age={row['packet_age_s']} denial={denial} ok={row['matches_expectation']}")

    record("baseline_all_clocks_equal", 10.0, 10.0, 10.0, "qualified")
    record("state_frozen_truth_plus_0.10_now_state", 10.0, 10.0, 10.10, "truth_snapshot_stale")
    record("state_frozen_truth_plus_0.02_now_state", 10.0, 10.0, 10.02, "qualified")
    record("state_frozen_truth_frozen_now_state", 10.0, 10.0, 10.0, "qualified")
    record("state_advanced_truth_frozen_now_state", 10.20, 10.20, 10.0, "truth_snapshot_stale")
    record("state_frozen_now_real_time_plus_0.20", 10.20, 10.0, 10.0, "vehicle_pose_stale")

    planner = LaneChangePlanner()
    _record, request, state, snapshot, builder, *_ = fixtures._fixture(direction="F", side="left")
    result = builder.build(request, state, now_s=10.0, actor_snapshot=snapshot)
    observation = result.observation
    planner_cases = []
    for current in (10.0, 10.10, 10.16, 10.20, 9.90):
        reason = planner.denial_reason(observation, current_time_s=current)
        planner_cases.append({"current_time_s": current, "denial": reason})
        print(f"planner current={current:.2f} denial={reason}")

    out = {
        "artifact": "a2_freshness_chain",
        "clock_sources": {
            "driver.getTime": "Webots simulation clock; read in WebotsAdapter.read_vehicle_state:577 and in every read_frame/read_range_scan call",
            "VehicleState.timestamp": "assigned float(driver.getTime()) at the moment read_vehicle_state is called (adapter.py:577,604-610)",
            "GPS/IMU sample time": "not exposed; devices are enabled at the basic timestep and return the latest sample of the current step",
            "truth packet timestamp": "Supervisor getTime() at publish time (lane_change_truth.py:353); re-validated against now_s, never restamped (observation.py:367-387)",
            "camera frame timestamp": "most recent camera sampling boundary, not the current control step (adapter.py:298-304,396)",
            "builder now_s": "group2_demo.py:1534 passes float(state.timestamp)",
            "bridge gate_time_s": "navigation_planner_bridge.py:407 uses vehicle_state.timestamp",
            "BasicPlanner start clock": "basic_planner.py:564 uses float(vehicle_state.timestamp)",
            "BasicPlanner hold clock": "basic_planner.py:811 uses float(state.timestamp)",
        },
        "structurally_vacuous_checks": [
            "observation.py:1193 abs(now_s - state_time) > MAX_STATE_SKEW_S is always 0.0 because the only production caller passes now_s=state.timestamp",
        ],
        "case_results": cases,
        "planner_age_results": planner_cases,
        "answers": {
            "state_stops_updating_but_truth_advances": (
                "Rejected as truth_snapshot_stale once the packet is more than 0.02 s newer "
                "than the frozen state time, because age = now_s - packet_time < -0.02."
            ),
            "both_state_and_truth_stop": (
                "Accepted indefinitely: every timestamp in the chain freezes together. "
                "The shipped controller rebuilds VehicleState from driver.getTime() every "
                "cycle, so this can only happen if a caller reuses a cached state object."
            ),
            "production_state_is_fresh": (
                "run_autonomy_step calls adapter.read_vehicle_state() once per cycle "
                "(demo_pipeline.py:93), and that method stamps timestamp from driver.getTime() "
                "(adapter.py:577). The state cannot silently age while the simulation advances."
            ),
            "residual_gap": (
                "There is no sensor acquisition timestamp in VehicleState, so a GPS/IMU device "
                "that stops refreshing while driver.getTime() advances cannot be detected by "
                "this chain. Webots GPS/IMU are enabled at the basic step, so this is a device "
                "fault mode, not a normal-cycle behaviour."
            ),
            "conclusion_h1": (
                "H1 is confirmed only in the narrow sense that the skew guard is a tautology in "
                "the shipped wiring; it is not confirmed that a stale state can be consumed in "
                "normal operation. No production clock change is justified by evidence."
            ),
        },
    }
    (EVIDENCE / "artifacts" / "freshness_chain.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    passed = all(row["matches_expectation"] for row in cases)
    print("ALL_EXPECTATIONS_MATCH" if passed else "MISMATCH")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
