"""Issue #29 round 2 — normal_F_left endgame and the completion trace contract.

The numbers are the ones recorded in the round-1 run at trace rows 3364-3368
(t = 33.64 ... 33.68 s): the lane change finishes 39 mm after the lateral offset
crosses zero, which used to open a HOLD, brake the car and split the completion
evidence over two rows.
"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

from group2_autonomy.core import PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner
from group2_autonomy.planning.lane_change import LaneChangePlanner, TargetLaneObservation

REPO = Path(__file__).resolve().parents[2]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
CONTROLLER = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
for _path in (TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analyze_lane_change_trace as analyzer
import verify_issue22_scenario as verifier
from group2_demo import _lane_change_trace_record
from navigation_guidance import NavigationInstruction, RouteEdgeInstruction
from navigation_planner_bridge import NavigationPlannerBridge

EDGE_KEY = "1:0:source_wp->target_wp:change_left"
ROUTE_EPOCH = 1
START_ROAD_S_M = 10.0
TARGET_LATERAL_M = 3.5

# Recorded endgame samples (trace rows 3364-3366) and their 25 m progress.
ENDGAME = (
    (23.4609, -0.0009961512385530114, 2.0),
    (23.4954, -0.0022710103738177168, 2.01),
    (23.5290, -0.0034759627712332986, 2.02),
)


def _instruction() -> NavigationInstruction:
    return NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)),
        route_epoch=ROUTE_EPOCH,
        next_maneuver="change_left",
        local_edges=(
            RouteEdgeInstruction(
                "source_wp", "target_wp", "change_left", 0.0,
                from_lane_id="source", to_lane_id="target",
                crossing_side="left", source_path_index=1,
                route_epoch=ROUTE_EPOCH, edge_key=EDGE_KEY,
                boundary_permission_key="test_permission",
                permission_range_m=(0.0, 100.0), direction="F",
                source_road_s_m=START_ROAD_S_M,
            ),
        ),
    )


def _observation(lateral_offset_m: float, timestamp_s: float, road_s_m: float,
                 edge_key: str = EDGE_KEY) -> TargetLaneObservation:
    return TargetLaneObservation(
        lateral_offset_m=lateral_offset_m,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=25.0,
        nearest_rear_gap_m=25.0,
        lane_geometry_valid=True,
        observation_timestamp_s=timestamp_s,
        from_lane_id="source",
        to_lane_id="target",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=ROUTE_EPOCH,
        edge_key=edge_key,
        from_waypoint_id="source_wp",
        to_waypoint_id="target_wp",
        boundary_permission_key="test_permission",
        observed_source_road_s_m=road_s_m,
        observed_direction="F",
    )


def _state(progress_m: float, lateral_offset_m: float, timestamp_s: float) -> VehicleState:
    # The observation offset is measured from the current pose to the target lane
    # centre (positive left), so a negative offset means the ego is just past it.
    return VehicleState(
        speed_mps=3.5,
        position=(progress_m, TARGET_LATERAL_M - lateral_offset_m),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp_s,
    )


def _started_change():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_instruction())
    start = VehicleState(speed_mps=0.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)
    bridge.plan(start, PerceptionResult(timestamp=1.0),
                lane_change_observation=_observation(TARGET_LATERAL_M, 1.0, START_ROAD_S_M))
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_length_m == planner.lane_change_planner.lane_change_length_m
    return planner, bridge


def test_lateral_sign_rule_still_denies_a_wrong_start() -> None:
    planner = LaneChangePlanner()
    # A change that has not started reads the offset with start semantics.
    assert planner.denial_reason(
        _observation(-0.2, 1.0, START_ROAD_S_M), current_time_s=1.0
    ) == "observation_lateral_sign_invalid"
    # ... and so does an executing change whose offset is still far from zero,
    # because that is an overshoot, not an arrival.
    assert planner.denial_reason(
        _observation(-2.5, 1.0, START_ROAD_S_M), current_time_s=1.0, active_change=True
    ) == "observation_lateral_sign_invalid"


def test_arrival_reading_is_accepted_only_while_executing() -> None:
    planner = LaneChangePlanner()
    arrival = _observation(-0.001, 1.0, START_ROAD_S_M)
    assert planner.denial_reason(arrival, current_time_s=1.0, active_change=True) is None
    assert planner.denial_reason(
        arrival, current_time_s=1.0
    ) == "observation_lateral_sign_invalid"


def test_recorded_endgame_no_longer_holds_or_brakes() -> None:
    planner, bridge = _started_change()
    for progress_m, offset_m, timestamp_s in ENDGAME:
        path = bridge.plan(
            _state(progress_m, offset_m, timestamp_s),
            PerceptionResult(timestamp=timestamp_s),
            lane_change_observation=_observation(offset_m, timestamp_s,
                                                 START_ROAD_S_M + progress_m),
        )
        if progress_m < 23.5:
            assert planner.lane_change_state == "EXECUTING"
            assert planner.lane_change_phase == "ACTIVE"
            assert planner.lane_change_hold_reason is None
            assert path.emergency_stop is False
        else:
            assert planner.lane_change_state == "IDLE"
            assert planner.completed_lane_change_identity == (ROUTE_EPOCH, EDGE_KEY)
    # The completion cycle keeps a drivable path instead of a one-cycle brake.
    assert path.emergency_stop is False
    assert path.waypoints
    assert path.target_speed_mps <= bridge.navigation_max_speed_mps


def test_empty_observation_still_holds_with_the_missing_reason() -> None:
    planner, bridge = _started_change()
    path = bridge.plan(_state(10.0, 2.5, 2.0), PerceptionResult(timestamp=2.0),
                       lane_change_observation=None)
    assert planner.lane_change_state == "EXECUTING"
    assert planner.lane_change_phase == "HOLD"
    assert planner.lane_change_hold_reason == "observation_missing"
    assert path.emergency_stop is True


def test_gate_rejection_is_reported_as_the_hold_reason() -> None:
    planner, bridge = _started_change()
    # A sample that belongs to another request identity is rejected by the gate
    # before it reaches the planner. The hold must name that rejection.
    bridge.plan(
        _state(10.0, 2.5, 2.0),
        PerceptionResult(timestamp=2.0),
        lane_change_observation=_observation(2.5, 2.0, START_ROAD_S_M + 10.0,
                                             edge_key="other:0:a->b:change_left"),
    )
    assert planner.lane_change_phase == "HOLD"
    assert planner.lane_change_hold_reason == "observation_request_identity_mismatch"


def _trace_path() -> SimpleNamespace:
    return SimpleNamespace(emergency_stop=False,
                           waypoints=((0.0, 0.0), (1.0, 0.0)),
                           timestamp=33.67, target_speed_mps=8.0)


def _trace_command() -> SimpleNamespace:
    return SimpleNamespace(steering=0.0, throttle=0.1, brake=0.0)


def _trace_row(**overrides) -> dict:
    gate = overrides.pop("gate", {})
    row = _lane_change_trace_record(
        run_id="issue29-round2",
        scenario_id="normal_F_left",
        state=SimpleNamespace(timestamp=33.67, position=(1.0, 2.0), heading_rad=0.1,
                              speed_mps=3.4),
        observation_diagnostics={},
        builder_denial=None,
        gate=gate,
        path=_trace_path(),
        command=_trace_command(),
        planner_state="IDLE",
        completion_feedback=None,
        planner_world_path=None,
        planner_change_identity=None,
        completion_identity=[ROUTE_EPOCH, EDGE_KEY],
        route_epoch_fallback=ROUTE_EPOCH,
    )
    row.update(overrides)
    return row


def test_trace_row_carries_completion_identity_and_route_epoch() -> None:
    row = _trace_row()
    assert row["completed_lane_change_identity"] == [ROUTE_EPOCH, EDGE_KEY]
    assert row["completion_feedback"] is None
    # The active route epoch is known even though no candidate edge is in the
    # local horizon after the completion.
    assert row["route_epoch"] == ROUTE_EPOCH
    assert row["edge_key"] is None

    with_gate = _trace_row(gate={"route_epoch": 7, "edge_key": "7:0:a->b:change_left"})
    assert with_gate["route_epoch"] == 7


def _parallel_lane_graph() -> dict:
    return {
        "lanes": {
            "source": {"waypoint_ids": ["s0", "s1"]},
            "target": {"waypoint_ids": ["t0", "t1"]},
        },
        "waypoints": {
            "s0": {"x": 0.0, "y": 0.0, "road_s_m": 0.0, "heading_rad": 0.0},
            "s1": {"x": 20.0, "y": 0.0, "road_s_m": 20.0, "heading_rad": 0.0},
            "t0": {"x": 0.0, "y": 3.5, "road_s_m": 0.0, "heading_rad": 0.0},
            "t1": {"x": 20.0, "y": 3.5, "road_s_m": 20.0, "heading_rad": 0.0},
        },
    }


def _analyzer_row(**overrides) -> dict:
    row = {
        "simulation_time_s": 1.0,
        "ego_state_timestamp_s": 1.0,
        "ego_position_xy_m": [10.0, 1.2],
        "ego_heading_rad": 0.0,
        "ego_speed_mps": 1.0,
        "route_epoch": ROUTE_EPOCH,
        "edge_key": EDGE_KEY,
        "from_waypoint_id": "s0",
        "to_waypoint_id": "t0",
        "from_lane_id": "source",
        "to_lane_id": "target",
        "observed_source_road_s_m": 10.0,
        "planner_state": "IDLE",
        "final_gate_result": "denied",
        "final_gate_reason": "change_completed_progress_feedback_pending",
        "emergency_stop": False,
        "target_speed_mps": 8.0,
        "throttle": 0.3,
        "brake": 0.0,
        "_line_number": 2,
    }
    row.update(overrides)
    return row


def _accepted_row() -> dict:
    return _analyzer_row(
        ego_position_xy_m=[10.0, 0.0],
        final_gate_result="accepted",
        final_gate_reason="planner_accepted_exact_edge",
        planner_state="EXECUTING",
        observation_age_s=0.05,
        active_lane_change_identity=[ROUTE_EPOCH, EDGE_KEY],
        frozen_world_path_m=[[10.0, 0.0], [10.0, 25.0]],
        _line_number=1,
    )


def test_analyzer_accepts_the_completion_cycle_with_the_recorded_identity() -> None:
    completion = _analyzer_row(completed_lane_change_identity=[ROUTE_EPOCH, EDGE_KEY])
    summary = analyzer._summarize([_accepted_row(), completion], _parallel_lane_graph())
    assert summary["invariant_violation_count"] == 0


def test_analyzer_still_catches_an_unauthorized_crossing() -> None:
    # Same geometry, no completion evidence, no authorization: the negative
    # control must keep reporting the crossing.
    summary = analyzer._summarize([_analyzer_row()], _parallel_lane_graph())
    assert summary["invariant_violation_count"] == 1
    violation = summary["invariant_violations"][0]
    assert violation["acceptance_condition"] == "unauthorized_body_crossing"
    assert violation["line"] == 2


def _verifier_config(tmp_path: Path) -> dict:
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(
        '{"route_epoch": 1, "edges": [{"from": "f", "to": "t", '
        '"type": "change_left", "edge_key": "' + EDGE_KEY + '"}]}',
        encoding="utf-8",
    )
    return {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t",
                        "side": "left", "to_lane_id": "target"},
        "tolerances": {"lane_center_error_m": 0.75, "stable_window_s": 0.75,
                       "stable_sample_gap_s": 0.12},
    }


def _verifier_graph() -> dict:
    return {
        "lanes": {"target": {"waypoint_ids": ["a", "b"]}},
        "waypoints": {"a": {"x": 3.0, "y": 0.0}, "b": {"x": 3.0, "y": 10.0}},
    }


def _verifier_trace(route_epoch_after_feedback: int | None) -> list[dict]:
    rows = [
        {"simulation_time_s": 1.0, "edge_key": EDGE_KEY, "route_epoch": ROUTE_EPOCH,
         "final_gate_reason": "planner_accepted_exact_edge",
         "final_gate_result": "accepted",
         "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"},
        {"simulation_time_s": 1.1, "edge_key": EDGE_KEY, "route_epoch": ROUTE_EPOCH,
         "final_gate_reason": "change_completed_progress_feedback_pending",
         "final_gate_result": "denied",
         "completion_feedback": {"edge_key": EDGE_KEY, "route_epoch": ROUTE_EPOCH},
         "completed_lane_change_identity": [ROUTE_EPOCH, EDGE_KEY],
         "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"},
    ]
    for index in range(1, 10):
        rows.append({
            "simulation_time_s": 1.1 + index * 0.1,
            "route_epoch": route_epoch_after_feedback,
            "edge_key": None,
            "ego_position_xy_m": [3.0, 1.0 + index * 0.1],
            "planner_state": "IDLE",
        })
    return rows


def test_completion_oracle_passes_once_post_feedback_rows_keep_the_epoch(tmp_path) -> None:
    result = verifier._lane_completion_oracle(
        _verifier_trace(ROUTE_EPOCH), _verifier_graph(), _verifier_config(tmp_path)
    )
    assert result["identity_completion_feedback_rows"] == 1
    assert result["complete"] is True


def test_completion_oracle_fails_closed_when_post_feedback_rows_lose_the_epoch(tmp_path) -> None:
    # Round-1 contract: every row after the completion carried route_epoch=None,
    # so the stable window could never accumulate and the oracle could never pass.
    result = verifier._lane_completion_oracle(
        _verifier_trace(None), _verifier_graph(), _verifier_config(tmp_path)
    )
    assert result["identity_completion_feedback_rows"] == 1
    # Only the feedback row itself carries the epoch, so no continuous window of
    # stable samples can accumulate and the oracle cannot pass.
    assert result["stable_target_lane_span_s"] < 0.75
    assert result["complete"] is False
