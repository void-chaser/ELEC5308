"""Issue #24 B5: freshness at BasicPlanner start and during an active HOLD."""
from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from group2_autonomy.core import NavigationGoal, VehicleState
from group2_autonomy.planning import BasicPlanner, TargetLaneObservation

GOAL = NavigationGoal(waypoints=((0.0, 0.0), (30.0, 0.0)))


def _state(timestamp):
    return VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                        yaw_rate_rad_s=0.0, timestamp=timestamp)


def _perception(timestamp):
    return SimpleNamespace(lane_result=None, detections=(), hazard_detections=None,
                           traffic_conditions=(), timestamp=timestamp)


def _observation(timestamp):
    return TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=25.0,
        nearest_rear_gap_m=25.0,
        lane_geometry_valid=True,
        observation_timestamp_s=timestamp,
        from_lane_id="source",
        to_lane_id="target",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=False,
        rear_clear=False,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
    )


def _planner():
    return BasicPlanner(prefer_navigation_route=True, smoothing_window=1)


def _start(planner, timestamp=2.0):
    state = _state(timestamp)
    planner.plan(state, _perception(timestamp), GOAL,
                 lane_change_observation=_observation(timestamp))
    assert planner.lane_change_state == "EXECUTING"
    return state


@pytest.mark.parametrize(("mode", "expected"), [
    ("stale", "observation_stale"),
    ("future", "observation_from_future"),
    ("missing", "observation_missing"),
    ("non_finite", "observation_timestamp_invalid"),
])
def test_basic_planner_start_rejects_each_freshness_failure(mode, expected):
    planner = _planner()
    if mode == "missing":
        observation = None
    elif mode == "non_finite":
        observation = _observation(float("nan"))
    elif mode == "stale":
        observation = _observation(1.0)
    else:
        observation = _observation(2.05)

    assert planner.plan(
        _state(2.0), _perception(2.0), GOAL,
        lane_change_observation=observation,
    ).target_speed_mps >= 0.0
    assert planner.lane_change_state == "IDLE"
    assert planner.lane_change_planner.denial_reason(
        observation, current_time_s=2.0
    ) == expected


@pytest.mark.parametrize(("mode", "expected"), [
    ("stale", "observation_stale"),
    ("future", "observation_from_future"),
    ("missing", "observation_missing"),
    ("non_finite", "observation_timestamp_invalid"),
])
def test_basic_planner_active_hold_rejects_each_freshness_failure(mode, expected):
    planner = _planner()
    _start(planner)
    frozen = planner._lane_change_world_path
    state = _state(3.0)
    observation = None if mode == "missing" else replace(
        _observation(3.0),
        observation_timestamp_s=(
            float("nan") if mode == "non_finite"
            else 1.0 if mode == "stale"
            else 3.05
        ),
        observed_source_road_s_m=15.0,
        visual_frame_id=5,
    )
    reason = planner._lane_change_hold_denial(state, observation)
    assert reason == expected
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen


@pytest.mark.parametrize("current_time", [float("nan"), float("inf")])
def test_planning_timestamp_must_be_finite(current_time):
    planner = _planner().lane_change_planner
    assert planner.denial_reason(
        _observation(2.0), current_time_s=current_time
    ) == "planning_timestamp_invalid"


@pytest.mark.parametrize("max_age", [-1.0, float("nan")])
def test_unusable_age_budget_fails_closed(max_age):
    planner = _planner().lane_change_planner
    assert planner.denial_reason(
        _observation(2.0), current_time_s=2.0, max_age_s=max_age
    ) == "observation_timestamp_invalid"



