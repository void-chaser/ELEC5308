"""A2 BasicPlanner lane-change interface regression tests."""

from types import SimpleNamespace

import pytest

from group2_autonomy.core import NavigationGoal, VehicleState
from group2_autonomy.planning import BasicPlanner, TargetLaneObservation


def _inputs():
    vehicle = VehicleState(
        speed_mps=5.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )

    perception = SimpleNamespace(
        lane_result=None,
        detections=(),
        hazard_detections=None,
        traffic_conditions=(),
        timestamp=1.0,
    )

    goal = NavigationGoal(waypoints=((0.0, 0.0), (30.0, 0.0)))

    return vehicle, perception, goal


def _observation(**overrides):
    fields = {
        "lateral_offset_m": 3.5,
        "boundary_crossing_allowed": True,
        "nearest_front_gap_m": 25.0,
        "nearest_rear_gap_m": 25.0,
        "lane_geometry_valid": True,
        "observation_timestamp_s": 1.0,
        "from_lane_id": "source",
        "to_lane_id": "target",
        "change_side": "left",
        "front_coverage_valid": True,
        "rear_coverage_valid": True,
        "front_closing_speed_mps": 0.0,
        "rear_closing_speed_mps": 0.0,
    }
    fields.update(overrides)
    return TargetLaneObservation(**fields)


def test_no_request_stays_in_original_lane():
    vehicle, perception, goal = _inputs()

    path = BasicPlanner().plan(vehicle, perception, goal)

    assert path.waypoints
    assert all(abs(y) < 1e-6 for _, y in path.waypoints)


def test_safe_lane_change_generates_lateral_path():
    vehicle, perception, goal = _inputs()

    path = BasicPlanner().plan(
        vehicle,
        perception,
        goal,
        lane_change_observation=_observation(),
    )

    assert path.waypoints
    assert path.waypoints[0][1] == pytest.approx(0.0)
    assert path.waypoints[-1][1] == pytest.approx(3.5, abs=0.05)
    assert any(0.1 < y < 3.4 for _, y in path.waypoints)


@pytest.mark.parametrize(
    "unsafe_change",
    [
        {"nearest_rear_gap_m": 5.0},
        {"nearest_front_gap_m": 5.0},
        {"nearest_rear_gap_m": None},
        {"nearest_front_gap_m": None},
        {"boundary_crossing_allowed": False},
        {"lane_geometry_valid": False},
        {"nearest_front_gap_m": float("nan")},
        {"nearest_rear_gap_m": float("inf")},
        {"lateral_offset_m": float("nan")},
        {"lateral_offset_m": 0.0},
        {"observation_timestamp_s": float("nan")},
        {"observation_timestamp_s": 1.2},
        {"observation_timestamp_s": 0.0},
        {"front_coverage_valid": False},
        {"rear_coverage_valid": False},
        {"front_clear": False, "nearest_front_gap_m": None},
        {"rear_clear": False, "nearest_rear_gap_m": None},
        {"nearest_front_gap_m": 10.0, "front_closing_speed_mps": 4.0},
        {"nearest_rear_gap_m": 10.0, "rear_closing_speed_mps": 4.0},
    ],
)
def test_unsafe_request_keeps_original_path(unsafe_change):
    vehicle, perception, goal = _inputs()

    path = BasicPlanner().plan(
        vehicle,
        perception,
        goal,
        lane_change_observation=_observation(**unsafe_change),
    )

    assert path.waypoints
    assert all(abs(y) < 1e-6 for _, y in path.waypoints)


def test_missing_hazard_detections_preserves_legacy_interface():
    vehicle, perception, goal = _inputs()

    del perception.hazard_detections

    path = BasicPlanner().plan(vehicle, perception, goal)

    assert path.waypoints
    assert path.target_speed_mps >= 0.0


def test_empty_hazard_detections_allows_normal_planning():
    vehicle, perception, goal = _inputs()

    perception.hazard_detections = ()

    path = BasicPlanner().plan(vehicle, perception, goal)

    assert path.waypoints
    assert path.target_speed_mps > 0.0
