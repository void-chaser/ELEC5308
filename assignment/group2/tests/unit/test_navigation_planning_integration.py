
"""Integration tests for the Navigation-to-Planning bridge."""

from unittest.mock import Mock

import pytest
from examples.webots_demo.controllers.group2_demo.navigation_guidance import (
    NavigationInstruction,
    RouteEdgeInstruction,
)
from examples.webots_demo.controllers.group2_demo.navigation_planner_bridge import (
    NavigationPlannerBridge,
)

from group2_autonomy.core import (
    LaneResult,
    PerceptionResult,
    PlannedPath,
    VehicleState,
)
from group2_autonomy.planning import (
    BasicPlanner,
    TargetLaneObservation,
)


@pytest.fixture
def vehicle_state():
    return VehicleState(
        speed_mps=5.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )


@pytest.fixture
def perception():
    return PerceptionResult(timestamp=1.0)


@pytest.fixture
def base_path():
    return PlannedPath(
        waypoints=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0)),
        target_speed_mps=8.0,
        timestamp=1.0,
    )


@pytest.fixture
def planner(base_path):
    mock_planner = Mock()
    mock_planner.plan.return_value = base_path
    return mock_planner


@pytest.fixture
def bridge(planner):
    return NavigationPlannerBridge(planner)


@pytest.fixture
def real_planner():
    return BasicPlanner(
        prefer_navigation_route=True,
        smoothing_window=1,
    )


@pytest.fixture
def navigation_instruction():
    return NavigationInstruction(
        status="NAVIGATING",
        local_path_m=(
            (0.0, 0.0),
            (10.0, 1.0),
            (20.0, 2.0),
            (30.0, 3.0),
        ),
    )


@pytest.fixture
def lane_change_instruction():
    return NavigationInstruction(
        status="NAVIGATING",
        local_path_m=(
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
        ),
        route_epoch=1,
        next_maneuver="change_left",
        local_edges=(
            RouteEdgeInstruction(
                "source_wp",
                "target_wp",
                "change_left",
                0.0,
                from_lane_id="source",
                to_lane_id="target",
                crossing_side="left",
                source_path_index=1,
                route_epoch=1,
                edge_key="1:0:source_wp->target_wp:change_left",
                boundary_permission_key="test_permission",
                permission_range_m=(0.0, 100.0),
                direction="F",
                source_road_s_m=10.0,
            ),
        ),
    )


@pytest.fixture
def safe_lane_change_observation():
    # Synthetic data for interface tests only.
    return TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=25.0,
        nearest_rear_gap_m=25.0,
        lane_geometry_valid=True,
        observation_timestamp_s=1.0,
        from_lane_id="source",
        to_lane_id="target",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=1,
        edge_key="1:0:source_wp->target_wp:change_left",
        from_waypoint_id="source_wp",
        to_waypoint_id="target_wp",
        boundary_permission_key="test_permission",
        observed_source_road_s_m=10.0,
        observed_direction="F",
    )


def assert_navigation_geometry(path):
    """Verify that resampled points follow the navigation route."""

    assert path.waypoints

    for x, y in path.waypoints:
        assert y == pytest.approx(0.1 * x, abs=1e-6)


# ============================================================
# Navigation Bridge Tests (Mock Planner)
# ============================================================


def test_waiting_for_destination_stops(
    bridge, planner, vehicle_state, perception
):
    """Vehicle must stop when no destination is selected."""

    result = bridge.plan(vehicle_state, perception)

    assert result.target_speed_mps == 0.0
    assert result.waypoints == ()
    assert result.timestamp == perception.timestamp

    planner.plan.assert_not_called()


def test_navigation_route_forwarded(
    bridge, planner, vehicle_state, perception, base_path
):
    """Navigation route must be forwarded to the planner."""

    instruction = NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((5.0, 0.0), (15.0, 0.0)),
    )

    bridge.set_instruction(instruction)

    result = bridge.plan(vehicle_state, perception)

    assert result == base_path

    planner.plan.assert_called_once()

    args, _ = planner.plan.call_args

    assert args[0] is vehicle_state
    assert args[1] is perception
    assert args[2].waypoints == instruction.local_path_m


def test_arrival_approach_reduces_speed(
    bridge, planner, vehicle_state, perception
):
    """Target speed must decrease near the destination."""

    instruction = NavigationInstruction(
        status="ARRIVAL_APPROACH",
        local_path_m=((2.0, 0.0), (4.0, 0.0)),
        distance_to_destination_m=2.0,
    )

    bridge.set_instruction(instruction)

    result = bridge.plan(vehicle_state, perception)

    assert 0.0 < result.target_speed_mps < 8.0
    assert result.waypoints
    assert result.timestamp == perception.timestamp

    planner.plan.assert_called_once()


def test_arrival_at_destination_stops(
    bridge, planner, vehicle_state, perception
):
    """Vehicle must stop when sufficiently close to the destination."""

    instruction = NavigationInstruction(
        status="ARRIVAL_APPROACH",
        local_path_m=((1.0, 0.0),),
        distance_to_destination_m=0.2,
    )

    bridge.set_instruction(instruction)

    result = bridge.plan(vehicle_state, perception)

    assert result.target_speed_mps == 0.0
    assert result.waypoints == ()

    planner.plan.assert_called_once()


def test_lane_change_observation_rejected_without_route_edge(
    bridge, planner, vehicle_state, perception,
    safe_lane_change_observation
):
    """An observation cannot authorize a change without a route edge."""

    instruction = NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((5.0, 0.0), (15.0, 0.0)),
    )

    bridge.set_instruction(instruction)

    bridge.plan(
        vehicle_state,
        perception,
        lane_change_observation=safe_lane_change_observation,
    )

    planner.plan.assert_called_once()

    args, kwargs = planner.plan.call_args

    assert args[0] is vehicle_state
    assert args[1] is perception
    assert args[2].waypoints == instruction.local_path_m
    assert "lane_change_observation" not in kwargs


def test_navigation_error_stops(
    bridge, planner, vehicle_state, perception
):
    """Navigation errors must trigger a safe stop."""

    bridge.set_instruction(
        NavigationInstruction(status="ERROR")
    )

    result = bridge.plan(vehicle_state, perception)

    assert result.target_speed_mps == 0.0
    assert result.waypoints == ()
    assert result.timestamp == perception.timestamp

    planner.plan.assert_not_called()


# ============================================================
# Real BasicPlanner Integration Tests
# ============================================================


def test_real_planner_prefers_navigation_route(
    real_planner,
    vehicle_state,
    navigation_instruction,
):
    """Navigation route takes priority over the detected lane centreline."""

    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=LaneResult(
            centreline=(
                (0.0, 0.0),
                (10.0, 0.0),
                (20.0, 0.0),
            ),
            confidence=1.0,
        ),
    )

    bridge = NavigationPlannerBridge(real_planner)
    bridge.set_instruction(navigation_instruction)

    result = bridge.plan(vehicle_state, perception)

    assert_navigation_geometry(result)

    assert len(result.waypoints) > len(
        navigation_instruction.local_path_m
    )

    assert real_planner.lane_change_state == "IDLE"


def test_real_planner_lane_change_overrides_navigation(
    real_planner,
    vehicle_state,
    perception,
    lane_change_instruction,
    safe_lane_change_observation,
):
    """An authorized lane change overrides the navigation route."""

    bridge = NavigationPlannerBridge(real_planner)
    bridge.set_instruction(lane_change_instruction)

    result = bridge.plan(
        vehicle_state,
        perception,
        lane_change_observation=safe_lane_change_observation,
    )

    assert real_planner.lane_change_state == "EXECUTING"
    assert result.waypoints
    assert any(y > 0.0 for _, y in result.waypoints)
    assert not result.emergency_stop


def test_real_planner_holds_lane_change_on_observation_loss(
    real_planner,
    vehicle_state,
    perception,
    lane_change_instruction,
    safe_lane_change_observation,
):
    """An active lane change must retain its path and stop on evidence loss."""

    bridge = NavigationPlannerBridge(real_planner)
    bridge.set_instruction(lane_change_instruction)

    bridge.plan(
        vehicle_state,
        perception,
        lane_change_observation=safe_lane_change_observation,
    )

    assert real_planner.lane_change_state == "EXECUTING"

    frozen_world_path = real_planner._lane_change_world_path
    assert frozen_world_path is not None

    next_state = VehicleState(
        speed_mps=5.0,
        position=(5.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=2.0,
    )

    result = bridge.plan(
        next_state,
        PerceptionResult(timestamp=2.0),
        lane_change_observation=None,
    )

    assert real_planner.lane_change_state == "EXECUTING"
    assert real_planner._lane_change_world_path == frozen_world_path
    assert result.emergency_stop
    assert result.target_speed_mps == 0.0
    assert result.waypoints


def test_real_planner_stops_when_lane_change_observation_lost(
    real_planner,
    vehicle_state,
    perception,
    lane_change_instruction,
    safe_lane_change_observation,
):
    """Missing clearance data must stop an active lane change."""

    bridge = NavigationPlannerBridge(real_planner)
    bridge.set_instruction(lane_change_instruction)

    bridge.plan(
        vehicle_state,
        perception,
        lane_change_observation=safe_lane_change_observation,
    )

    assert real_planner.lane_change_state == "EXECUTING"

    next_state = VehicleState(
        speed_mps=5.0,
        position=(5.0, 0.5),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=2.0,
    )

    result = bridge.plan(
        next_state,
        PerceptionResult(timestamp=2.0),
        lane_change_observation=None,
    )

    assert real_planner.lane_change_state == "EXECUTING"
    assert result.emergency_stop
    assert result.target_speed_mps == 0.0
    assert result.waypoints
