"""Unit tests for the read-only navigation -> planner integration."""
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

CONTROLLERS = Path(__file__).resolve().parents[1] / 'controllers' / 'group2_demo'
sys.path.insert(0, str(CONTROLLERS))

from navigation_guidance import NavigationInstruction, RouteEdgeInstruction, make_instruction
from navigation_planner_bridge import (
    GEOMETRIC_STOP_MARGIN_M,
    LANE_CHANGE_EXECUTION_MAX_SPEED_MPS,
    NavigationPlannerBridge,
)

from group2_autonomy.control import BasicController
from group2_autonomy.core import PerceptionResult, PlannedPath, VehicleState
from group2_autonomy.planning import BasicPlanner
from group2_autonomy.planning.lane_change import LaneChangePlanner, TargetLaneObservation


def route_state(timestamp=1.0, speed=0.0, x=0.0, y=0.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=0.0,
                        yaw_rate_rad_s=0.0, timestamp=timestamp)


class FakePlanner:
    def __init__(self):
        self.calls = 0
        self.last_goal = None
        self.last_observation = None
        self.lane_change_planner = LaneChangePlanner()

    def plan(self, vehicle_state, perception, goal=None, lane_change_observation=None):
        self.calls += 1
        self.last_goal = goal
        self.last_observation = lane_change_observation
        return PlannedPath(
            waypoints=((0.0, 0.0), (10.0, 0.0)),
            target_speed_mps=5.0,
            timestamp=perception.timestamp,
        )


def test_wait_does_not_call_original_planner():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    path = gate.plan(None, SimpleNamespace(timestamp=1.0))
    assert path.waypoints == ()
    assert path.target_speed_mps == 0.0
    assert original.calls == 0


def test_navigate_respects_short_route_horizon_speed_cap():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status='NAVIGATING',
        local_path_m=((0.0, 0.0), (10.0, 1.0)),
        next_maneuver='left',
        next_forward_m=10.0,
        next_left_m=1.0,
    ))
    path = gate.plan(None, SimpleNamespace(timestamp=2.0))
    assert path.target_speed_mps == pytest.approx(
        min(5.0, gate._admissible_speed(math.hypot(10.0, 1.0)))
    )
    assert original.calls == 1
    assert original.last_goal is not None
    assert original.last_goal.waypoints[-1] == (10.0, 1.0)


def test_candidate_lane_change_maneuver_cannot_bypass_safety_gate():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.last_lane_change_gate_reason = 'navigation_not_active'
    gate.set_instruction(NavigationInstruction(
        status='NAVIGATING',
        local_path_m=((0.0, 0.0), (10.0, 0.0), (20.0, 1.0)),
        route_epoch=1,
        next_maneuver='change_left',
        next_forward_m=10.0,
        next_left_m=1.0,
        local_edges=(RouteEdgeInstruction(
            from_waypoint_id="from", to_waypoint_id="to", edge_type="change_left",
            distance_to_m=10.0, from_lane_id="A:F0", to_lane_id="A:F1",
            crossing_side="left", source_path_index=1, route_epoch=1,
            edge_key="route1:0:from->to", boundary_permission_key="permit",
            permission_range_m=(0.0, 100.0), direction="F", source_road_s_m=20.0,
        ),),
    ))

    path = gate.plan(route_state(timestamp=2.5), SimpleNamespace(timestamp=2.5))

    assert path.waypoints
    assert 0.0 < path.target_speed_mps < 5.0
    assert path.timestamp == 2.5
    assert original.calls == 1
    assert original.last_goal.waypoints[0] == (0.0, 0.0)
    assert all(left == 0.0 for _, left in original.last_goal.waypoints)
    assert original.last_observation is None
    assert gate.last_lane_change_gate_reason != 'navigation_not_active'


def test_candidate_right_lane_change_is_also_held():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status='ARRIVAL_APPROACH',
        local_path_m=((0.0, 0.0), (10.0, 0.0), (20.0, -1.0)),
        route_epoch=1,
        next_maneuver='change_right',
        distance_to_destination_m=4.0,
        local_edges=(RouteEdgeInstruction(
            from_waypoint_id="from", to_waypoint_id="to", edge_type="change_right",
            distance_to_m=10.0, from_lane_id="A:F1", to_lane_id="A:F0",
            crossing_side="right", source_path_index=1, route_epoch=1,
            edge_key="route1:0:from->to", boundary_permission_key="permit",
            permission_range_m=(0.0, 100.0), direction="F", source_road_s_m=20.0,
        ),),
    ))

    path = gate.plan(route_state(timestamp=2.6), SimpleNamespace(timestamp=2.6))

    assert path.waypoints
    assert 0.0 < path.target_speed_mps < 5.0
    assert original.calls == 1
    assert original.last_observation is None


def test_turn_before_change_edge_keeps_typed_order_and_approaches_source():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (8.0, 0.0), (16.0, 0.0), (24.0, 3.0), (32.0, 3.0)),
        next_maneuver="right",
        local_edges=(
            RouteEdgeInstruction("a", "b", "right", 8.0,
                                 from_lane_id="A:F0", to_lane_id="B:F0",
                                 junction_id="J", source_path_index=1),
            RouteEdgeInstruction("b", "c", "follow", 16.0,
                                 from_lane_id="B:F0", to_lane_id="B:F0",
                                 junction_id="J", source_path_index=2),
            RouteEdgeInstruction("c", "d", "change_left", 24.544,
                                 from_lane_id="B:F0", to_lane_id="B:F1",
                                 crossing_side="left", source_path_index=3, route_epoch=1,
                                 edge_key="route1:2:c->d", boundary_permission_key="permit",
                                 permission_range_m=(0.0, 100.0), direction="F",
                                 source_road_s_m=30.0),
        ),
        route_epoch=1,
    ))
    path = gate.plan(route_state(timestamp=2.7), SimpleNamespace(timestamp=2.7))
    assert original.calls == 1
    assert original.last_goal.waypoints[-1][0] < 24.0
    assert path.waypoints
    assert path.target_speed_mps > 0.0  # it does not stop at the route origin
    assert path.target_speed_mps <= gate._admissible_speed(24.544)


def test_change_edge_in_local_horizon_is_gated_even_when_not_next_maneuver():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (30.0, 3.0), (40.0, 3.0)),
        next_maneuver="right",
        local_edges=(
            RouteEdgeInstruction("a", "b", "right", 10.0,
                                 from_lane_id="A:F0", to_lane_id="B:F0",
                                 junction_id="J", source_path_index=1),
            RouteEdgeInstruction("b", "c", "follow", 20.0,
                                 from_lane_id="B:F0", to_lane_id="B:F0",
                                 source_path_index=2),
            RouteEdgeInstruction("c", "d", "change_left", 30.44,
                                 from_lane_id="B:F0", to_lane_id="B:F1",
                                 crossing_side="left", source_path_index=3, route_epoch=1,
                                 edge_key="route1:2:c->d", boundary_permission_key="permit",
                                 permission_range_m=(0.0, 100.0), direction="F",
                                 source_road_s_m=30.0),
        ),
        route_epoch=1,
    ))
    path = gate.plan(route_state(timestamp=2.8), SimpleNamespace(timestamp=2.8))
    assert original.calls == 1
    assert original.last_observation is None
    assert original.last_goal.waypoints[-1][0] < 30.0
    assert path.waypoints


def test_future_change_outside_local_horizon_does_not_stop_at_route_start():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0)),
        next_maneuver="change_left",  # full route, beyond this local edge horizon
        local_edges=(RouteEdgeInstruction("a", "b", "follow", 10.0,
                                          from_lane_id="A:F0", to_lane_id="A:F0",
                                          source_path_index=1),),
    ))
    path = gate.plan(None, SimpleNamespace(timestamp=2.9))
    assert original.calls == 1
    assert original.last_goal.waypoints == ((0.0, 0.0), (10.0, 0.0), (20.0, 0.0))
    assert path.target_speed_mps == 5.0


def test_change_edge_enters_horizon_with_source_clip_before_plain_goal():
    route = {
        "route_epoch": 7,
        "waypoints": [
            {"id": "a", "x": 0.0, "y": 0.0, "heading_rad": 0.0, "lane_id": "A:F0"},
            {"id": "b", "x": 20.0, "y": 0.0, "heading_rad": 0.0, "lane_id": "A:F0"},
            {"id": "c", "x": 34.0, "y": 0.0, "heading_rad": 0.0, "lane_id": "A:F0"},
            {"id": "d", "x": 40.0, "y": 3.5, "heading_rad": 0.0, "lane_id": "A:F1"},
        ],
        "edges": [
            {"from": "a", "to": "b", "type": "follow"},
            {"from": "b", "to": "c", "type": "follow"},
            {"from": "c", "to": "d", "type": "change_left",
             "from_lane_id": "A:F0", "to_lane_id": "A:F1", "crossing_side": "left"},
        ],
    }
    instruction, _ = make_instruction(
        route, route_state(), previous_index=0, horizon_m=35.0,
    )

    change = next(edge for edge in instruction.local_edges
                  if edge.edge_type == "change_left")
    assert change.source_path_index == 3
    assert change.distance_to_m == pytest.approx(34.0)
    goal = instruction.to_navigation_goal()
    assert goal is not None
    assert goal.waypoints[-1] == pytest.approx((34.0, 0.0))
    assert all(abs(left) < 1e-9 for _, left in goal.waypoints)


def test_guidance_retains_turn_then_change_sequence_with_positions():
    points = []
    for index, x in enumerate((0.0, 10.0, 20.0, 30.0, 40.0)):
        points.append({
            "id": f"p{index}", "x": x, "y": 0.0 if index < 3 else 3.0,
                "heading_rad": 0.0, "road_id": "R",
                "lane_id": "R:F0" if index == 0 else "S:F0" if index < 3 else "S:F1",
            "direction": "F",
        })
    edges = [
        {"from": "p0", "to": "p1", "type": "right", "from_lane_id": "R:F0",
         "to_lane_id": "S:F0", "junction_id": "J"},
        {"from": "p1", "to": "p2", "type": "follow", "from_lane_id": "S:F0",
         "to_lane_id": "S:F0"},
        {"from": "p2", "to": "p3", "type": "change_left", "from_lane_id": "S:F0",
         "to_lane_id": "S:F1", "crossing_side": "left"},
        {"from": "p3", "to": "p4", "type": "follow", "from_lane_id": "S:F1",
         "to_lane_id": "S:F1"},
    ]
    route = {"waypoints": points, "edges": edges, "destination_id": "D"}
    state = SimpleNamespace(position=(0.0, 0.0), heading_rad=0.0, speed_mps=5.0)
    instruction, _ = make_instruction(route, state)
    assert instruction.next_maneuver == "right"
    assert [edge.edge_type for edge in instruction.local_edges] == [
        "right", "follow", "change_left", "follow",
    ]
    assert instruction.local_edges[2].crossing_side == "left"
    assert instruction.local_edges[2].distance_to_m == 20.0

    planner = FakePlanner()
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(instruction)
    path = bridge.plan(route_state(timestamp=3.0), SimpleNamespace(timestamp=3.0))
    assert planner.last_goal.waypoints[-1] == pytest.approx(
        (20.0 - GEOMETRIC_STOP_MARGIN_M, 0.0)
    )
    assert planner.last_observation is None
    assert path.waypoints


def test_typed_change_edge_without_safe_observation_is_not_authorized_by_waypoints():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(
        status="NAVIGATING", next_maneuver="change_left",
        local_path_m=((0.0, 0.0), (0.0, 0.0), (10.0, 0.0)),
        route_epoch=1,
        local_edges=(RouteEdgeInstruction(
            "a", "b", "change_left", 0.0, from_lane_id="A:F0",
            to_lane_id="A:F1", crossing_side="left", source_path_index=1,
            route_epoch=1, edge_key="route1:0:a->b", boundary_permission_key="permit",
            permission_range_m=(0.0, 100.0), direction="F", source_road_s_m=20.0,
        ),),
    ))
    path = gate.plan(route_state(timestamp=3.0), SimpleNamespace(timestamp=3.0))
    assert path.waypoints
    assert all(left == 0.0 for _, left in original.last_goal.waypoints)
    assert original.last_observation is None


def test_stop_command_full_stop():
    original = FakePlanner()
    gate = NavigationPlannerBridge(original)
    gate.set_instruction(NavigationInstruction(status='STOP_REQUESTED'))
    path = gate.plan(None, SimpleNamespace(timestamp=3.0))
    assert path.target_speed_mps == 0.0 and not path.waypoints


def test_arrival_speed_is_planner_decision():
    gate = NavigationPlannerBridge(FakePlanner())
    gate.set_instruction(NavigationInstruction(
        status='ARRIVAL_APPROACH',
        local_path_m=((0.0, 0.0), (7.0, 0.0)),
        distance_to_destination_m=4.0,
    ))
    path = gate.plan(None, SimpleNamespace(timestamp=4.0))
    assert 0.0 < path.target_speed_mps < 5.0


def test_nearest_waypoint_progress_cannot_forget_unapproved_change_edge():
    points = [
        {"id": "a", "x": 0.0, "y": 0.0, "heading_rad": 0.0, "lane_id": "R:F0"},
        {"id": "b", "x": 0.0, "y": 3.5, "heading_rad": 0.0, "lane_id": "R:F1"},
        {"id": "c", "x": 10.0, "y": 3.5, "heading_rad": 0.0, "lane_id": "R:F1"},
        {"id": "d", "x": 30.0, "y": 3.5, "heading_rad": 0.0, "lane_id": "R:F1"},
    ]
    route = {
        "waypoints": points,
        "edges": [
            {"from": "a", "to": "b", "type": "change_left", "from_lane_id": "R:F0",
             "to_lane_id": "R:F1", "crossing_side": "left"},
            {"from": "b", "to": "c", "type": "follow", "from_lane_id": "R:F1", "to_lane_id": "R:F1"},
            {"from": "c", "to": "d", "type": "follow", "from_lane_id": "R:F1", "to_lane_id": "R:F1"},
        ],
    }
    state = VehicleState(speed_mps=5.0, position=(8.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)

    instruction, index = make_instruction(route, state, previous_index=0)

    # The current nearest-point logic moves to c (index 2), losing the only
    # typed request and exposing a target-lane goal through the bridge.
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(instruction)
    path = bridge.plan(state, SimpleNamespace(timestamp=1.0, lane_result=None,
                                              detections=(), hazard_detections=None,
                                              traffic_conditions=()))

    assert index <= 0, "route progress crossed an unapproved lane-change edge"
    assert instruction.status == "OFF_ROUTE"
    assert instruction.progress_barrier_edge_key == "0:0:a->b:change_left"
    assert path.target_speed_mps == 0.0
    assert not any(left_m > 0.1 for _, left_m in path.waypoints)
    assert bridge.last_lane_change_gate_reason == "route_progress_barrier_passed"


def test_qualified_observation_without_planner_takeover_keeps_safe_prefix():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    planner._lane_change_request_latched = True
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (0.0, 0.0), (10.0, 3.5), (20.0, 3.5)),
        next_maneuver="change_left",
        route_epoch=1,
        local_edges=(RouteEdgeInstruction(
            "a", "b", "change_left", 0.0, from_lane_id="R:F0",
            to_lane_id="R:F1", crossing_side="left", source_path_index=1,
            route_epoch=1, edge_key="route1:0:a->b", boundary_permission_key="permit",
            permission_range_m=(0.0, 100.0), direction="F",
        ), RouteEdgeInstruction(
            "b", "c", "follow", 5.0, from_lane_id="R:F1",
            to_lane_id="R:F1", source_path_index=2, route_epoch=1,
            edge_key="route1:1:b->c", direction="F",
        )),
    ))
    state = VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)
    observation = TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0,
        nearest_rear_gap_m=30.0,
        lane_geometry_valid=True,
        observation_timestamp_s=1.0,
        from_lane_id="R:F0",
        to_lane_id="R:F1",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=1,
        edge_key="route1:0:a->b",
        from_waypoint_id="a",
        to_waypoint_id="b",
        boundary_permission_key="permit",
        observed_source_road_s_m=10.0,
        observed_direction="F",
    )

    path = bridge.plan(state, PerceptionResult(timestamp=1.0), lane_change_observation=observation)

    assert planner.lane_change_state == "IDLE"
    assert path.target_speed_mps == 0.0
    assert not any(left_m > 0.1 for _, left_m in path.waypoints)


def _direct_change_instruction(*, distance=10.0, edge_key="route1:0:a->b",
                               route_epoch=1, source_index=1, edge_type="change_left",
                               boundary_permission_key=None):
    return NavigationInstruction(
        status="NAVIGATING",
        route_epoch=route_epoch,
        next_maneuver=edge_type,
        local_path_m=((0.0, 0.0), (distance, 0.0), (distance, 3.5)),
        local_edges=(RouteEdgeInstruction(
            "a", "b", edge_type, distance, from_lane_id="R:F0",
            to_lane_id="R:F1", crossing_side="left" if edge_type == "change_left" else "right",
            source_path_index=source_index, route_epoch=route_epoch,
            edge_key=edge_key, boundary_permission_key=boundary_permission_key,
            permission_range_m=(0.0, 100.0) if boundary_permission_key else None,
            direction="F" if boundary_permission_key else None,
            source_road_s_m=20.0 if boundary_permission_key else None,
        ),),
    )


def test_direct_navigation_goal_conversion_removes_change_geometry():
    instruction = _direct_change_instruction(distance=10.0, boundary_permission_key="permit")
    goal = instruction.to_navigation_goal()
    assert goal is not None
    assert goal.waypoints == ((0.0, 0.0), (10.0, 0.0))
    assert all(left == 0.0 for _, left in goal.waypoints)


@pytest.mark.parametrize("mutation", [
    {"edge_type": "unknown"},
    {"source_index": 0},
    {"distance": -1.0},
    {"distance": math.nan},
])
def test_direct_navigation_goal_rejects_unknown_index_or_distance(mutation):
    instruction = _direct_change_instruction(**mutation)
    assert instruction.to_navigation_goal() is None


def test_direct_conversion_rejects_missing_typed_edge_and_discontinuous_sequence():
    missing = NavigationInstruction(
        status="NAVIGATING", next_maneuver="change_left", distance_to_maneuver_m=10.0,
        local_path_m=((0.0, 0.0), (10.0, 0.0), (10.0, 3.5)),
    )
    assert missing.to_navigation_goal() is None

    discontinuous = NavigationInstruction(
        status="NAVIGATING", route_epoch=1,
        local_path_m=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (20.0, 3.5)),
        local_edges=(
            RouteEdgeInstruction("a", "b", "follow", 10.0, source_path_index=1),
            RouteEdgeInstruction("c", "d", "change_left", 20.0,
                                 from_lane_id="R:F0", to_lane_id="R:F1",
                                 crossing_side="left", source_path_index=2),
        ),
    )
    assert discontinuous.to_navigation_goal() is None

    untyped_geometry = NavigationInstruction(
        status="NAVIGATING", next_maneuver="change_left",
        distance_to_maneuver_m=40.0,
        local_path_m=((0.0, 0.0), (40.0, 0.0), (45.0, 3.5)),
    )
    assert untyped_geometry.to_navigation_goal() is None

    mislabeled_lane_transition = NavigationInstruction(
        status="NAVIGATING", route_epoch=1,
        local_path_m=((0.0, 0.0), (10.0, 0.0), (10.0, 3.5)),
        local_edges=(RouteEdgeInstruction(
            "a", "b", "follow", 10.0, from_lane_id="R:F0", to_lane_id="R:F1",
            source_path_index=1,
        ),),
    )
    assert mislabeled_lane_transition.to_navigation_goal() is None


def test_astar_follow_edge_cannot_hide_a_lane_transition():
    route = {
        "route_epoch": 1,
        "waypoints": [
            {"id": "a", "x": 0.0, "y": 0.0, "heading_rad": 0.0, "lane_id": "R:F0"},
            {"id": "b", "x": 10.0, "y": 3.5, "heading_rad": 0.0, "lane_id": "R:F1"},
        ],
        "edges": [{
            "from": "a", "to": "b", "type": "follow",
            "from_lane_id": "R:F0", "to_lane_id": "R:F1",
        }],
    }
    instruction, _ = make_instruction(route, route_state())
    assert instruction.status == "ERROR"
    assert instruction.to_navigation_goal() is None


def test_source_lane_constraint_survives_real_planner_smoothing_resampling_and_lookahead():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=5)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(NavigationInstruction(
        status="NAVIGATING", route_epoch=1,
        local_path_m=((0.0, 0.0), (3.0, 0.0), (6.0, 0.0),
                      (10.0, 0.0), (10.0, 3.5), (20.0, 3.5)),
        local_edges=(
            RouteEdgeInstruction("a", "b", "follow", 3.0,
                                 from_lane_id="R:F0", to_lane_id="R:F0", source_path_index=1),
            RouteEdgeInstruction("b", "c", "follow", 6.0,
                                 from_lane_id="R:F0", to_lane_id="R:F0", source_path_index=2),
            RouteEdgeInstruction("c", "d", "change_left", 10.0,
                                 from_lane_id="R:F0", to_lane_id="R:F1",
                                 crossing_side="left", source_path_index=3,
                                 route_epoch=1, edge_key="route1:2:c->d"),
            RouteEdgeInstruction("d", "e", "follow", 13.5,
                                 from_lane_id="R:F1", to_lane_id="R:F1", source_path_index=4),
        ),
    ))
    state = route_state(timestamp=1.0, speed=0.0)
    path = bridge.plan(state, PerceptionResult(timestamp=1.0))
    controller = BasicController()
    command = controller.compute(state, path)
    lookahead = controller._select_lookahead_waypoint(path, 5.0)

    assert path.waypoints
    assert all(abs(left_m) < 1.75 for _, left_m in path.waypoints)
    assert abs(lookahead[1]) < 1.75
    assert path.target_speed_mps <= bridge._admissible_speed(10.0)
    assert command.steering == pytest.approx(0.0)


def test_fresh_safe_observation_for_old_route_or_another_edge_is_rejected():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    planner._lane_change_request_latched = True
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(
        distance=3.5, edge_key="route2:4:a->b", route_epoch=2,
        boundary_permission_key="permit2",
    ))
    old_observation = TargetLaneObservation(
        lateral_offset_m=3.5, boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0, nearest_rear_gap_m=30.0,
        lane_geometry_valid=True, observation_timestamp_s=1.0,
        from_lane_id="R:F0", to_lane_id="R:F1", change_side="left",
        front_coverage_valid=True, rear_coverage_valid=True,
        front_closing_speed_mps=0.0, rear_closing_speed_mps=0.0,
        route_epoch=1, edge_key="route1:0:a->b", from_waypoint_id="a",
        to_waypoint_id="b", boundary_permission_key="permit1",
        observed_source_road_s_m=20.0, observed_direction="F",
    )
    path = bridge.plan(route_state(timestamp=1.0), PerceptionResult(timestamp=1.0),
                       lane_change_observation=old_observation)
    assert planner.lane_change_state == "IDLE"
    assert bridge.last_lane_change_gate_reason == "observation_request_identity_mismatch"
    assert not any(left > 0.0 for _, left in path.waypoints)


def test_approach_wait_wrong_evidence_then_correct_evidence_starts_change():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(
        distance=10.0, edge_key="route1:0:a->b", route_epoch=1,
        boundary_permission_key="permit1",
    ))
    approach_state = route_state(timestamp=1.0, speed=2.0)
    approach = bridge.plan(approach_state, PerceptionResult(timestamp=1.0))
    assert not approach.emergency_stop
    assert approach.target_speed_mps < 8.0
    assert all(abs(left_m) < 1e-9 for _, left_m in approach.waypoints)

    bridge.set_instruction(_direct_change_instruction(
        distance=3.0, edge_key="route1:0:a->b", route_epoch=1,
        boundary_permission_key="permit1",
    ))
    stopped_state = route_state(timestamp=2.0, speed=0.0)
    wrong = TargetLaneObservation(
        lateral_offset_m=3.5, boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0, nearest_rear_gap_m=30.0,
        lane_geometry_valid=True, observation_timestamp_s=2.0,
        from_lane_id="R:F0", to_lane_id="R:F1", change_side="left",
        front_coverage_valid=True, rear_coverage_valid=True,
        front_clear=False, rear_clear=False,
        front_closing_speed_mps=0.0, rear_closing_speed_mps=0.0,
        route_epoch=1, edge_key="another-edge", from_waypoint_id="a",
        to_waypoint_id="b", boundary_permission_key="permit1",
        observed_source_road_s_m=20.0, observed_direction="F",
    )
    rejected = bridge.plan(stopped_state, PerceptionResult(timestamp=2.0),
                           lane_change_observation=wrong)
    assert planner.lane_change_state == "IDLE"
    assert bridge.last_lane_change_gate_reason == "observation_request_identity_mismatch"
    assert all(abs(left_m) < 1e-9 for _, left_m in rejected.waypoints)

    correct = replace(wrong, edge_key="route1:0:a->b",
                      observation_timestamp_s=3.0)
    resumed = bridge.plan(route_state(timestamp=3.0, speed=0.0),
                          PerceptionResult(timestamp=3.0),
                          lane_change_observation=correct)
    assert planner.lane_change_state == "EXECUTING"
    assert planner._active_lane_change_identity == (1, "route1:0:a->b")
    assert any(left_m > 0.0 for _, left_m in resumed.waypoints)


def test_lane_change_gate_uses_planning_time_not_camera_time():
    """A gated camera frame must not make fresh truth look like it is from the future.

    Regression for serial-round-20261022-r2a run-normal-F-left: with a 50 ms
    camera period the reused frame timestamp trails the vehicle state by up to
    40 ms, so the old comparison (packet stamp vs camera stamp) reported
    observation_from_future once per camera period and braked the executing
    vehicle every 50 ms (287 of 1413 executing cycles, 1.41 m/s average).
    """
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=5.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(
        distance=3.0, edge_key="route1:0:a->b", route_epoch=1,
        boundary_permission_key="permit1",
    ))
    right_now = TargetLaneObservation(
        lateral_offset_m=3.5, boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0, nearest_rear_gap_m=30.0,
        lane_geometry_valid=True, observation_timestamp_s=2.0,
        from_lane_id="R:F0", to_lane_id="R:F1", change_side="left",
        front_coverage_valid=True, rear_coverage_valid=True,
        front_clear=False, rear_clear=False,
        front_closing_speed_mps=0.0, rear_closing_speed_mps=0.0,
        route_epoch=1, edge_key="route1:0:a->b", from_waypoint_id="a",
        to_waypoint_id="b", boundary_permission_key="permit1",
        observed_source_road_s_m=20.0, observed_direction="F",
    )
    # Camera frame sampled 30 ms before the state that produced the observation.
    started = bridge.plan(route_state(timestamp=2.0, speed=0.0),
                          PerceptionResult(timestamp=1.97),
                          lane_change_observation=right_now)
    assert bridge.last_lane_change_gate_reason == "planner_accepted_exact_edge"
    assert planner.lane_change_state == "EXECUTING"
    assert any(left_m > 0.0 for _, left_m in started.waypoints)

    # The same clock change must not weaken real staleness: an observation that
    # is 0.20 s old at planning time stays rejected even when the camera frame is
    # even older (age is measured against the vehicle state, not the image).
    stale_planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=5.0,
                                 smoothing_window=1)
    stale_bridge = NavigationPlannerBridge(stale_planner)
    stale_bridge.set_instruction(_direct_change_instruction(
        distance=3.0, edge_key="route1:0:a->b", route_epoch=1,
        boundary_permission_key="permit1",
    ))
    stale = replace(right_now, observation_timestamp_s=1.80)
    rejected = stale_bridge.plan(route_state(timestamp=2.0, speed=0.0),
                                 PerceptionResult(timestamp=1.75),
                                 lane_change_observation=stale)
    assert stale_planner.lane_change_state == "IDLE"
    assert stale_bridge.last_lane_change_gate_reason == "observation_stale"
    assert rejected.emergency_stop


def test_design_stop_distance_formula_and_infeasible_emergency_braking_gate():
    def discrete_stop_distance(initial_speed_mps, dt_s=0.01):
        speed = initial_speed_mps
        travelled = initial_speed_mps * 0.20  # design control/actuation delay
        while speed > 0.0:
            next_speed = max(0.0, speed - 1.5 * dt_s)
            travelled += (speed + next_speed) * 0.5 * dt_s
            speed = next_speed
        return travelled + GEOMETRIC_STOP_MARGIN_M  # body sweep, pose error, residual clearance

    for speed in (0.0, 2.0, 4.0, 6.0, LANE_CHANGE_EXECUTION_MAX_SPEED_MPS):
        assert discrete_stop_distance(speed) <= 35.0
        planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=25.0,
                               smoothing_window=5)
        bridge = NavigationPlannerBridge(planner)
        bridge.set_instruction(_direct_change_instruction(distance=35.0))
        state = route_state(timestamp=1.0, speed=speed)
        path = bridge.plan(state, SimpleNamespace(timestamp=1.0, lane_result=None,
                                                   detections=(), hazard_detections=None,
                                                   traffic_conditions=()))
        assert not path.emergency_stop
        assert path.target_speed_mps <= bridge._admissible_speed(35.0)
        assert NavigationPlannerBridge._stopping_distance(speed) <= 35.0
        assert all(abs(left) <= 1e-8 for _, left in path.waypoints)
        command = BasicController().compute(state, path)
        assert command.steering == pytest.approx(0.0)

    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=25.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(distance=35.0))
    fast_state = route_state(timestamp=2.0, speed=25.0)
    emergency = bridge.plan(fast_state, SimpleNamespace(timestamp=2.0, lane_result=None,
                                                          detections=(), hazard_detections=None,
                                                          traffic_conditions=()))
    command = BasicController().compute(fast_state, emergency)
    assert emergency.emergency_stop and emergency.target_speed_mps == 0.0
    assert command.throttle == 0.0 and command.brake == 1.0
    assert bridge.last_lane_change_gate_reason == "approach_stop_infeasible_emergency_brake"
    assert bridge.last_lane_change_gate["stopping_envelope_infeasible"] is True


def _gated_observation(stamp=2.0):
    return TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0,
        nearest_rear_gap_m=30.0,
        lane_geometry_valid=True,
        observation_timestamp_s=stamp,
        from_lane_id="R:F0",
        to_lane_id="R:F1",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=False,
        rear_clear=False,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=1,
        edge_key="route1:0:a->b",
        from_waypoint_id="a",
        to_waypoint_id="b",
        boundary_permission_key="permit1",
        observed_source_road_s_m=20.0,
        observed_direction="F",
    )


@pytest.mark.parametrize(("mode", "expected"), [
    ("stale", "observation_stale"),
    ("future", "observation_from_future"),
    ("missing", "observation_missing"),
    ("non_finite", "observation_timestamp_invalid"),
])
def test_bridge_gate_rejects_each_freshness_failure(mode, expected):
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(
        distance=4.8, boundary_permission_key="permit1",
    ))
    if mode == "missing":
        observation = None
    elif mode == "non_finite":
        observation = _gated_observation(float("nan"))
    elif mode == "stale":
        observation = _gated_observation(1.7)
    else:
        observation = _gated_observation(2.05)

    path = bridge.plan(route_state(timestamp=2.0), PerceptionResult(timestamp=2.0),
                       lane_change_observation=observation)
    assert bridge.last_lane_change_gate_reason == expected
    assert planner.lane_change_state == "IDLE"
    assert path.target_speed_mps < 25.0

def test_explicit_navigation_limit_is_respected_on_80m_straight():
    planner = FakePlanner()
    planner.plan = lambda state, perception, goal=None: PlannedPath(
        waypoints=((0.0, 0.0), (80.0, 0.0)),
        target_speed_mps=25.0,
        timestamp=perception.timestamp,
    )
    bridge = NavigationPlannerBridge(planner, navigation_max_speed_mps=2.0)
    bridge.set_instruction(NavigationInstruction(
        status="NAVIGATING", local_path_m=((0.0, 0.0), (80.0, 0.0)),
    ))
    path = bridge.plan(route_state(), SimpleNamespace(timestamp=1.0))
    assert path.target_speed_mps == pytest.approx(2.0)


def test_default_cruise_uses_long_horizon_without_execution_cap():
    planner = FakePlanner()
    planner.plan = lambda state, perception, goal=None: PlannedPath(
        waypoints=((0.0, 0.0), (80.0, 0.0)),
        target_speed_mps=25.0,
        timestamp=perception.timestamp,
    )
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(NavigationInstruction(
        status="NAVIGATING", local_path_m=((0.0, 0.0), (80.0, 0.0)),
    ))
    path = bridge.plan(route_state(), SimpleNamespace(timestamp=1.0))
    assert 13.89 <= path.target_speed_mps < 15.0


@pytest.mark.parametrize("distance", [10.0, 80.0])
def test_explicit_navigation_limit_is_respected_before_lane_change(distance):
    planner = FakePlanner()
    planner.plan = lambda state, perception, goal=None: PlannedPath(
        waypoints=((0.0, 0.0), (distance, 0.0)),
        target_speed_mps=25.0,
        timestamp=perception.timestamp,
    )
    bridge = NavigationPlannerBridge(planner, navigation_max_speed_mps=2.0)
    bridge.set_instruction(_direct_change_instruction(
        distance=distance, boundary_permission_key="permit",
    ))
    path = bridge.plan(route_state(), SimpleNamespace(timestamp=1.0))
    assert path.target_speed_mps <= 2.0
    assert not path.emergency_stop


@pytest.mark.parametrize("configured, expected", [(2.0, 2.0), (25.0, 8.0)])
def test_lane_change_execution_limit_remains_separate(configured, expected):
    bridge = NavigationPlannerBridge(FakePlanner(), navigation_max_speed_mps=configured)
    assert bridge._execution_speed_cap() == pytest.approx(expected)


@pytest.mark.parametrize("invalid", [-1.0, 0.0, 26.0, math.inf, math.nan, True])
def test_navigation_speed_cap_rejects_invalid_values(invalid):
    with pytest.raises(ValueError, match="navigation_max_speed_mps"):
        NavigationPlannerBridge(FakePlanner(), navigation_max_speed_mps=invalid)



def _junction_instruction(distance, *, kind="left", epoch=1):
    return NavigationInstruction(
        status="NAVIGATING", route_epoch=epoch,
        local_path_m=((0.0, 0.0), (distance, 0.0), (distance + 8.0, 4.0)),
        local_edges=(
            RouteEdgeInstruction(
                "road", "junction", kind, distance,
                source_path_index=1, route_epoch=epoch,
                edge_key=f"{epoch}:turn",
            ),
        ),
        next_maneuver=kind,
        next_heading_error_rad=math.radians(85),
    )


@pytest.mark.parametrize("kind", ["left", "right"])
def test_junction_turn_brakes_early_and_limits_speed_to_6_mps(kind):
    bridge = NavigationPlannerBridge(FakePlanner())
    far = bridge._junction_turn_speed_cap(_junction_instruction(80.0, kind=kind))
    near = bridge._junction_turn_speed_cap(_junction_instruction(12.0, kind=kind))
    assert 6.0 < far < 20.0
    assert near == pytest.approx(6.0)


@pytest.mark.parametrize("kind", ["change_left", "change_right", "straight"])
def test_lane_changes_and_straight_are_not_junction_turns(kind):
    bridge = NavigationPlannerBridge(FakePlanner())
    assert math.isinf(bridge._junction_turn_speed_cap(
        _junction_instruction(10.0, kind=kind)
    ))
    assert bridge.last_junction_turn_speed_cap_mps is None


def test_junction_turn_speed_limit_applies_to_actual_planned_path():
    planner = FakePlanner()
    planner.plan = lambda state, perception, goal=None: PlannedPath(
        waypoints=((0.0, 0.0), (80.0, 0.0)),
        target_speed_mps=25.0, timestamp=perception.timestamp,
    )
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_junction_instruction(10.0))
    path = bridge.plan(route_state(speed=0.0), SimpleNamespace(timestamp=1.0))
    assert path.target_speed_mps <= 6.0 + 1e-6


def test_junction_turn_cap_does_not_override_explicit_lower_speed():
    planner = FakePlanner()
    bridge = NavigationPlannerBridge(planner, navigation_max_speed_mps=2.0)
    bridge.set_instruction(_junction_instruction(10.0))
    path = bridge.plan(route_state(), SimpleNamespace(timestamp=1.0))
    assert path.target_speed_mps <= 2.0


def test_junction_turn_cap_is_held_after_edge_disappears():
    bridge = NavigationPlannerBridge(FakePlanner())
    bridge._junction_turn_speed_cap(_junction_instruction(5.0))
    vanished = NavigationInstruction(
        status="NAVIGATING", route_epoch=1, next_maneuver=None,
        next_heading_error_rad=math.radians(45),
        local_path_m=((0.0, 0.0), (20.0, 0.0)),
    )
    assert bridge._junction_turn_speed_cap(vanished) == pytest.approx(6.0)
    aligned = replace(vanished, next_heading_error_rad=0.0)
    assert math.isinf(bridge._junction_turn_speed_cap(aligned))


def test_completed_junction_releases_own_hold_before_later_junction():
    bridge = NavigationPlannerBridge(FakePlanner())
    near = _junction_instruction(5.0)
    assert bridge._junction_turn_speed_cap(near) == pytest.approx(6.0)
    assert bridge._junction_turn_hold_key == "1:turn"

    # The first turn has disappeared from the local path after completion.
    # A separate junction 70 m ahead must use its own braking envelope.
    later = replace(
        _junction_instruction(70.0),
        local_edges=(replace(_junction_instruction(70.0).local_edges[0],
                             edge_key="1:later-turn",
                             from_waypoint_id="downstream",
                             to_waypoint_id="next-junction"),),
        next_heading_error_rad=0.0,
    )
    cap = bridge._junction_turn_speed_cap(later)
    assert cap > 6.0
    assert cap == pytest.approx(
        max(6.0, -1.5 * 0.2
            + math.sqrt((1.5 * 0.2) ** 2 + 6.0 ** 2
                        + 2.0 * 1.5 * (70.0 - 12.0)))
    )
    assert bridge._junction_turn_hold_key is None


def test_unaligned_junction_keeps_hold_despite_later_turn():
    bridge = NavigationPlannerBridge(FakePlanner())
    bridge._junction_turn_speed_cap(_junction_instruction(5.0))
    later = replace(
        _junction_instruction(70.0),
        local_edges=(replace(_junction_instruction(70.0).local_edges[0],
                             edge_key="1:later-turn"),),
        next_heading_error_rad=math.radians(35.0),
    )
    assert bridge._junction_turn_speed_cap(later) == pytest.approx(6.0)
    assert bridge._junction_turn_hold_key == "1:turn"


@pytest.mark.parametrize("distance", [8.0, 12.0, 15.0, 18.0, 22.0, 25.0])
def test_early_lane_change_takeover_requires_qualified_evidence(distance):
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=distance, boundary_permission_key="permit1",
    )
    bridge.set_instruction(replace(
        instruction,
        local_edges=(replace(instruction.local_edges[0], source_road_s_m=40.0),),
    ))
    observation = replace(
        _gated_observation(2.0),
        observed_source_road_s_m=40.0 - distance,
    )
    state = route_state(timestamp=2.0, speed=0.0)
    path = bridge.plan(
        state, PerceptionResult(timestamp=2.0),
        lane_change_observation=observation,
    )
    assert bridge.last_lane_change_gate_reason == "planner_accepted_exact_edge"
    assert planner.lane_change_state == "EXECUTING"
    assert path.waypoints
    assert path.target_speed_mps <= LANE_CHANGE_EXECUTION_MAX_SPEED_MPS


def test_early_lane_change_without_evidence_remains_in_source_lane():
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(_direct_change_instruction(
        distance=15.0, boundary_permission_key="permit1",
    ))
    path = bridge.plan(
        route_state(timestamp=2.0, speed=0.0),
        PerceptionResult(timestamp=2.0),
    )
    assert planner.lane_change_state == "IDLE"
    assert path.waypoints
    assert all(abs(y) <= 1e-8 for _, y in path.waypoints)
    assert path.target_speed_mps <= bridge._admissible_speed(15.0)


def test_early_lane_change_rejects_pose_outside_safe_start_interval():
    bridge = NavigationPlannerBridge(FakePlanner())
    edge = _direct_change_instruction(
        distance=12.0, boundary_permission_key="permit1",
    ).local_edges[0]
    bridge.set_instruction(_direct_change_instruction(
        distance=12.0, boundary_permission_key="permit1",
    ))
    observation = replace(_gated_observation(2.0), observed_source_road_s_m=6.0)
    assert not bridge._observation_matches_edge(observation, edge, 2.0)
    assert bridge.last_lane_change_gate_reason == "observation_outside_permission_interval"



def test_early_lane_change_outside_extended_25m_trigger_does_not_take_over():
    """At 25m the manoeuvre may start if safe; beyond 25m it must still wait."""
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=26.0, boundary_permission_key="permit1",
    )
    bridge.set_instruction(replace(
        instruction,
        local_edges=(replace(instruction.local_edges[0], source_road_s_m=50.0),),
    ))
    observation = replace(
        _gated_observation(2.0),
        observed_source_road_s_m=24.0,
    )
    path = bridge.plan(
        route_state(timestamp=2.0, speed=0.0),
        PerceptionResult(timestamp=2.0),
        lane_change_observation=observation,
    )
    assert planner.lane_change_state == "IDLE"
    assert bridge.last_lane_change_gate_reason in (
        "observation_not_qualified", "planner_did_not_take_over",
    )
    assert path.waypoints
    assert all(abs(y) < 1e-6 for _, y in path.waypoints)


def test_extended_trigger_does_not_override_unsafe_lane_change_observation():
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=24.0, boundary_permission_key="permit1",
    )
    bridge.set_instruction(replace(
        instruction,
        local_edges=(replace(instruction.local_edges[0], source_road_s_m=50.0),),
    ))
    observation = replace(
        _gated_observation(2.0),
        observed_source_road_s_m=26.0,
        boundary_crossing_allowed=False,
    )
    bridge.plan(
        route_state(timestamp=2.0, speed=0.0),
        PerceptionResult(timestamp=2.0),
        lane_change_observation=observation,
    )
    assert planner.lane_change_state != "EXECUTING"



def test_bridge_completion_preserves_speed_until_advisor_acknowledges():
    """Real planner/bridge handoff must not brake on its completion tick."""
    planner = BasicPlanner(
        prefer_navigation_route=True, cruise_speed_mps=8.0,
        fallback_speed_mps=2.0, smoothing_window=1,
    )
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=5.0, boundary_permission_key="permit1",
    )
    # Start close enough that the normal qualified observation takes over;
    # this does not weaken the ordinary permission gate.
    bridge.set_instruction(replace(
        instruction,
        local_edges=(replace(instruction.local_edges[0],
                             source_road_s_m=25.0),),
    ))
    obs = replace(_gated_observation(2.0),
                  observed_source_road_s_m=20.0)
    first = bridge.plan(route_state(timestamp=2.0, speed=2.0),
                        PerceptionResult(timestamp=2.0),
                        lane_change_observation=obs)
    assert planner.lane_change_state == "EXECUTING"
    assert first.target_speed_mps <= 8.0
    active_edge = bridge.active_change_request
    done = bridge.plan(
        route_state(timestamp=2.01, speed=5.0, x=26.0, y=3.5),
        PerceptionResult(timestamp=2.01),
        lane_change_observation=replace(
            obs, observation_timestamp_s=2.01,
            observed_source_road_s_m=46.0,
            lateral_offset_m=0.0,
        ),
    )
    assert planner.lane_change_state == "IDLE"
    assert done.target_speed_mps > 5.0
    assert not done.emergency_stop
    assert done.waypoints[-1][0] > 20.0
    assert bridge.last_lane_change_gate_reason == "change_completed_progress_feedback_pending"
    assert bridge.pop_completed_change_edge() == {
        "route_epoch": active_edge["route_epoch"],
        "edge_key": active_edge["edge_key"],
    }


def test_infeasible_change_decelerates_without_upstream_emergency_deadlock():
    """An oversized approach speed must not permanently stop outside 25 m gate."""
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=35.0, boundary_permission_key="permit1",
    )
    bridge.set_instruction(instruction)
    first = bridge.plan(
        route_state(timestamp=2.0, speed=12.0),
        PerceptionResult(timestamp=2.0),
    )
    assert not first.emergency_stop
    assert first.target_speed_mps > 0.0
    assert first.target_speed_mps < 12.0
    assert bridge.last_stopping_envelope_infeasible

    second = bridge.plan(
        route_state(timestamp=2.05, speed=4.0),
        PerceptionResult(timestamp=2.05),
    )
    assert not second.emergency_stop
    assert second.target_speed_mps > 0.0


def test_early_change_with_verified_evidence_not_blocked_by_source_stop_envelope():
    """Regression: 6.8 m/s at 20 m had fresh evidence but waited until 5 m."""
    planner = BasicPlanner(prefer_navigation_route=True, cruise_speed_mps=8.0,
                           smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    instruction = _direct_change_instruction(
        distance=20.0, boundary_permission_key="permit1",
    )
    bridge.set_instruction(replace(
        instruction,
        local_edges=(replace(instruction.local_edges[0], source_road_s_m=40.0),),
    ))
    observation = replace(
        _gated_observation(2.0), observed_source_road_s_m=20.0,
    )
    assert bridge._stopping_distance(6.8) > 20.0
    path = bridge.plan(
        route_state(timestamp=2.0, speed=6.8),
        PerceptionResult(timestamp=2.0),
        lane_change_observation=observation,
    )
    assert planner.lane_change_state == "EXECUTING"
    assert bridge.last_lane_change_gate_reason == "planner_accepted_exact_edge"
    assert path.target_speed_mps <= LANE_CHANGE_EXECUTION_MAX_SPEED_MPS
