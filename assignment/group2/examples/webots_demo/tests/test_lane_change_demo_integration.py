"""Optional lane-change forwarding tests for the Webots demo (no GUI needed)."""

from __future__ import annotations

import json
import sys
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest

from group2_autonomy.control import BasicController
from group2_autonomy.core import PerceptionResult, PlannedPath, VehicleState
from group2_autonomy.planning import BasicPlanner
from group2_autonomy.planning.lane_change import TargetLaneObservation

CONTROLLER_DIR = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
TOOLS_DIR = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

from demo_pipeline import run_autonomy_step
from lane_change_map import directed_permission_ranges, permission_record_key
from navigation_advisor import NavigationAdvisor
from navigation_guidance import NavigationInstruction, RouteEdgeInstruction, make_instruction
from navigation_planner_bridge import NavigationPlannerBridge


class DummyAdapter:
    def __init__(self):
        self.frame = object()
        self.state = SimpleNamespace(position=(0.0, 0.0), heading_rad=0.0, speed_mps=0.0)
        self.last_command = None

    def read_frame(self):
        return self.frame

    def read_vehicle_state(self):
        return self.state

    def apply_control(self, command):
        self.last_command = command


class DummyPerception:
    def __init__(self):
        self.result = SimpleNamespace(timestamp=1.0)

    def process(self, frame):
        return self.result


class DummyController:
    def compute(self, _state, _path):
        return "simulator-independent-command"


class LegacyPlanner:
    def __init__(self):
        self.calls = []

    def plan(self, state, perception, goal=None):
        self.calls.append((state, perception, goal))
        return PlannedPath(waypoints=((0.0, 0.0), (10.0, 0.0)), target_speed_mps=5.0, timestamp=1.0)


class ObservationPlanner(LegacyPlanner):
    def __init__(self):
        super().__init__()
        from group2_autonomy.planning.lane_change import LaneChangePlanner
        self.lane_change_planner = LaneChangePlanner()

    def plan(self, state, perception, goal=None, lane_change_observation=None):
        self.calls.append((state, perception, goal, lane_change_observation))
        return PlannedPath(waypoints=((0.0, 0.0), (10.0, 0.0)), target_speed_mps=5.0, timestamp=1.0)


def sample_observation():
    # Fake data is for interface tests ONLY, never sent to a live vehicle.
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


def active_instruction(status="NAVIGATING", distance=40.0):
    return NavigationInstruction(
        status=status,
        local_path_m=((0.0, 0.0), (10.0, 0.0)),
        distance_to_destination_m=distance,
    )


def change_instruction():
    return NavigationInstruction(
        status="NAVIGATING",
        local_path_m=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)),
        route_epoch=1,
        next_maneuver="change_left",
        local_edges=(RouteEdgeInstruction(
            "source_wp", "target_wp", "change_left", 0.0,
            from_lane_id="source", to_lane_id="target",
            crossing_side="left", source_path_index=1,
            route_epoch=1,
            edge_key="1:0:source_wp->target_wp:change_left",
            boundary_permission_key="test_permission",
            permission_range_m=(0.0, 100.0),
            direction="F",
            source_road_s_m=10.0,
        ),),
    )


def city_route_change_request(graph, record, station, *, route_epoch=1):
    ranges = directed_permission_ranges(record, record["direction"])
    assert ranges is not None
    start_range, crossing_range = ranges
    edge = min(
        (edge for edge in graph["edges"]
         if edge.get("from_lane_id") == record["from_lane_id"]
         and edge.get("to_lane_id") == record["to_lane_id"]
         and edge.get("type") == f"change_{record['from_side']}"
         and start_range[0] <= float(graph["waypoints"][edge["from"]]["road_s_m"])
         <= start_range[1]),
        key=lambda edge: abs(float(graph["waypoints"][edge["from"]]["road_s_m"]) - station),
    )
    return {
        "from_lane_id": record["from_lane_id"],
        "to_lane_id": record["to_lane_id"],
        "crossing_side": record["from_side"],
        "type": edge["type"],
        "distance_to_m": 0.0,
        "route_epoch": route_epoch,
        "edge_key": f"{route_epoch}:0:{edge['from']}->{edge['to']}:{edge['type']}",
        "from_waypoint_id": edge["from"],
        "to_waypoint_id": edge["to"],
        "boundary_permission_key": permission_record_key(record),
        "permission_range_m": tuple(record["longitudinal_range_m"]),
        "crossing_range_m": crossing_range,
        "source_road_s_m": float(graph["waypoints"][edge["from"]]["road_s_m"]),
        "direction": record["direction"],
    }


def test_pipeline_legacy_planner_receives_no_optional_keyword():
    adapter = DummyAdapter()
    planner = LegacyPlanner()
    out = run_autonomy_step(adapter, DummyPerception(), planner, DummyController())
    assert len(planner.calls) == 1
    assert adapter.last_command == out[-1]


def test_pipeline_supplied_observation_is_forwarded():
    obs = sample_observation()
    planner = ObservationPlanner()
    run_autonomy_step(
        DummyAdapter(), DummyPerception(), planner, DummyController(),
        lane_change_observation=obs,
    )
    assert planner.calls[0][-1] is obs


def test_pipeline_observation_factory_runs_after_state_and_perception_are_current():
    adapter = DummyAdapter()
    perception = DummyPerception()
    planner = ObservationPlanner()
    captured = []
    observation = sample_observation()

    def factory(state, frame, result):
        captured.append((state, frame, result))
        return observation

    run_autonomy_step(adapter, perception, planner, DummyController(),
                      lane_change_observation_factory=factory)
    assert captured == [(adapter.state, adapter.frame, perception.result)]
    assert planner.calls[0][-1] is observation


def test_navigation_bridge_requires_typed_route_edge_for_observation():
    obs = sample_observation()
    planner = ObservationPlanner()
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    bridge.plan(VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                             yaw_rate_rad_s=0.0, timestamp=1.0),
                SimpleNamespace(timestamp=1.0), lane_change_observation=obs)
    assert planner.calls[0][-1] is obs
    assert planner.calls[0][2].waypoints[0] == (0.0, 0.0)
    assert planner.calls[0][2].waypoints[-1][0] <= 2.1
    assert all(abs(lateral) <= 1e-9 for _, lateral in planner.calls[0][2].waypoints)


def test_navigation_bridge_strips_orphan_observation_without_route_edge():
    planner = ObservationPlanner()
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(active_instruction())
    bridge.plan(object(), SimpleNamespace(timestamp=1.0), lane_change_observation=sample_observation())
    assert planner.calls[0][-1] is None


def test_navigation_bridge_without_observation_supports_legacy_planner():
    planner = LegacyPlanner()
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(active_instruction())
    bridge.plan(object(), SimpleNamespace(timestamp=1.0))
    assert len(planner.calls) == 1


def test_navigation_waiting_prevents_lane_change_and_returns_stop():
    planner = ObservationPlanner()
    bridge = NavigationPlannerBridge(planner)
    path = bridge.plan(object(), SimpleNamespace(timestamp=1.0), lane_change_observation=sample_observation())
    assert path.target_speed_mps == 0.0
    assert path.waypoints == ()
    assert planner.calls == []


def test_navigation_arrival_speed_limit_still_applies():
    planner = ObservationPlanner()
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(active_instruction(status="ARRIVAL_APPROACH", distance=1.0))
    path = bridge.plan(object(), SimpleNamespace(timestamp=1.0), lane_change_observation=sample_observation())
    assert 0.0 < path.target_speed_mps < 5.0
    assert len(planner.calls) == 1


def test_pipeline_through_navigation_bridge_forwards_observation():
    obs = sample_observation()
    underlying = ObservationPlanner()
    bridge = NavigationPlannerBridge(underlying)
    bridge.set_instruction(change_instruction())
    adapter = DummyAdapter()
    run_autonomy_step(
        adapter, DummyPerception(), bridge, DummyController(),
        lane_change_observation=obs,
    )
    assert len(underlying.calls) == 1
    assert underlying.calls[0][-1] is obs
    assert adapter.last_command == "simulator-independent-command"


def test_real_basic_planner_through_bridge_without_observation():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    adapter = DummyAdapter()
    adapter.state = VehicleState(
        speed_mps=5.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = DummyPerception()
    perception.result = PerceptionResult(timestamp=1.0)

    _, _, _, path, command = run_autonomy_step(
        adapter,
        perception,
        bridge,
        BasicController(),
    )

    assert path.waypoints
    assert all(abs(lateral) <= 1e-9 for _, lateral in path.waypoints)
    assert path.target_speed_mps == 0.0
    assert path.timestamp == 1.0
    assert path.emergency_stop
    assert planner.lane_change_state == "IDLE"
    assert adapter.last_command == command


def test_real_basic_planner_through_bridge_executes_with_observation():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    adapter = DummyAdapter()
    adapter.state = VehicleState(
        speed_mps=5.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = DummyPerception()
    perception.result = PerceptionResult(timestamp=1.0)
    observation = sample_observation()

    _, _, _, path, command = run_autonomy_step(
        adapter,
        perception,
        bridge,
        BasicController(),
        lane_change_observation=observation,
    )

    assert planner.lane_change_state == "EXECUTING"
    assert path.waypoints
    assert any(lateral_m > 0.0 for _, lateral_m in path.waypoints)
    assert path.timestamp == 1.0
    assert adapter.last_command == command


def test_executing_change_holds_fixed_world_path_on_evidence_loss_and_recovers():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    controller = BasicController()
    first_state = VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                               yaw_rate_rad_s=0.0, timestamp=1.0)
    first_obs = sample_observation()
    bridge.plan(first_state, PerceptionResult(timestamp=1.0),
                lane_change_observation=first_obs)
    frozen_world_path = planner._lane_change_world_path
    assert planner.lane_change_state == "EXECUTING"
    assert frozen_world_path is not None

    loss_state = VehicleState(speed_mps=5.0, position=(5.0, 0.0), heading_rad=0.0,
                              yaw_rate_rad_s=0.0, timestamp=2.0)
    held = bridge.plan(loss_state, PerceptionResult(timestamp=2.0))
    held_command = controller.compute(loss_state, held)
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen_world_path
    assert held.emergency_stop and held.target_speed_mps == 0.0
    assert held_command.throttle == 0.0 and held_command.brake == 1.0
    assert held_command.steering > 0.0

    # Recovery needs three consecutive fresh same-identity samples. Each new
    # camera frame advances the visual frame id; the first two still brake.
    recovered_state = VehicleState(speed_mps=4.0, position=(6.0, 0.0), heading_rad=0.0,
                                   yaw_rate_rad_s=0.0, timestamp=3.0)
    recovered_obs = replace(first_obs, observation_timestamp_s=3.0,
                            observed_source_road_s_m=12.0, visual_frame_id=10)
    for index in range(2):
        still_held = bridge.plan(
            replace(recovered_state, timestamp=3.0 + 0.05 * index),
            PerceptionResult(timestamp=3.0 + 0.05 * index),
            lane_change_observation=replace(
                recovered_obs, visual_frame_id=10 + index,
                observation_timestamp_s=3.0 + 0.05 * index,
            ),
        )
        assert planner.lane_change_state == "EXECUTING"
        assert planner._lane_change_world_path == frozen_world_path
        assert still_held.emergency_stop
        assert planner.lane_change_phase == "HOLD"
        assert planner.lane_change_recovery_count == index + 1

    resumed_state = replace(recovered_state, timestamp=3.10)
    resumed = bridge.plan(
        resumed_state,
        PerceptionResult(timestamp=3.10),
        lane_change_observation=replace(
            recovered_obs, visual_frame_id=12, observation_timestamp_s=3.10,
        ),
    )
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen_world_path
    assert planner.lane_change_phase == "ACTIVE"
    assert planner.lane_change_hold_elapsed_s is None
    assert not resumed.emergency_stop
    assert any(left > 0.0 for _, left in resumed.waypoints)

    expired_state = VehicleState(speed_mps=4.0, position=(10.0, 0.0), heading_rad=0.0,
                                 yaw_rate_rad_s=0.0, timestamp=4.0)
    expired_observation = replace(recovered_obs, observation_timestamp_s=3.80,
                                  observed_source_road_s_m=16.0, visual_frame_id=20)
    expired = bridge.plan(expired_state, PerceptionResult(timestamp=4.0),
                          lane_change_observation=expired_observation)
    expired_command = controller.compute(expired_state, expired)
    assert bridge.last_lane_change_gate["reason"] == "observation_stale"
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen_world_path
    assert expired.emergency_stop and expired.target_speed_mps == 0.0
    assert expired_command.throttle == 0.0 and expired_command.brake == 1.0


def test_route_replacement_does_not_reauthorize_old_active_change():
    """A fresh observation for the frozen edge cannot revive it after rerouting."""
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    initial = VehicleState(speed_mps=0.0, position=(0.0, 0.0), heading_rad=0.0,
                           yaw_rate_rad_s=0.0, timestamp=1.0)
    first_observation = replace(sample_observation(), observation_timestamp_s=1.0)
    bridge.plan(initial, PerceptionResult(timestamp=1.0),
                lane_change_observation=first_observation)
    frozen_path = planner._lane_change_world_path
    assert planner.lane_change_state == "EXECUTING"

    replacement = NavigationInstruction(
        status="NAVIGATING", route_epoch=2,
        local_path_m=((0.0, 0.0), (30.0, 0.0)),
    )
    bridge.set_instruction(replacement)
    old_request_observation = replace(
        first_observation, observation_timestamp_s=2.0,
        observed_source_road_s_m=11.0,
    )
    state = VehicleState(speed_mps=2.0, position=(1.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=2.0)
    held = bridge.plan(state, PerceptionResult(timestamp=2.0),
                       lane_change_observation=old_request_observation)

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen_path
    assert held.emergency_stop and held.target_speed_mps == 0.0
    assert bridge.last_lane_change_gate_reason == "navigation_route_replaced_during_change_hold_fixed_path"


def test_cancel_then_replan_keeps_old_change_revoked_and_completion_is_held():
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    first_observation = replace(sample_observation(), observation_timestamp_s=1.0)
    start = VehicleState(speed_mps=0.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)
    bridge.plan(start, PerceptionResult(timestamp=1.0),
                lane_change_observation=first_observation)
    frozen_path = planner._lane_change_world_path

    bridge.set_instruction(NavigationInstruction(status="STOP_REQUESTED", route_epoch=1))
    cancel_state = VehicleState(speed_mps=2.0, position=(1.0, 0.0), heading_rad=0.0,
                                yaw_rate_rad_s=0.0, timestamp=2.0)
    cancelled = bridge.plan(
        cancel_state, PerceptionResult(timestamp=2.0),
        lane_change_observation=replace(first_observation, observation_timestamp_s=2.0),
    )
    assert cancelled.emergency_stop and planner._lane_change_world_path == frozen_path

    bridge.set_instruction(NavigationInstruction(
        status="NAVIGATING", route_epoch=2, local_path_m=((0.0, 0.0), (30.0, 0.0)),
    ))
    # Simulate the planner's exact completion condition on the cancellation
    # cycle. The bridge must discard its cruise fallback and old completion.
    complete_state = VehicleState(speed_mps=0.0, position=(25.0, 3.5), heading_rad=0.0,
                                  yaw_rate_rad_s=0.0, timestamp=3.0)
    planner._lane_change_is_complete = lambda _state: True
    completing = bridge.plan(
        complete_state, PerceptionResult(timestamp=3.0),
        lane_change_observation=replace(first_observation, observation_timestamp_s=3.0),
    )
    # The completion cycle keeps the planner's own path and only caps its
    # speed: the manoeuvre ended inside the target lane, so it is not an
    # emergency. A following edge still cannot be acted on in this cycle
    # because the authorization was cleared and the feedback is deferred.
    assert not completing.emergency_stop
    assert completing.target_speed_mps <= bridge.navigation_max_speed_mps
    assert planner.lane_change_state == "IDLE"
    completed = bridge.pop_completed_change_edge()
    assert completed == {"route_epoch": 1, "edge_key": "1:0:source_wp->target_wp:change_left"}
    assert bridge.pop_completed_change_edge() is None


def test_completion_cycle_holds_then_accepts_a_distinct_consecutive_edge():
    edge1 = RouteEdgeInstruction(
        "p0", "p1", "change_left", 0.0, from_lane_id="A:F0", to_lane_id="A:F1",
        crossing_side="left", source_path_index=1, route_epoch=1,
        edge_key="route1:0:p0->p1", boundary_permission_key="permit1",
        permission_range_m=(0.0, 100.0), direction="F", source_road_s_m=20.0,
    )
    edge2 = RouteEdgeInstruction(
        "p2", "p3", "change_left", 50.24, from_lane_id="A:F1", to_lane_id="A:F2",
        crossing_side="left", source_path_index=3, route_epoch=1,
        edge_key="route1:2:p2->p3", boundary_permission_key="permit2",
        permission_range_m=(0.0, 100.0), direction="F", source_road_s_m=50.0,
    )
    instruction = NavigationInstruction(
        status="NAVIGATING", route_epoch=1,
        local_path_m=((0.0, 0.0), (0.0, 0.0), (25.0, 3.5), (50.0, 3.5), (50.0, 7.0)),
        local_edges=(
            edge1,
            RouteEdgeInstruction("p1", "p2", "follow", 25.24, from_lane_id="A:F1",
                                 to_lane_id="A:F1", source_path_index=2, route_epoch=1,
                                 edge_key="route1:1:p1->p2", direction="F"),
            edge2,
        ),
    )
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(instruction)
    first = replace(sample_observation(), edge_key=edge1.edge_key,
                    from_waypoint_id="p0", to_waypoint_id="p1",
                    from_lane_id="A:F0", to_lane_id="A:F1",
                    boundary_permission_key="permit1", observed_source_road_s_m=20.0)
    start = VehicleState(speed_mps=0.0, position=(0.0, 0.0), heading_rad=0.0,
                         yaw_rate_rad_s=0.0, timestamp=1.0)
    bridge.plan(start, PerceptionResult(timestamp=1.0), lane_change_observation=first)
    assert planner._active_lane_change_identity == (1, edge1.edge_key)

    completed_state = VehicleState(speed_mps=1.0, position=(24.0, 3.5), heading_rad=0.0,
                                   yaw_rate_rad_s=0.0, timestamp=2.0)
    completing_obs = replace(first, observation_timestamp_s=2.0,
                             observed_source_road_s_m=44.0, lateral_offset_m=0.5)
    completion_path = bridge.plan(completed_state, PerceptionResult(timestamp=2.0),
                                  lane_change_observation=completing_obs)
    assert planner.lane_change_state == "IDLE"
    # A normal completion keeps the planner's lane-following path with a capped
    # speed instead of a one-cycle emergency stop (issue #29 round 2).
    assert not completion_path.emergency_stop
    assert completion_path.target_speed_mps <= bridge.navigation_max_speed_mps
    assert bridge.pop_completed_change_edge() == {
        "route_epoch": 1, "edge_key": edge1.edge_key,
    }

    second_instruction = NavigationInstruction(
        status="NAVIGATING", route_epoch=1,
        local_path_m=((0.0, 0.0), (1.0, 0.0), (1.0, 3.5)),
        local_edges=(replace(edge2, source_path_index=1, distance_to_m=1.0),),
    )
    bridge.set_instruction(second_instruction)
    second = replace(first, edge_key=edge2.edge_key,
                     from_waypoint_id="p2", to_waypoint_id="p3",
                     from_lane_id="A:F1", to_lane_id="A:F2",
                     boundary_permission_key="permit2", observed_source_road_s_m=50.0,
                     observation_timestamp_s=3.0)
    next_state = VehicleState(speed_mps=0.0, position=(24.0, 3.5), heading_rad=0.0,
                              yaw_rate_rad_s=0.0, timestamp=3.0)
    bridge.plan(next_state, PerceptionResult(timestamp=3.0), lane_change_observation=second)
    assert planner.lane_change_state == "EXECUTING"
    assert planner._active_lane_change_identity == (1, edge2.edge_key)


def test_advisor_feedback_advances_to_second_change_without_skipping_its_waiting_edge():
    class PublicationSink:
        def publish_pose(self, *_args):
            pass

        def publish_status(self, *_args, **_kwargs):
            pass

        def publish_route(self, *_args):
            pass

    waypoints = []

    def add_waypoint(waypoint_id, x, y, lane_id):
        waypoints.append({
            "id": waypoint_id, "x": float(x), "y": float(y),
            "heading_rad": 0.0, "road_id": "R", "direction": "F",
            "lane_id": lane_id, "road_s_m": float(x),
        })

    for x in (*range(0, 34, 3), 35):
        add_waypoint(f"A{x}", x, 0.0, "R:F0")
    add_waypoint("B35", 35.0, 3.5, "R:F1")
    for x in range(38, 84, 3):
        add_waypoint(f"B{x}", x, 3.5, "R:F1")
    add_waypoint("B84", 84.0, 3.5, "R:F1")
    add_waypoint("C84", 84.0, 7.0, "R:F2")
    for x in range(87, 121, 3):
        add_waypoint(f"C{x}", x, 7.0, "R:F2")

    edges = []
    for source, target in pairwise(waypoints):
        if source["id"] in ("A35", "B84"):
            edge_type, side = "change_left", "left"
        else:
            edge_type, side = "follow", None
        edge = {
            "from": source["id"], "to": target["id"], "type": edge_type,
            "from_lane_id": source["lane_id"], "to_lane_id": target["lane_id"],
        }
        if side:
            edge["crossing_side"] = side
        edges.append(edge)

    graph = {
        "waypoints": {point["id"]: point for point in waypoints},
        "lane_boundaries": [
            {"id": "permit-01", "road_id": "R", "direction": "F",
             "from_lane_id": "R:F0", "to_lane_id": "R:F1", "from_side": "left",
             "longitudinal_range_m": [0.0, 110.0],
             "marking_type": "dashed_white", "crossing_permission": "allowed"},
            {"id": "permit-12", "road_id": "R", "direction": "F",
             "from_lane_id": "R:F1", "to_lane_id": "R:F2", "from_side": "left",
             "longitudinal_range_m": [0.0, 110.0],
             "marking_type": "dashed_white", "crossing_permission": "allowed"},
        ],
        "edges": edges,
    }
    route = {"route_epoch": 1, "destination_id": "two-change-model",
             "arrival_tolerance_m": 0.85, "waypoints": waypoints, "edges": edges}
    advisor = NavigationAdvisor.__new__(NavigationAdvisor)
    advisor.graph = graph
    advisor.route = route
    advisor.route_index = 0
    advisor.route_epoch = 1
    advisor.completed_edge_keys = set()
    advisor.status = "NAVIGATING"
    advisor.bridge = PublicationSink()
    advisor._get_request = lambda: None
    advisor._bind_route_edge_identities(route)
    first_edge = next(edge for edge in route["edges"] if edge["from"] == "A35")
    second_edge = next(edge for edge in route["edges"] if edge["from"] == "B84")

    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    first_start = VehicleState(speed_mps=0.0, position=(30.5, 0.0), heading_rad=0.0,
                               yaw_rate_rad_s=0.0, timestamp=1.0)
    first_instruction = advisor.update(first_start)
    assert any(edge.edge_key == first_edge["edge_key"] for edge in first_instruction.local_edges)
    bridge.set_instruction(first_instruction)
    first_observation = replace(
        sample_observation(),
        edge_key=first_edge["edge_key"], from_waypoint_id=first_edge["from"],
        to_waypoint_id=first_edge["to"], from_lane_id="R:F0", to_lane_id="R:F1",
        boundary_permission_key=first_edge["boundary_permission_key"],
        observed_source_road_s_m=30.5,
    )
    first_path = bridge.plan(first_start, PerceptionResult(timestamp=1.0),
                             lane_change_observation=first_observation)
    assert first_path.waypoints
    assert planner._active_lane_change_identity == (1, first_edge["edge_key"])

    middle = VehicleState(speed_mps=1.0, position=(45.0, 1.75), heading_rad=0.0,
                          yaw_rate_rad_s=0.0, timestamp=2.0)
    active_request = bridge.active_change_request
    active_instruction = advisor.update(middle, active_change_edge=active_request)
    assert active_instruction.status in ("NAVIGATING", "ARRIVAL_APPROACH")
    assert not any(edge.edge_key == second_edge["edge_key"]
                   and edge.distance_to_m <= 5.0 for edge in active_instruction.local_edges)
    bridge.set_instruction(active_instruction)
    active_observation = replace(
        first_observation, observation_timestamp_s=2.0,
        observed_source_road_s_m=45.0,
    )
    bridge.plan(middle, PerceptionResult(timestamp=2.0),
                lane_change_observation=active_observation)
    assert planner.lane_change_state == "EXECUTING"

    first_endpoint = VehicleState(speed_mps=0.0, position=(55.5, 3.5), heading_rad=0.0,
                                  yaw_rate_rad_s=0.0, timestamp=3.0)
    bridge.set_instruction(advisor.update(
        first_endpoint, active_change_edge=bridge.active_change_request,
    ))
    bridge.plan(
        first_endpoint, PerceptionResult(timestamp=3.0),
        lane_change_observation=replace(
            first_observation, observation_timestamp_s=3.0,
            observed_source_road_s_m=55.5, lateral_offset_m=0.3,
        ),
    )
    feedback = bridge.pop_completed_change_edge()
    assert feedback == {"route_epoch": 1, "edge_key": first_edge["edge_key"]}
    assert first_endpoint.position[0] < float(graph["waypoints"][second_edge["from"]]["x"])

    progressed = advisor.update(first_endpoint, completed_change_edge=feedback)
    assert first_edge["edge_key"] in advisor.completed_edge_keys
    assert any(edge.edge_key == second_edge["edge_key"] for edge in progressed.local_edges)
    assert not any(edge.edge_key == first_edge["edge_key"] for edge in progressed.local_edges)

    second_wait = VehicleState(speed_mps=0.0, position=(79.5, 3.5), heading_rad=0.0,
                               yaw_rate_rad_s=0.0, timestamp=4.0)
    second_instruction = advisor.update(second_wait)
    second_local = next(edge for edge in second_instruction.local_edges
                        if edge.edge_key == second_edge["edge_key"])
    assert second_local.distance_to_m <= 5.0
    bridge.set_instruction(second_instruction)
    second_observation = replace(
        sample_observation(), edge_key=second_edge["edge_key"],
        from_waypoint_id=second_edge["from"], to_waypoint_id=second_edge["to"],
        from_lane_id="R:F1", to_lane_id="R:F2",
        boundary_permission_key=second_edge["boundary_permission_key"],
        observed_source_road_s_m=79.5, observation_timestamp_s=4.0,
    )
    bridge.plan(second_wait, PerceptionResult(timestamp=4.0),
                lane_change_observation=second_observation)
    assert planner._active_lane_change_identity == (1, second_edge["edge_key"])


def test_real_city_map_and_complete_truth_observation_authorize_exact_route_edge():
    from lane_change_observation import (
        ActorSnapshot,
        TargetLaneObservationBuilder,
        TruthActor,
    )

    root = Path(__file__).resolve().parents[3]
    graph = json.loads((root / "examples/webots_demo/waypoints/group2_city_demo_waypoints.json")
                       .read_text(encoding="utf-8"))
    lane_map = graph["lane_change_map"]
    edge = next(record for record in graph["lane_boundaries"]
                if record["road_id"] == "G_V_C_2_3"
                and record["direction"] == "F"
                and record["from_side"] == "left")
    station = sum(edge["longitudinal_range_m"]) / 2.0
    request = city_route_change_request(graph, edge, station, route_epoch=1)
    station = request["source_road_s_m"]

    def point_on_lane(lane_id):
        lane = graph["lanes"][lane_id]
        nodes = [graph["waypoints"][node_id] for node_id in lane["waypoint_ids"]]
        for first, second in pairwise(nodes):
            s0, s1 = float(first["road_s_m"]), float(second["road_s_m"])
            if min(s0, s1) <= station <= max(s0, s1):
                fraction = (station - s0) / (s1 - s0)
                point = tuple(float(first[key]) + fraction *
                              (float(second[key]) - float(first[key]))
                              for key in ("x", "y"))
                return point, first
        raise AssertionError(f"No lane segment covers road station {station}")

    position, nearest_node = point_on_lane(edge["from_lane_id"])
    state = VehicleState(
        speed_mps=5.0,
        position=position,
        heading_rad=float(nearest_node["heading_rad"]),
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    actor_ids = tuple(lane_map["actor_defs"])
    actors = tuple(TruthActor(actor_id, 100000.0 + index * 10.0, 100000.0,
                              0.0, 0.0, 0.0)
                   for index, actor_id in enumerate(actor_ids))
    snapshot = ActorSnapshot(
        source="webots_supervisor_world_truth",
        timestamp_s=1.0,
        sequence=1,
        actors=actors,
        actor_ids=actor_ids,
        expected_actor_ids=actor_ids,
        coverage_valid=True,
    )
    built = TargetLaneObservationBuilder(
        graph, map_valid=True, expected_actor_ids=actor_ids
    ).build(request, state, now_s=1.0, actor_snapshot=snapshot)
    assert built.denial_reason is None

    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    route_graph_edge = next(item for item in graph["edges"]
                            if item.get("from") == request["from_waypoint_id"]
                            and item.get("to") == request["to_waypoint_id"]
                            and item.get("type") == request["type"])
    route_edge = dict(
        route_graph_edge,
        route_epoch=1,
        edge_key=request["edge_key"],
        boundary_permission_key=request["boundary_permission_key"],
        permission_range_m=request["permission_range_m"],
        crossing_range_m=request["crossing_range_m"],
        source_road_s_m=request["source_road_s_m"],
        direction=request["direction"],
    )
    route = {
        "route_epoch": 1,
        "destination_id": "EXIT_INTEGRATION_TEST",
        "arrival_tolerance_m": 0.85,
        "waypoints": [graph["waypoints"][request["from_waypoint_id"]],
                      graph["waypoints"][request["to_waypoint_id"]]],
        "edges": [route_edge],
    }
    instruction, _ = make_instruction(route, state)
    assert instruction.local_edges[0].edge_key == request["edge_key"]
    assert instruction.local_edges[0].crossing_range_m == request["crossing_range_m"]
    bridge.set_instruction(instruction)
    path = bridge.plan(state, PerceptionResult(timestamp=1.0),
                       lane_change_observation=built.observation)

    assert planner.lane_change_state == "EXECUTING"
    assert path.waypoints
    assert any(lateral_m > 0.0 for _, lateral_m in path.waypoints)


# ------------------------------------------------------------
# Additional integration tests: observation factory and safety
# ------------------------------------------------------------


def test_pipeline_factory_none_uses_legacy_planner():
    """A factory returning None preserves legacy planner compatibility."""
    planner = LegacyPlanner()
    factory_calls = []

    def observation_factory(state, frame, perception_result):
        factory_calls.append((state, frame, perception_result))

    run_autonomy_step(
        DummyAdapter(),
        DummyPerception(),
        planner,
        DummyController(),
        lane_change_observation_factory=observation_factory,
    )

    assert len(factory_calls) == 1
    assert len(planner.calls) == 1


def test_pipeline_rejects_conflicting_observation_sources():
    """Direct observations and factories cannot be supplied together."""
    planner = ObservationPlanner()

    with pytest.raises(
        ValueError,
        match="provide either a lane-change observation or a factory",
    ):
        run_autonomy_step(
            DummyAdapter(),
            DummyPerception(),
            planner,
            DummyController(),
            lane_change_observation=sample_observation(),
            lane_change_observation_factory=(
                lambda state, frame, perception_result: sample_observation()
            ),
        )

    assert planner.calls == []


def test_pipeline_factory_none_does_not_forward_observation():
    """A factory returning None must not create an observation."""
    planner = ObservationPlanner()
    factory_calls = []

    def observation_factory(state, frame, perception_result):
        factory_calls.append((state, frame, perception_result))

    run_autonomy_step(
        DummyAdapter(),
        DummyPerception(),
        planner,
        DummyController(),
        lane_change_observation_factory=observation_factory,
    )

    assert len(factory_calls) == 1
    assert len(planner.calls) == 1
    assert planner.calls[0][-1] is None


def test_navigation_waiting_blocks_factory_observation():
    """Navigation waiting must prevent lane-change planning."""
    planner = ObservationPlanner()
    bridge = NavigationPlannerBridge(planner)
    adapter = DummyAdapter()
    factory_calls = []

    def observation_factory(state, frame, perception_result):
        factory_calls.append((state, frame, perception_result))
        return sample_observation()

    _, _, _, path, command = run_autonomy_step(
        adapter,
        DummyPerception(),
        bridge,
        DummyController(),
        lane_change_observation_factory=observation_factory,
    )

    assert len(factory_calls) == 1
    assert path.target_speed_mps == 0.0
    assert path.waypoints == ()
    assert planner.calls == []
    assert adapter.last_command == command


@pytest.mark.parametrize(("field", "value"), [
    ("route_epoch", 2),
    ("edge_key", "2:0:other->edge:change_left"),
    ("from_lane_id", "other_source"),
    ("to_lane_id", "other_target"),
    ("boundary_permission_key", "other_permission"),
])
def test_active_change_identity_replacement_holds_the_frozen_path(field, value):
    planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
    bridge = NavigationPlannerBridge(planner)
    bridge.set_instruction(change_instruction())
    first_state = VehicleState(speed_mps=5.0, position=(0.0, 0.0), heading_rad=0.0,
                               yaw_rate_rad_s=0.0, timestamp=1.0)
    first_observation = sample_observation()
    bridge.plan(first_state, PerceptionResult(timestamp=1.0),
                lane_change_observation=first_observation)
    frozen = planner._lane_change_world_path
    identity = planner._active_lane_change_identity
    assert planner.lane_change_state == "EXECUTING"

    replaced = replace(
        first_observation,
        observation_timestamp_s=2.0,
        observed_source_road_s_m=12.0,
        visual_frame_id=2,
        **{field: value},
    )
    loss_state = VehicleState(speed_mps=5.0, position=(5.0, 0.0), heading_rad=0.0,
                              yaw_rate_rad_s=0.0, timestamp=2.0)
    path = bridge.plan(loss_state, PerceptionResult(timestamp=2.0),
                       lane_change_observation=replaced)

    assert bridge.last_lane_change_gate_reason == "observation_request_identity_mismatch"
    assert planner.lane_change_state == "EXECUTING"
    assert planner.lane_change_phase == "HOLD"
    assert planner._lane_change_world_path == frozen
    assert planner._active_lane_change_identity == identity
    assert path.emergency_stop and path.target_speed_mps == 0.0
