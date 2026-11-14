"""Follow-up navigation review regression tests (no Webots GUI required)."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

CONTROLLER_DIR = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import navigation_advisor
from navigation_advisor import NavigationAdvisor
from navigation_guidance import make_instruction
from navigation_route_planner import create_route, read_goal_command


class FakeBridge:
    def __init__(self, requests=()):
        self.requests = list(requests)
        self.routes = []
        self.statuses = []

    def poll(self):
        requests, self.requests = self.requests, []
        return requests

    def publish_pose(self, *_args):
        pass

    def publish_route(self, route):
        self.routes.append(route)

    def publish_status(self, status, **details):
        self.statuses.append((status, details))


def state(x=0.0, y=0.0, speed=0.0):
    return SimpleNamespace(
        position=(x, y), heading_rad=0.0, speed_mps=speed, timestamp=0.0
    )


def advisor_with_requests(requests=()):
    advisor = NavigationAdvisor.__new__(NavigationAdvisor)
    advisor.graph = {}
    advisor.catalog = {}
    advisor.bridge = FakeBridge(requests)
    advisor.route = None
    advisor.route_index = 0
    advisor.status = "WAITING_FOR_DESTINATION"
    advisor.request_seen = None
    advisor.route_epoch = 0
    advisor.completed_edge_keys = set()
    return advisor


def single_node_route(tolerance=0.85):
    return {
        "destination_id": "PARKING_TEST",
        "arrival_tolerance_m": tolerance,
        "waypoints": [{"id": "one", "x": 0.0, "y": 0.0, "heading_rad": 0.0}],
        "edges": [],
    }


def test_non_object_json_file_is_type_error(tmp_path):
    file = tmp_path / "navigation_request.json"
    file.write_text("[]", encoding="utf-8")
    with pytest.raises(TypeError, match="must contain an object"):
        read_goal_command(file)


def test_ui_stop_wins_with_non_object_file_request(tmp_path, monkeypatch):
    file = tmp_path / "navigation_request.json"
    file.write_text("[]", encoding="utf-8")
    monkeypatch.setattr(navigation_advisor, "REQUEST_PATH", file)
    advisor = advisor_with_requests([{"action": "stop"}])
    advisor.route = single_node_route()
    advisor.status = "NAVIGATING"

    first = advisor.update(state())
    second = advisor.update(state())  # file remains invalid after UI STOP
    assert first.status == "STOP_REQUESTED"
    assert second.status == "STOP_REQUESTED"
    assert advisor.route is None
    assert advisor.bridge.routes[-1] is None


def test_invalid_non_object_file_request_is_ignored_without_ui(tmp_path, monkeypatch):
    file = tmp_path / "navigation_request.json"
    file.write_text("null", encoding="utf-8")
    monkeypatch.setattr(navigation_advisor, "REQUEST_PATH", file)
    advisor = advisor_with_requests()
    assert advisor._get_request() is None


def test_single_waypoint_stationary_inside_tolerance_is_arrived():
    instruction, index = make_instruction(single_node_route(0.85), state(0.2, 0.0))
    assert instruction.status == "ARRIVED"
    assert instruction.distance_to_destination_m == pytest.approx(0.2)
    assert index == 0


def test_single_waypoint_snap_beyond_arrival_tolerance_is_not_arrived():
    instruction, index = make_instruction(single_node_route(0.85), state(2.0, 0.0))
    assert instruction.status == "ARRIVAL_APPROACH"
    assert instruction.distance_to_destination_m == pytest.approx(2.0)
    assert instruction.local_path_m == ((0.0, 0.0), (-2.0, 0.0))
    assert instruction.destination_stop_required
    assert index == 0


def test_single_waypoint_inside_tolerance_while_moving_not_arrived():
    instruction, _ = make_instruction(single_node_route(), state(0.0, 0.0, speed=2.0))
    assert instruction.status == "ARRIVAL_APPROACH"


def test_single_waypoint_far_from_route_is_off_route():
    instruction, _ = make_instruction(single_node_route(), state(6.0, 0.0))
    assert instruction.status == "OFF_ROUTE"


def test_advisor_handles_single_waypoint_navigate_without_exception():
    advisor = advisor_with_requests([{"action": "navigate", "destination_id": "PARKING_TEST"}])
    with (
        patch.object(navigation_advisor, "read_goal_command", return_value=None),
        patch.object(navigation_advisor, "create_route", return_value=single_node_route()),
        patch.object(NavigationAdvisor, "_save_route_for_diagnostics"),
    ):
        result = advisor.update(state(2.0, 0.0))
    assert result.status == "ARRIVAL_APPROACH"
    assert advisor.route is not None


def test_advisor_fails_safely_on_corrupted_empty_route():
    advisor = advisor_with_requests([{"action": "navigate", "destination_id": "PARKING_TEST"}])
    route = {**single_node_route(), "waypoints": []}
    with (
        patch.object(navigation_advisor, "read_goal_command", return_value=None),
        patch.object(navigation_advisor, "create_route", return_value=route),
        patch.object(NavigationAdvisor, "_save_route_for_diagnostics"),
    ):
        result = advisor.update(state(2.0, 0.0))
    assert result.status == "ERROR"
    assert advisor.route is None
    assert advisor.bridge.statuses[-1][0] == "ERROR"


def test_advisor_passes_ordered_multi_edge_request_to_shared_route_planner(monkeypatch):
    required_edges = [
        {"from_waypoint_id": "source-a", "to_waypoint_id": "target-a"},
        {"from_waypoint_id": "source-b", "to_waypoint_id": "target-b"},
    ]
    advisor = advisor_with_requests([{
        "action": "navigate",
        "destination_id": "ISSUE22_GOAL",
        "goal_waypoint_id": "goal",
        "required_lane_change_edges": required_edges,
        "scenario_run_id": "run-a",
    }])
    monkeypatch.setenv("LANE_CHANGE_TEST_MODE", "1")
    with (
        patch.object(navigation_advisor, "read_goal_command", return_value=None),
        patch.object(navigation_advisor, "create_required_edges_route",
                     return_value=single_node_route()) as route_builder,
        patch.object(NavigationAdvisor, "_save_route_for_diagnostics"),
    ):
        result = advisor.update(state(2.0, 0.0))
    assert result.status == "ARRIVAL_APPROACH"
    assert route_builder.call_args.args[2] == required_edges
    assert advisor.route["scenario_run_id"] == "run-a"


def single_node_astar_route(start_x=0.0, start_y=0.0):
    """Exercise the actual route planner's start_id == goal_id path."""
    wp = {
        "id": "one", "x": 0.0, "y": 0.0, "heading_rad": 0.0,
        "speed_mps": 5.0, "road_id": "road", "lane_id": "lane",
    }
    graph = {
        "traffic_side": "left",
        "waypoints": {"one": wp},
        "edges": [],
        "roads": {"road": {"number_of_forward_lanes": 1, "number_of_lanes": 2}},
        "lanes": {
            "lane": {
                "road_id": "road", "direction": "F", "lane_index": 0,
                "waypoint_ids": ["one"],
            }
        },
    }
    catalog = {
        "exits": [{"id": "EXIT_ONE", "waypoint_id": "one", "status": "available"}],
        "parking_spaces": [],
    }
    return create_route(graph, catalog, (start_x, start_y, 0.0), "EXIT_ONE")


def test_astar_single_node_at_goal_arrives():
    route = single_node_astar_route()
    assert len(route["waypoints"]) == 1
    result, _ = make_instruction(route, state())
    assert result.status == "ARRIVED"


def test_astar_single_node_snap_from_two_meters_does_not_arrive():
    route = single_node_astar_route(0.0, 2.0)
    assert len(route["waypoints"]) == 1
    result, _ = make_instruction(route, state(0.0, 2.0))
    assert result.status == "ARRIVAL_APPROACH"
    assert result.distance_to_destination_m == pytest.approx(2.0)
