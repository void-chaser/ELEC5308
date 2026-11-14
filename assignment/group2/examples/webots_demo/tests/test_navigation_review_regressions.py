"""Regression checks for navigation Review P1/P2 issues (no Webots GUI)."""

from __future__ import annotations

import importlib
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

CONTROLLER_DIR = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

from navigation_advisor import NavigationAdvisor
from navigation_guidance import make_instruction
from navigation_route_planner import create_route


def sample_graph():
    return {
        "traffic_side": "left",
        "roads": {
            "road": {
                "number_of_forward_lanes": 1,
                "number_of_lanes": 2,
            }
        },
        "lanes": {
            "lane": {
                "road_id": "road",
                "direction": "F",
                "lane_index": 0,
                "waypoint_ids": ["a", "b"],
            }
        },
        "waypoints": {
            "a": {
                "id": "a", "x": 0.0, "y": 0.0,
                "heading_rad": 0.0, "speed_mps": 5.0,
                "road_id": "road", "lane_id": "lane",
            },
            "b": {
                "id": "b", "x": 20.0, "y": 0.0,
                "heading_rad": 0.0, "speed_mps": 5.0,
                "road_id": "road", "lane_id": "lane",
            },
        },
        "edges": [
            {"from": "a", "to": "b", "type": "follow", "speed_mps": 5.0}
        ],
    }


def sample_catalog():
    return {
        "exits": [
            {"id": "EXIT_TEST", "status": "available", "waypoint_id": "b"}
        ],
        "parking_spaces": [],
    }


@pytest.mark.parametrize("offset", [0.0, 4.9])
def test_accepted_start_does_not_immediately_go_off_route(offset):
    graph = sample_graph()
    route = create_route(graph, sample_catalog(), (0.0, offset, 0.0), "EXIT_TEST")
    state = SimpleNamespace(
        position=(0.0, offset), heading_rad=0.0, speed_mps=0.0
    )
    instruction, index = make_instruction(route, state)
    assert instruction.status in ("NAVIGATING", "ARRIVAL_APPROACH")
    assert index == 0


@pytest.mark.parametrize("offset", [5.1, 8.0, 11.9])
def test_rejects_start_outside_off_route_tolerance(offset):
    with pytest.raises(ValueError, match="No compatible road waypoint"):
        create_route(
            sample_graph(), sample_catalog(), (0.0, offset, 0.0), "EXIT_TEST"
        )


def test_navigation_detects_later_deviation_over_five_meters():
    route = create_route(sample_graph(), sample_catalog(), (0.0, 0.0, 0.0), "EXIT_TEST")
    state = SimpleNamespace(position=(2.0, 7.0), heading_rad=0.0, speed_mps=1.0)
    instruction, _ = make_instruction(route, state)
    assert instruction.status == "OFF_ROUTE"


class FakeBridge:
    def __init__(self, ui_requests=None):
        self.ui_requests = ui_requests or []
        self.routes = []
        self.statuses = []

    def poll(self):
        values, self.ui_requests = self.ui_requests, []
        return values

    def publish_pose(self, *_args):
        return None

    def publish_route(self, route):
        self.routes.append(route)

    def publish_status(self, status, **kwargs):
        self.statuses.append((status, kwargs))


def advisor_without_webots(ui_requests):
    advisor = NavigationAdvisor.__new__(NavigationAdvisor)
    advisor.graph = sample_graph()
    advisor.catalog = sample_catalog()
    advisor.bridge = FakeBridge(ui_requests)
    advisor.route = None
    advisor.route_index = 0
    advisor.status = "WAITING_FOR_DESTINATION"
    advisor.request_seen = None
    advisor.route_epoch = 0
    advisor.completed_edge_keys = set()
    return advisor


def test_robot_window_stop_consumes_older_file_go():
    advisor = advisor_without_webots([{"action": "stop"}])
    old_request = {
        "request_id": "old-go",
        "action": "navigate",
        "destination_id": "EXIT_TEST",
    }
    state = SimpleNamespace(
        position=(0.0, 0.0), heading_rad=0.0,
        speed_mps=0.0, timestamp=0.0,
    )
    with patch("navigation_advisor.read_goal_command", return_value=old_request):
        first = advisor.update(state)
        second = advisor.update(state)
    assert first.status == "STOP_REQUESTED"
    assert second.status == "STOP_REQUESTED"
    assert advisor.route is None


def test_robot_window_stop_wins_within_same_batch():
    advisor = advisor_without_webots(
        [{"action": "stop"}, {"action": "navigate", "destination_id": "EXIT_TEST"}]
    )
    with patch("navigation_advisor.read_goal_command", return_value=None):
        request = advisor._get_request()
    assert request["action"] == "stop"


def test_new_file_go_after_ui_stop_is_allowed():
    advisor = advisor_without_webots([{"action": "stop"}])
    old = {"request_id": "old-go", "action": "navigate", "destination_id": "EXIT_TEST"}
    fresh = {"request_id": "fresh-go", "action": "navigate", "destination_id": "EXIT_TEST"}
    with patch("navigation_advisor.read_goal_command", side_effect=[old, fresh]):
        assert advisor._get_request()["action"] == "stop"
        assert advisor._get_request()["request_id"] == "fresh-go"


def test_route_file_permission_error_is_warning_only():
    advisor = advisor_without_webots(
        [{"action": "navigate", "destination_id": "EXIT_TEST"}]
    )
    state = SimpleNamespace(
        position=(0.0, 0.0), heading_rad=0.0,
        speed_mps=0.0, timestamp=0.0,
    )
    with (
        patch("navigation_advisor.read_goal_command", return_value=None),
        patch.object(Path, "write_text", side_effect=PermissionError("denied")),
    ):
        instruction = advisor.update(state)
    assert instruction.status in ("NAVIGATING", "ARRIVAL_APPROACH")
    assert advisor.route is not None
    assert advisor.bridge.routes[-1] is not None


def test_package_import_works_with_repo_layout(monkeypatch):
    root = CONTROLLER_DIR.parents[3]
    monkeypatch.syspath_prepend(str(root))
    module = importlib.import_module(
        "examples.webots_demo.controllers.group2_demo.navigation_advisor"
    )
    assert module.NavigationAdvisor.__name__ == "NavigationAdvisor"
    bridge = importlib.import_module(
        "examples.webots_demo.controllers.group2_demo.navigation_planner_bridge"
    )
    assert bridge.NavigationPlannerBridge.__name__ == "NavigationPlannerBridge"


def test_navigation_is_instruction_only():
    from navigation_guidance import NavigationInstruction

    forbidden_fields = {"steering", "throttle", "brake", "target_speed_mps"}
    assert not (forbidden_fields & NavigationInstruction.__dataclass_fields__.keys())
