"""Unit tests for the planning-only overtaking route adapter."""

import importlib.util
from pathlib import Path

import pytest

MODULE_PATH = (
    Path(__file__).resolve().parents[1] / "controllers/group2_demo/overtaking_navigation_adapter.py"
)
spec = importlib.util.spec_from_file_location("overtaking_navigation_adapter", MODULE_PATH)
module = importlib.util.module_from_spec(spec)
import sys

sys.modules[spec.name] = module
spec.loader.exec_module(module)
build = module.build_overtaking_route_candidate


@pytest.fixture
def graph():
    return {
        "lane_change_map": {"valid": True},
        "waypoints": {
            "a": {"lane_id": "original", "road_id": "r", "direction": "F"},
            "b": {"lane_id": "passing", "road_id": "r", "direction": "F"},
            "c": {"lane_id": "passing", "road_id": "r", "direction": "F"},
            "d": {"lane_id": "original", "road_id": "r", "direction": "F"},
        },
    }


OUT = {"from_waypoint_id": "a", "to_waypoint_id": "b"}
BACK = {"from_waypoint_id": "c", "to_waypoint_id": "d"}


def fake_builder(_graph, _pose, required, _goal):
    return {
        "edges": [
            {
                "from": required[0]["from_waypoint_id"],
                "to": required[0]["to_waypoint_id"],
                "type": "change_left",
            },
            {"from": "b", "to": "c", "type": "follow"},
            {
                "from": required[1]["from_waypoint_id"],
                "to": required[1]["to_waypoint_id"],
                "type": "change_right",
            },
        ]
    }


def test_builds_ordered_two_change_candidate(graph):
    candidate = build(graph, (0.0, 0.0, 0.0), OUT, BACK, "d", route_builder=fake_builder)
    assert candidate.required_lane_change_edges == (OUT, BACK)
    assert candidate.goal_waypoint_id == "d"


def test_rejects_unvalidated_map(graph):
    graph["lane_change_map"]["valid"] = False
    with pytest.raises(ValueError, match="not validated"):
        build(graph, (0, 0, 0), OUT, BACK, "d", route_builder=fake_builder)


def test_rejects_malformed_edge(graph):
    with pytest.raises(ValueError, match="exactly two"):
        build(graph, (0, 0, 0), {"from_waypoint_id": "a"}, BACK, "d", route_builder=fake_builder)


def test_rejects_non_returning_lane(graph):
    graph["waypoints"]["d"]["lane_id"] = "third_lane"
    with pytest.raises(ValueError, match="original lane"):
        build(graph, (0, 0, 0), OUT, BACK, "d", route_builder=fake_builder)


def test_rejects_extra_change(graph):
    def bad_builder(*args):
        route = fake_builder(*args)
        route["edges"].append({"from": "x", "to": "y", "type": "change_left"})
        return route

    with pytest.raises(ValueError, match="exactly the two"):
        build(graph, (0, 0, 0), OUT, BACK, "d", route_builder=bad_builder)


def test_propagates_map_or_astar_rejection(graph):
    def rejected(*_args):
        raise ValueError("requested lane-change edge is not map-authorized")

    with pytest.raises(ValueError, match="not map-authorized"):
        build(graph, (0, 0, 0), OUT, BACK, "d", route_builder=rejected)
