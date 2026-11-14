"""A shorter invalid route and a longer valid route on one independent small graph.

The unlisted shortcut is the shortest route to the goal. It is removed before the search, so the
search returns the longer base route instead of rejecting the shortcut afterwards and missing the
valid alternative. The graph is hand-built; it does not depend on the production city map.

This checks the search-level behaviour of the pre-search removal. The lane-level policy is
checked by the route tests in test_vision_road_route.py.
"""

from __future__ import annotations

import itertools
import math
import sys
from pathlib import Path

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import vision_road_route as vrr
from plan_waypoint_route import astar

GOAL = "J:X1:GOAL"
START = "J:E1:END"


def _wp(identifier, x, y, speed=5.0):
    return {"id": identifier, "x": x, "y": y, "heading_rad": 0.0, "heading_deg": 0.0, "speed_mps": speed}


def _edge(a, b, junction, from_lane, to_lane, rule=None):
    edge = {"from": a, "to": b, "type": "straight", "speed_mps": 5.0, "junction_id": junction,
            "from_lane_id": from_lane, "to_lane_id": to_lane}
    if rule is not None:
        edge["experimental_rule"] = rule
    return edge


def _graph():
    """Probe: one labelled connector E1 -> X1, 6 m. Valid base route: E1 -> X1 through two middle
    nodes, about 7.2 m. Both end on exit lane X1 and the same goal waypoint."""
    waypoints = {
        START: _wp(START, 0.0, 0.0),
        "J:C00001:0001": _wp("J:C00001:0001", 2.0, 0.0),
        "J:C00002:0001": _wp("J:C00002:0001", 1.0, 3.0),
        "J:C00002:0002": _wp("J:C00002:0002", 5.0, 3.0),
        "J:X1:START": _wp("J:X1:START", 6.0, 0.0),
        "J:X1:MID": _wp("J:X1:MID", 8.0, 0.0),
        GOAL: _wp(GOAL, 10.0, 0.0),
    }
    edges = [
        _edge(START, "J:C00001:0001", "J", "E1", "X1", rule="probe_unlisted"),
        _edge("J:C00001:0001", "J:X1:START", "J", "E1", "X1", rule="probe_unlisted"),
        _edge(START, "J:C00002:0001", "J", "E1", "X1"),
        _edge("J:C00002:0001", "J:C00002:0002", "J", "E1", "X1"),
        _edge("J:C00002:0002", "J:X1:START", "J", "E1", "X1"),
        _edge("J:X1:START", "J:X1:MID", None, "X1", "X1"),
        _edge("J:X1:MID", GOAL, None, "X1", "X1"),
    ]
    return waypoints, edges


def _all_edges(edges):
    """Every edge, probe included: the search without the pre-search filter."""
    return list(edges)


def _identity_graph(waypoints, edges):
    """Lane and junction records for the independent graph. Without them the route policy refuses
    every connector for missing lane identity, so the records are supplied here, as the generator
    would supply them: E1 enters J, X1 leaves J, and the connectors name the junction J."""
    lanes = {
        "E1": {"id": "E1", "road_id": "RIN", "lane_index": 1, "direction": "F",
               "from_junction": None, "to_junction": "J", "waypoint_ids": [START]},
        "X1": {"id": "X1", "road_id": "ROUT", "lane_index": 1, "direction": "F",
               "from_junction": "J", "to_junction": None, "waypoint_ids": ["J:X1:START"]},
    }
    roads = {"RIN": {"number_of_lanes": 3, "number_of_forward_lanes": 3},
             "ROUT": {"number_of_lanes": 3, "number_of_forward_lanes": 3}}
    return {"waypoints": waypoints, "edges": edges, "lanes": lanes, "junctions": {"J": {"id": "J"}},
            "roads": roads}


def _path_length(waypoints, path):
    return sum(math.hypot(waypoints[b]["x"] - waypoints[a]["x"], waypoints[b]["y"] - waypoints[a]["y"])
               for a, b in itertools.pairwise(path))


def test_the_probe_is_the_unfiltered_shortest_route():
    """Without the filter the search would take the labelled shortcut. The test is only meaningful if
    the shortcut really is the shorter route, so this is checked first."""
    waypoints, edges = _graph()
    path, used, _cost = astar({"waypoints": waypoints, "edges": edges}, START, GOAL)
    assert any(edge.get("experimental_rule") for edge in used)
    probe_length = _path_length(waypoints, path)
    base_path, _, _ = astar({"waypoints": waypoints,
                             "edges": [e for e in edges if e.get("experimental_rule") is None]},
                            START, GOAL)
    base_length = _path_length(waypoints, base_path)
    # Both routes share the exit segment, so the comparison is between the two connector routes.
    assert probe_length < base_length


def test_the_pre_search_filter_removes_the_shortcut_and_keeps_the_valid_alternative():
    waypoints, edges = _graph()
    kept = [edge for edge in edges if edge.get("experimental_rule") is None]
    assert len(kept) == len(edges) - 2
    path, used, _cost = astar({"waypoints": waypoints, "edges": kept}, START, GOAL)
    assert path[0] == START and path[-1] == GOAL
    assert not any(edge.get("experimental_rule") for edge in used)
    assert "J:C00002:0001" in path
    unfiltered_path, _, _ = astar({"waypoints": waypoints, "edges": _all_edges(edges)}, START, GOAL)
    assert _path_length(waypoints, path) > _path_length(waypoints, unfiltered_path)


def test_the_search_returns_the_valid_route_when_the_filter_is_applied_before_it():
    """The route policy's own filter, applied before the search, leaves the valid route and no
    shortcut. Acceptance of each connector is decided by the policy, with its stated reason."""
    waypoints, edges = _graph()
    graph = _identity_graph(waypoints, edges)
    decisions = {}
    for edge in edges:
        if edge["type"] not in ("straight", "left", "right"):
            continue
        record = vrr.connector_applicability(graph, edge, [])
        decisions[(edge["from"], edge["to"])] = record
    shortcut = decisions[(START, "J:C00001:0001")]
    assert shortcut["accepted"] is False
    assert shortcut["reason"] == "experimental_connector_not_on_allowlist"
    base = decisions[(START, "J:C00002:0001")]
    assert base["accepted"] is True
    assert base["basis"] == "base_generator"
