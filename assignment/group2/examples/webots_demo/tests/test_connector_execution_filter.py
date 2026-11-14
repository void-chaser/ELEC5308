"""Offline checks for the pre-search geometry filter and the bounded repair.

A connector whose real geometry fails must be removed before the search, and a
destination must not be declared unsupported because the first shortest route
contains one.  Both behaviours are driven here without Webots.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import vision_road_route
from route_cost_model import RouteCostModel

GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
START_POSE = (-1.75, -300.0, math.pi / 2)
DESTINATION = "EXIT_G_H_2_D_E"
FIRST_CONNECTOR = "G_C2:C00077"


@pytest.fixture(scope="module")
def city_graph():
    return json.loads(GRAPH_PATH.read_text(encoding="utf-8"))


def route_connectors(route):
    return [record["connector_id"] for record in route["connectors"]]


def test_the_current_graph_has_no_unexecutable_connector(city_graph):
    model = RouteCostModel.from_graph(city_graph)
    assert [identity for identity, record in model.connector_records.items()
            if not record["passed"]] == []


def test_an_unexecutable_connector_is_removed_before_the_search(city_graph):
    model = RouteCostModel.from_graph(city_graph)
    baseline = destination_routes.DestinationRouter(city_graph).plan(
        START_POSE, DESTINATION, 1)
    assert route_connectors(baseline.route)[0] == FIRST_CONNECTOR
    model.connector_records[FIRST_CONNECTOR]["passed"] = False
    try:
        route = vision_road_route.create_vision_road_route(
            city_graph, START_POSE, baseline.plan.goal_waypoint_id,
            cost_model=model)
    finally:
        model.connector_records[FIRST_CONNECTOR]["passed"] = True
    assert FIRST_CONNECTOR not in route_connectors(route)
    assert route["estimated_travel_time_s"] > baseline.route["estimated_travel_time_s"]


def test_the_router_retries_after_an_unexecutable_first_route(city_graph, monkeypatch):
    real_build = junction_plan.build_plan
    calls = {"count": 0}

    def flaky(*args, **kwargs):
        calls["count"] += 1
        if calls["count"] == 1:
            raise junction_plan.JunctionPlanError(
                "forced geometry failure", connector_id=FIRST_CONNECTOR)
        return real_build(*args, **kwargs)

    monkeypatch.setattr(junction_plan, "build_plan", flaky)
    plan = destination_routes.DestinationRouter(city_graph).plan(
        START_POSE, DESTINATION, 1)
    repairs = plan.route["route_repairs"]
    assert [item["connector_id"] for item in repairs] == [FIRST_CONNECTOR]
    assert FIRST_CONNECTOR not in [segment.connector_id for segment in plan.plan.segments]
    assert calls["count"] == 2


def test_the_repair_loop_is_bounded(city_graph, monkeypatch):
    seen = {"count": 0}

    def always_fail(*args, **kwargs):
        seen["count"] += 1
        raise junction_plan.JunctionPlanError(
            "forced", connector_id=f"Synthetic:C{seen['count']:05d}")

    monkeypatch.setattr(junction_plan, "build_plan", always_fail)
    with pytest.raises(destination_routes.DestinationError) as error:
        destination_routes.DestinationRouter(city_graph).plan(
            START_POSE, DESTINATION, 1)
    assert seen["count"] == destination_routes.MAX_ROUTE_REPAIRS + 1
    assert "repaired 3 time(s)" in str(error.value)
