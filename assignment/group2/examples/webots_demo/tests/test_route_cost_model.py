"""Offline checks for the versioned route cost model.

The model is the only place that decides what a metre of route costs. These
tests pin its three terms and prove that it changes route choice for the one
main destination where the old map-speed estimator picked a longer route.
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
import junction_config
from route_cost_model import COST_MODEL_ID, RouteCostModel

GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
START_POSE = (-1.75, -300.0, math.pi / 2)


@pytest.fixture(scope="module")
def city_graph():
    return json.loads(GRAPH_PATH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def model(city_graph):
    return RouteCostModel.from_graph(city_graph)


def test_every_connector_has_an_executable_geometry_record(model):
    assert not model.unresolved
    assert len(model.connector_records) == 228
    assert not [identity for identity, record in model.connector_records.items()
                if not record["passed"]]
    assert all(record["speed_cap_mps"] > 0 for record in model.connector_records.values())


def test_the_estimate_is_seconds_at_the_executed_speeds(model):
    record = model.as_record()
    assert record["model_id"] == COST_MODEL_ID
    assert record["road_speed_mps"] == junction_config.ROAD_SPEED_CAP_MPS
    assert record["reacquire_speed_mps"] == junction_config.REACQUIRE_SPEED_CAP_MPS
    assert record["reacquire_overhead_s"] == pytest.approx(1.0)
    assert record["terms"] == ["road_min_limit_and_cap", "connector_curvature_cap",
                               "connector_exit_reacquire"]


def test_a_fast_road_is_not_cheaper_than_the_vehicle_can_drive(model):
    edge = {"from": "A", "to": "B", "type": "follow", "speed_mps": 22.222222222}
    assert model.edge_time_s(edge, 100.0) == pytest.approx(20.0)
    slow = {"from": "A", "to": "B", "type": "follow", "speed_mps": 8.333333333}
    assert model.edge_time_s(slow, 100.0) == pytest.approx(20.0)


def test_connector_time_uses_the_real_curvature_cap(city_graph, model):
    tight = min(model.connector_speeds.items(), key=lambda item: item[1])
    assert tight[1] < junction_config.ROAD_SPEED_CAP_MPS
    edge = {"from": tight[0] + ":0001", "to": tight[0] + ":0002",
            "type": "left", "speed_mps": 5.56, "junction_id": tight[0].split(":")[0]}
    assert model.edge_time_s(edge, 10.0) == pytest.approx(10.0 / tight[1])


def test_reacquire_overhead_is_charged_once_per_connector(model):
    identity = next(iter(model.connector_speeds))
    inside = {"from": identity + ":0001", "to": identity + ":0002",
              "type": "straight", "speed_mps": 5.0}
    leaving = {"from": identity + ":0001", "to": "G_X:F0:00000",
               "type": "straight", "speed_mps": 5.0}
    assert model.edge_time_s(inside, 10.0) == pytest.approx(10.0 / model.edge_speed_mps(inside))
    assert model.edge_time_s(leaving, 10.0) == pytest.approx(
        10.0 / model.edge_speed_mps(leaving) + model.reacquire_overhead_s)


def test_the_map_speed_estimator_would_pick_the_longer_route(city_graph):
    """The concrete regression: D10 is shorter now and was longer before."""
    router = destination_routes.DestinationRouter(city_graph)
    plan = router.plan(START_POSE, "EXIT_G_H_4_A_B", 1)
    length = plan.plan.goal_station_m
    assert length == pytest.approx(921.4, abs=0.2)
    assert plan.route["cost_model_id"] == COST_MODEL_ID
    assert plan.route["estimated_travel_time_s"] < 250.0
    chain = [(segment.junction_id, segment.action)
             for segment in plan.plan.segments]
    assert chain == [("G_C2", "right"), ("G_D2", "left"), ("G_D3", "left"),
                     ("G_C3", "straight"), ("G_B3", "right"), ("G_B4", "left")]


def test_the_old_estimate_is_recorded_as_such():
    """The previous estimator divided by the map limit; keep the number explicit."""
    graph = json.loads(GRAPH_PATH.read_text(encoding="utf-8"))
    points = graph["waypoints"]
    fastest = max(point["speed_mps"] for point in points.values())
    assert fastest == pytest.approx(22.222222222)
    assert fastest / junction_config.ROAD_SPEED_CAP_MPS == pytest.approx(4.444, abs=1e-3)
