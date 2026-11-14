"""Offline checks for trajectory-based lane and connector coverage.

These tests synthesise poses on the real plan polyline and then perturb them, so
they prove the measurement responds to what the vehicle actually did rather than
to what the plan promised.
"""

from __future__ import annotations

import itertools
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
import route_trajectory_coverage as coverage

GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
START_POSE = (-1.75, -300.0, math.pi / 2)
DESTINATION = "EXIT_G_V_B_1_2"


@pytest.fixture(scope="module")
def city_graph():
    return json.loads(GRAPH_PATH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def plan(city_graph):
    router = destination_routes.DestinationRouter(city_graph)
    return router.plan(START_POSE, DESTINATION, 1)


def poses_along(points, step_m=0.5, start_t=0.0):
    poses = []
    t = start_t
    for a, b in itertools.pairwise(points):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        samples = max(1, int(length / step_m))
        for index in range(samples):
            fraction = index / samples
            poses.append({"t": t, "x": a[0] + fraction * (b[0] - a[0]),
                          "y": a[1] + fraction * (b[1] - a[1]),
                          "heading_rad": heading})
            t += length / samples / 5.0
    return poses


def planned_lanes(plan):
    return sorted({item["lane_id"] for item in plan.route["waypoints"]
                   if item.get("lane_id")})


def test_a_trajectory_on_the_plan_drives_every_planned_lane(plan, city_graph):
    poses = poses_along(list(plan.plan.route_world))
    measured = coverage.analyse(city_graph, plan.plan, poses, planned_lanes(plan))
    assert measured["all_planned_lanes_driven"]
    assert measured["all_segments_passed"]
    assert measured["all_handovers_passed"]
    assert measured["ambiguous_frames"] == 0
    assert measured["non_travel_planned_lanes"] == ["PARK_G_V_B_1_2_R_04"]


def test_skipping_one_connector_window_fails_that_connector_only(plan, city_graph):
    target = plan.plan.segments[2]
    poses = [pose for pose in poses_along(list(plan.plan.route_world))
             if not (target.entry_station_m - 1.0
                     <= junction_plan.project_onto_route(plan.plan, pose["x"],
                                                         pose["y"])["station_m"]
                     <= target.exit_station_m)]
    measured = coverage.analyse(city_graph, plan.plan, poses, planned_lanes(plan))
    failed = [item for item in measured["segments"] if not item["passed"]]
    assert [item["connector"] for item in failed] == [target.connector_id]
    assert failed[0]["reasons"][0] == "too_few_pose_samples"


def test_a_reversed_trajectory_is_not_counted_as_a_pass(plan, city_graph):
    poses = poses_along(list(plan.plan.route_world))
    poses.reverse()
    measured = coverage.analyse(city_graph, plan.plan, poses, planned_lanes(plan))
    assert not measured["all_segments_passed"]
    assert any("station_not_monotone" in item["reasons"]
               for item in measured["segments"] if not item["passed"])


def test_a_pose_between_two_lanes_is_ambiguous_not_guessed(city_graph):
    index = coverage.LaneIndex(city_graph)
    assigned = coverage.assign_lane(index, -3.5, -250.0, math.pi / 2)
    assert assigned["lane_id"] is None
    assert assigned["reason"] == "ambiguous"
    assert set(assigned["candidates"]) >= {"G_V_C_1_2:F0", "G_V_C_1_2:F1"}


def test_a_pose_off_the_tarmac_is_reported_off_lane(city_graph):
    index = coverage.LaneIndex(city_graph)
    assigned = coverage.assign_lane(index, 40.0, -250.0, math.pi / 2)
    assert assigned["lane_id"] is None
    assert assigned["reason"] == "off_lane"


def test_lane_coverage_needs_a_real_span(city_graph):
    short = [{"t": index * 0.1, "x": -1.75, "y": -300.0 + index * 0.5,
              "heading_rad": math.pi / 2} for index in range(6)]
    measured = coverage.lane_coverage(city_graph, short)
    assert "G_V_C_1_2:F0" not in measured["driven"]
    assert measured["unverified"]["G_V_C_1_2:F0"]["reason"] == "span_too_short"
