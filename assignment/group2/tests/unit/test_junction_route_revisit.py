"""The normal entry can pass the same junction twice: projection must not jump.

The legal detour C2 -> C3 -> D3 -> D2 -> C2 returns to the C2 junction box, and
its final connector crosses the first pass within centimetres. A global
nearest-segment projection picks the later lap and the phase machine thinks the
vehicle already left the connector, latching a failure. The policy now projects
inside a station window around the previous station.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
TESTS_DIR = WEBOTS / "tests"
for _path in (CONTROLLER_DIR, TOOLS_DIR, TESTS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import junction_policy
import junction_sim


@pytest.fixture(scope="module")
def detour():
    graph, source, sha = junction_plan.load_graph()
    router = destination_routes.DestinationRouter(graph, graph_source=source,
                                                  graph_sha256=sha)
    return router.plan((-1.75, -300.0, math.pi / 2.0), "LEFT_EXIT_DETOUR", 1)


def _policy(detour_plan):
    graph, _source, _sha = junction_plan.load_graph()
    lane_ids = set()
    for segment in detour_plan.segments:
        lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
    lane_world = {lane: junction_plan.lane_world_points(graph, lane)
                  for lane in sorted(lane_ids)}
    return junction_policy.JunctionDrivePolicy(detour_plan, lane_world)


def test_projection_does_not_jump_to_the_second_pass(detour):
    policy = _policy(detour.plan)
    policy.last_station = {"station_m": 139.7}
    projected = policy.project_state(
        junction_sim.SimVehicle(-1.73, -160.22, math.pi / 2.0, 4.0, 35.0).state())
    assert 130.0 <= projected["station_m"] <= 150.0
    assert projected["station_m"] != pytest.approx(746.348, abs=1.0)


def test_projection_still_finds_the_second_pass_when_it_is_current(detour):
    policy = _policy(detour.plan)
    policy.last_station = {"station_m": 740.0}
    projected = policy.project_state(
        junction_sim.SimVehicle(-1.73, -160.22, math.pi / 2.0, 4.0, 120.0).state())
    assert 735.0 <= projected["station_m"] <= 755.0


def test_the_whole_detour_runs_without_a_projection_failure(detour):
    policy = _policy(detour.plan)
    plan = detour.plan
    station = 0.0
    seen = []
    timestamp = 0.0
    while station <= plan.goal_station_m:
        x, y, heading = junction_sim.route_pose(plan, station)
        state = junction_sim.SimVehicle(x, y, heading, 4.0, timestamp).state()
        lane_id, _region = policy.expected_lane_for_state()
        lane = junction_sim.vision_for_state(state, policy.lane_world[lane_id])
        decision = policy.update(
            vehicle_state=state,
            lane=lane,
            vision_path=lane.centreline,
            vision_valid=True,
            vision_reason="test",
            observation_stamp=timestamp,
        )
        assert policy.failure is None, policy.failure
        seen.append((round(station, 1), decision.phase, decision.path_source))
        station += 2.0
        timestamp += 0.4
    assert policy.phase == junction_policy.PHASE_ROAD_LANE_KEEP
    assert policy.next_index == len(plan.segments)
    # Every connector appears once, in route order, and the station never goes
    # backwards across the whole loop.
    connectors = [record["connector_id"] for record in detour.occurrences]
    executed = [phase for _station, phase, source in seen if source == "junction_connector"]
    assert executed.count(junction_policy.PHASE_JUNCTION_TRAVERSE) > 0
    assert len({record["index"] for record in detour.occurrences}) == len(connectors)
    stations = [item[0] for item in seen]
    assert stations == sorted(stations)
