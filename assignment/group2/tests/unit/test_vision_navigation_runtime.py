"""Normal-entry request semantics: hold, GO, STOP, rejection and arrival.

The runtime owns the only place a destination becomes a plan. These tests use
the real graph and the real router; a fake vehicle state and a fake bridge keep
them offline.
"""
from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_plan
import parking_policy
import vision_navigation_runtime as vnr


class _State:
    def __init__(self, timestamp=1.0, speed=0.0, position=(-1.75, -300.0),
                 heading=math.pi / 2.0):
        self.timestamp = float(timestamp)
        self.speed_mps = float(speed)
        self.position = position
        self.heading_rad = heading


class _Bridge:
    def __init__(self):
        self.status = []
        self.routes = []

    def publish_status(self, mode, **details):
        self.status.append((mode, details))

    def publish_route(self, route):
        self.routes.append(route)

    def publish_pose(self, state, mode):
        pass

    def poll(self):
        return []


@pytest.fixture(scope="module")
def graph():
    loaded, source, sha = junction_plan.load_graph()
    return loaded, source, sha


def _runtime(graph, bridge=None, request_path=None, occupancy_probe=None):
    loaded, source, sha = graph
    return vnr.VisionNavigationRuntime(
        loaded, graph_source=source, graph_sha256=sha, bridge=bridge,
        request_path=request_path, occupancy_probe=occupancy_probe)


def _go(runtime, state, destination="C2_STRAIGHT", request_id="go-1"):
    return runtime.handle_request(
        {"request_id": request_id, "action": "navigate",
         "destination_id": destination}, state)


def _update(runtime, state):
    return runtime.update(vehicle_state=state, lane=None, vision_path=(),
                          vision_valid=False, vision_reason="test",
                          observation_stamp=float(state.timestamp))


def test_before_go_the_vehicle_is_held(graph):
    runtime = _runtime(graph)
    decision = _update(runtime, _State())
    assert decision.stop is True
    assert decision.path == ()
    assert decision.speed_cap_mps == 0.0
    assert decision.stop_reason == vnr.STOP_WAITING
    assert runtime.boundary_cap(_State(), 5.0)["cap_mps"] == 0.0
    assert runtime.state == vnr.STATE_WAITING


def test_go_plans_and_arms_the_accepted_policy(graph):
    runtime = _runtime(graph)
    result = _go(runtime, _State())
    assert result["accepted"] is True
    assert result["route_epoch"] == 1
    assert runtime.state == vnr.STATE_DRIVING
    assert runtime.policy is not None
    assert len(runtime.plan.segments) == 1
    assert runtime.destination_id == "C2_STRAIGHT"
    assert runtime.classification == "direct_legal"
    # A duplicate request id is not re-planned.
    assert runtime.handle_request(
        {"request_id": "go-1", "action": "navigate",
         "destination_id": "C2_RIGHT"}, _State())["reason"] == "duplicate_request"
    assert runtime.epoch == 1


def test_go_is_refused_while_moving(graph):
    runtime = _runtime(graph)
    result = _go(runtime, _State(speed=2.0))
    assert result["accepted"] is False
    assert result["reason"] == "not_stationary"
    assert runtime.policy is None


def test_stop_latches_and_a_late_go_cannot_restart(graph):
    runtime = _runtime(graph)
    state = _State()
    assert _go(runtime, state)["accepted"] is True
    stop = runtime.handle_request(
        {"request_id": "stop-1", "action": "stop", "destination_id": None}, state)
    assert stop["accepted"] is True
    assert runtime.stop_latched is True
    assert runtime.state == vnr.STATE_STOPPED
    decision = _update(runtime, state)
    assert decision.stop is True and decision.emergency is True
    late = _go(runtime, state, destination="C2_RIGHT", request_id="go-2")
    assert late["accepted"] is False
    assert late["reason"] == vnr.STOP_RESTART
    assert runtime.stop_latched is True
    assert runtime.destination_id == "C2_STRAIGHT"


def test_unsupported_destination_is_rejected_without_a_plan(graph):
    runtime = _runtime(graph)
    result = _go(runtime, _State(), destination="PARK_01")
    assert result["accepted"] is False
    assert result["reason"] == "unsupported_destination"
    assert runtime.state == vnr.STATE_ERROR
    assert runtime.policy is None
    assert _update(runtime, _State()).stop is True


def test_ambiguous_start_is_rejected(graph):
    runtime = _runtime(graph)
    result = _go(runtime, _State(position=(-3.5, -300.0)))
    assert result["accepted"] is False
    assert result["reason"] == "start_lane_ambiguous"
    assert runtime.policy is None


def _goal_lane_reference(runtime, graph):
    """The accepted route-end reference pose: one front extent + margin short."""
    import junction_config
    import junction_plan

    lane = junction_plan.lane_world_points(graph[0], runtime.plan.goal_lane_id)
    goal_ids = graph[0]["lanes"][runtime.plan.goal_lane_id]["waypoint_ids"]
    goal_index = goal_ids.index(runtime.plan.goal_waypoint_id)
    goal_lane = lane[:goal_index + 1]
    expected = runtime.plan.goal_station_m - (
        junction_config.FRONT_EXTENT_M + junction_config.STOP_MARGIN_M)
    lengths = [math.hypot(bx - ax, by - ay)
               for (ax, ay), (bx, by) in itertools.pairwise(goal_lane)]
    target = sum(lengths) - (junction_config.FRONT_EXTENT_M
                             + junction_config.STOP_MARGIN_M)
    travelled = 0.0
    for index, length in enumerate(lengths):
        if travelled + length >= target:
            t = (target - travelled) / max(length, 1e-9)
            (ax, ay), (bx, by) = goal_lane[index], goal_lane[index + 1]
            return (ax + t * (bx - ax), ay + t * (by - ay),
                    math.atan2(by - ay, bx - ax)), expected
        travelled += length
    ax, ay = goal_lane[-1]
    bx, by = goal_lane[-2]
    return (ax, ay, math.atan2(ay - by, ax - bx)), expected


def test_arrival_latches_and_holds(graph):
    runtime = _runtime(graph)
    state = _State(timestamp=1.0)
    assert _go(runtime, state)["accepted"] is True
    (x, y, heading), expected = _goal_lane_reference(runtime, graph)
    runtime.policy.next_index = len(runtime.plan.segments)
    runtime.policy.project_state = lambda _state: {
        "station_m": expected, "lateral_m": 0.0}
    planner = SimpleNamespace(last_hold={}, last_path_source="ego_corridor")
    path = SimpleNamespace(target_speed_mps=0.0)
    for timestamp in (1.0, 1.5, 2.5):
        runtime.note_cycle(
            state=_State(timestamp=timestamp, speed=0.0, position=(x, y),
                         heading=heading),
            path=path, planner=planner)
    assert runtime.arrived is True
    assert runtime.state == vnr.STATE_ARRIVED
    assert _update(runtime, _State(timestamp=3.0, position=(x, y),
                                   heading=heading)).stop_reason == vnr.STOP_ARRIVED
    late = _go(runtime, _State(timestamp=3.0, position=(x, y), heading=heading),
               destination="C2_RIGHT", request_id="go-after-arrival")
    assert late["accepted"] is False
    assert "restart" in late["reason"]


def test_arrival_is_refused_one_lane_to_the_side(graph):
    runtime = _runtime(graph)
    state = _State(timestamp=1.0)
    assert _go(runtime, state)["accepted"] is True
    (x, y, heading), expected = _goal_lane_reference(runtime, graph)
    runtime.policy.next_index = len(runtime.plan.segments)
    runtime.policy.project_state = lambda _state: {
        "station_m": expected, "lateral_m": 0.0}
    planner = SimpleNamespace(last_hold={}, last_path_source="ego_corridor")
    path = SimpleNamespace(target_speed_mps=0.0)
    # The route station is accepted but the real pose is one lane to the side.
    for timestamp in (1.0, 1.5, 2.5):
        runtime.note_cycle(
            state=_State(timestamp=timestamp, speed=0.0,
                         position=(x + 3.5, y), heading=heading),
            path=path, planner=planner)
    assert runtime.arrived is False
    assert runtime.state != vnr.STATE_ARRIVED


def test_arrival_requires_all_junctions_to_be_handed_back(graph):
    runtime = _runtime(graph)
    assert _go(runtime, _State(timestamp=1.0))["accepted"] is True
    (x, y, heading), expected = _goal_lane_reference(runtime, graph)
    runtime.policy.project_state = lambda _state: {
        "station_m": expected, "lateral_m": 0.0}
    # A vehicle waiting at the first junction can project near the route end
    # only if the phase machine has not handed back; the phase gate must win.
    runtime.policy.next_index = 0
    planner = SimpleNamespace(last_hold={}, last_path_source="ego_corridor")
    path = SimpleNamespace(target_speed_mps=0.0)
    for timestamp in (1.0, 1.5, 2.5):
        runtime.note_cycle(
            state=_State(timestamp=timestamp, speed=0.0, position=(x, y),
                         heading=heading),
            path=path, planner=planner)
    assert runtime.arrived is False


def test_request_file_uses_the_same_handler(graph, tmp_path):
    request_path = tmp_path / "vision_navigation_request.json"
    request_path.write_text(json.dumps({
        "request_id": "file-1", "action": "navigate",
        "destination_id": "C2_STRAIGHT"}), encoding="utf-8")
    runtime = _runtime(graph, bridge=_Bridge(), request_path=request_path)
    state = _State(timestamp=1.0)
    results = runtime.poll(state)
    assert [item["accepted"] for item in results] == [True]
    assert runtime.epoch == 1
    # Polling the same file again does not re-plan.
    assert runtime.poll(_State(timestamp=1.3)) == []
    assert runtime.epoch == 1


def test_status_publishes_destination_phase_and_path_source(graph):
    bridge = _Bridge()
    runtime = _runtime(graph, bridge=bridge)
    state = _State(timestamp=1.0)
    assert _go(runtime, state)["accepted"] is True
    planner = SimpleNamespace(last_hold={}, last_path_source="ego_corridor")
    runtime.note_cycle(state=state, path=SimpleNamespace(target_speed_mps=0.0),
                       planner=planner)
    modes = [mode for mode, _details in bridge.status]
    assert vnr.STATE_DRIVING in modes
    _mode, details = bridge.status[-1]
    assert details.get("destination_id") == "C2_STRAIGHT"
    assert details.get("path_source") == "ego_corridor"
    assert bridge.routes and bridge.routes[0]["destination_id"] == "C2_STRAIGHT"


# -- parking destinations ------------------------------------------------------

PARK_BAY = "PARK_G_V_D_3_4_L_03"


def _parking_runtime(graph, *, clear=True):
    clock = {"t": 0.0}

    def probe():
        return {"clear": clear, "reason": "clear" if clear else "occupied",
                "stamp": clock["t"]}

    runtime = _runtime(graph, occupancy_probe=probe)
    state = _State(timestamp=0.0)
    result = _go(runtime, state, destination=PARK_BAY, request_id="park-go")
    assert result["accepted"] is True
    assert runtime.destination_kind == "parking"
    assert runtime.parking is not None
    # Pretend every declared junction was handed back; the parking takeover
    # gate and the parking policy are the objects under test here.
    runtime.policy.next_index = len(runtime.plan.segments)
    runtime.policy.phase = "ROAD_LANE_KEEP"
    runtime.policy.latched = None
    return runtime, clock


def _parking_point(runtime, station):
    policy = runtime.parking
    for index in range(len(policy.path_stations) - 1):
        low, high = policy.path_stations[index], policy.path_stations[index + 1]
        if low <= station <= high:
            a, b = policy.path_world[index], policy.path_world[index + 1]
            t = (station - low) / max(1e-9, high - low)
            return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
                    math.atan2(b[1] - a[1], b[0] - a[0]))
    a = policy.path_world[-1]
    return (a[0], a[1], runtime.parking_bay.bay_heading_rad)


def _walk_parking(runtime, clock, *, stop_before_final_m=0.0,
                  terminal_hold_reasons=()):
    policy = runtime.parking
    station = policy.takeover_station
    planner = SimpleNamespace(last_hold={}, last_path_source="parking_trajectory")
    path = SimpleNamespace(target_speed_mps=1.6)
    t = 0.0
    while t < 90.0:
        x, y, heading = _parking_point(runtime, station)
        speed = 0.0 if station > policy.final_station - 0.25 else 1.6
        state = _State(timestamp=t, speed=speed, position=(x, y), heading=heading)
        clock["t"] = t
        if terminal_hold_reasons and station >= policy.final_station - 0.25:
            planner.last_hold = {"reasons": list(terminal_hold_reasons)}
        else:
            planner.last_hold = {}
        runtime.update(vehicle_state=state, lane=None, vision_path=(),
                       vision_valid=False, vision_reason="test",
                       observation_stamp=t)
        runtime.note_cycle(state=state, path=path, planner=planner)
        if runtime.parked or runtime.parking_failed:
            return runtime.state, station, t
        if stop_before_final_m and station >= policy.final_station - stop_before_final_m:
            return runtime.state, station, t
        if station < policy.final_station - 0.05:
            station += 0.08
        t += 0.0625
    return runtime.state, station, t


def test_parking_go_arms_the_bounded_parking_phase(graph):
    runtime, _clock = _parking_runtime(graph)
    state = _State(timestamp=0.0, position=(-1.75, -300.0))
    assert runtime.parking_bay.destination_id == PARK_BAY
    decision = runtime.update(vehicle_state=state, lane=None, vision_path=(),
                              vision_valid=False, vision_reason="test",
                              observation_stamp=0.0)
    # Still on the start lane, far before the takeover region: the junction
    # policy keeps owning the path and the parking phase stays unarmed.
    assert runtime.parking_active is False
    assert decision.stop is False


def test_a_terminal_obstacle_hold_does_not_override_parking_completion(graph):
    runtime, clock = _parking_runtime(graph)
    _state, _station, _elapsed = _walk_parking(
        runtime, clock, terminal_hold_reasons=("obstacle",))
    assert runtime.parking_failed is False
    assert runtime.state == "PARKED"
    assert runtime.parked is True


def test_parking_phase_sequence_and_whole_body_completion(graph):
    runtime, clock = _parking_runtime(graph)
    state, station, elapsed = _walk_parking(runtime, clock)
    assert state == vnr.STATE_PARKED
    assert runtime.parked is True
    assert runtime.parking.phase == parking_policy.PHASE_COMPLETE
    assert station >= runtime.parking.final_station - 0.35
    assert runtime.stop_reason == vnr.STOP_PARKED
    bay = runtime.parking_bay
    import parking_destinations
    body = parking_destinations.body_corners(
        *bay.bay_center, bay.bay_heading_rad)
    assert parking_destinations.polygon_inside(body, bay.bay_polygon)
    late = _go(runtime, _State(timestamp=elapsed + 1.0, position=bay.bay_center,
                               heading=bay.bay_heading_rad),
               destination="C2_RIGHT", request_id="late-after-park")
    assert late["accepted"] is False
    assert "restart" in late["reason"] or "parked" in late["reason"]


def test_parking_completion_refuses_a_body_outside_the_bay(graph):
    runtime, clock = _parking_runtime(graph)
    _walk_parking(runtime, clock, stop_before_final_m=2.0)
    bay = runtime.parking_bay
    runtime.parking.completed = True
    # Two metres beside the bay: the reference is close but the body is out.
    state = _State(timestamp=60.0, speed=0.0,
                   position=(bay.bay_center[0] + 2.0, bay.bay_center[1]),
                   heading=bay.bay_heading_rad)
    assert runtime._check_parking_complete(state) is False
    assert runtime.parking_failed is True
    assert runtime.stop_latched is True


def test_parking_stop_latches_during_execute(graph):
    runtime, clock = _parking_runtime(graph)
    _walk_parking(runtime, clock, stop_before_final_m=12.0)
    assert runtime.state == vnr.STATE_PARKING_EXECUTE
    policy = runtime.parking
    station = policy.final_station - 10.0
    x, y, heading = _parking_point(runtime, station)
    stop = runtime.handle_request(
        {"request_id": "stop-in-park", "action": "stop", "destination_id": None},
        _State(timestamp=30.0, position=(x, y), heading=heading))
    assert stop["accepted"] is True
    decision = runtime.update(
        vehicle_state=_State(timestamp=30.1, position=(x, y), heading=heading),
        lane=None, vision_path=(), vision_valid=False, vision_reason="test",
        observation_stamp=30.1)
    assert decision.stop is True
    assert decision.emergency is True
    assert runtime.state == vnr.STATE_STOPPED
    late = _go(runtime, _State(timestamp=30.2, position=(x, y), heading=heading),
               request_id="late-after-park-stop")
    assert late["accepted"] is False
    assert late["reason"] == vnr.STOP_RESTART


def test_parking_confirm_never_enters_an_occupied_bay(graph):
    runtime, clock = _parking_runtime(graph, clear=False)
    policy = runtime.parking
    station = policy.takeover_station
    x, y, heading = _parking_point(runtime, station)
    t = 0.0
    state = _State(timestamp=t, speed=1.6, position=(x, y), heading=heading)
    clock["t"] = t
    # Walk to the confirmation window; the occupancy probe says occupied.
    while t < 40 and policy.phase != parking_policy.PHASE_FAILED:
        x, y, heading = _parking_point(runtime, station)
        state = _State(timestamp=t, speed=1.6, position=(x, y), heading=heading)
        clock["t"] = t
        runtime.update(vehicle_state=state, lane=None, vision_path=(),
                       vision_valid=False, vision_reason="test",
                       observation_stamp=t)
        runtime.note_cycle(state=state, path=SimpleNamespace(target_speed_mps=1.6),
                           planner=SimpleNamespace(last_hold={},
                                                   last_path_source="parking_approach"))
        station = min(station + 0.08, policy.final_station)
        t += 0.0625
    assert policy.phase == parking_policy.PHASE_FAILED
    assert policy.failure["reason"] == parking_policy.STOP_BAY_OCCUPIED
    assert runtime.state == vnr.STATE_PARKING_FAILED

