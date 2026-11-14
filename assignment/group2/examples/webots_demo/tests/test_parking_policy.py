"""Bounded parking phase: geometry, phase bounds, completion and admission."""
from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
WEBOTS = ROOT / "examples" / "webots_demo"
for _path in (WEBOTS / "controllers" / "group2_demo", WEBOTS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_plan
import parking_destinations as pd
import parking_policy as pp

BAY_ID = "PARK_G_V_D_3_4_L_03"


@pytest.fixture(scope="module")
def bay():
    graph, _source, _sha = junction_plan.load_graph()
    return graph, pd.load_bays(graph)[BAY_ID]


def _policy(graph, bay, *, probe=None):
    lane_world = {bay.approach_lane_id: junction_plan.lane_world_points(
        graph, bay.approach_lane_id)}
    return pp.ParkingPolicy(None, bay, lane_world,
                            occupancy_probe=probe or (lambda: {
                                "clear": True, "reason": "clear", "stamp": 0.0}))


def _state(policy, station, *, speed=1.6, t=0.0):
    x, y, heading = _point(policy, station)
    return SimpleNamespace(timestamp=t, speed_mps=speed, position=(x, y),
                           heading_rad=heading)


def _point(policy, station):
    for index in range(len(policy.path_stations) - 1):
        low, high = policy.path_stations[index], policy.path_stations[index + 1]
        if low <= station <= high:
            a, b = policy.path_world[index], policy.path_world[index + 1]
            t = (station - low) / max(1e-9, high - low)
            return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
                    math.atan2(b[1] - a[1], b[0] - a[0]))
    a = policy.path_world[-1]
    return (a[0], a[1], policy.bay.bay_heading_rad)


def test_the_bay_manoeuvre_is_forward_only_and_fits_the_vehicle(bay):
    _graph, bay = bay
    record = bay.validation
    assert record["passed"] is True
    assert record["forward_only"] is True
    assert record["final_body_inside_bay"] is True
    assert record["min_radius_m"] >= 6.0
    assert record["steering_needed_rad"] < record["steering_limit_rad"]
    assert record["swept_body_clearance_m"] >= 0.25
    assert record["final_body_clearance_m"] >= 0.30


def test_the_policy_terminates_with_zero_cap_and_terminal_margin(bay):
    graph, bay = bay
    policy = _policy(graph, bay)
    assert policy.entry_station > policy.takeover_station
    decision = policy.update(vehicle_state=_state(
        policy, policy.takeover_station),
        lane=None, vision_path=(), vision_valid=False,
        vision_reason="test", observation_stamp=0.0)
    assert decision.path_source == pp.SOURCE_PARKING_APPROACH
    assert decision.terminal_stop_margin_m == pd.PARKING_TERMINAL_MARGIN_M
    cap = policy.boundary_cap(_state(policy, policy.final_station), 5.0)
    assert cap["cap_mps"] == 0.0
    assert cap["terminal_margin_m"] == pd.PARKING_TERMINAL_MARGIN_M


def test_a_vehicle_that_passed_the_entry_is_refused(bay):
    graph, bay = bay
    policy = _policy(graph, bay)
    state = _state(policy, policy.entry_station + 1.2)
    decision = policy.update(vehicle_state=state, lane=None, vision_path=(),
                             vision_valid=False, vision_reason="test",
                             observation_stamp=0.0)
    assert decision.stop is True
    assert policy.failure["reason"] == pp.STOP_ENTRY_PASSED


def test_lateral_deviation_during_execution_is_a_bounded_failure(bay):
    graph, bay = bay
    policy = _policy(graph, bay)
    policy.phase = pp.PHASE_EXECUTE
    policy.phase_started_s = 0.0
    policy.last_progress_s = 0.0
    policy.last_progress_station = 0.0
    state = _state(policy, policy.entry_station + 2.0, speed=1.0)
    state.position = (state.position[0] + 1.2, state.position[1])
    decision = policy.update(vehicle_state=state, lane=None, vision_path=(),
                             vision_valid=False, vision_reason="test",
                             observation_stamp=0.0)
    assert decision.stop is True
    assert policy.failure["reason"] == pp.STOP_EXECUTE_DEVIATION


def test_an_unconfirmed_bay_wait_is_a_controlled_stop_not_a_completion(bay):
    graph, bay = bay
    policy = _policy(graph, bay, probe=lambda: {
        "clear": False, "reason": "stale", "stamp": None})
    station = policy.confirm_station + 0.1
    decision = policy.update(vehicle_state=_state(policy, station),
                             lane=None, vision_path=(), vision_valid=False,
                             vision_reason="test", observation_stamp=0.0)
    assert decision.stop is True
    assert decision.speed_cap_mps == 0.0
    assert policy.completed is False
    assert policy.phase == pp.PHASE_CONFIRM


def _detection(distance, left, right, name="vehicle"):
    return SimpleNamespace(class_name=name, distance_m=distance,
                           lateral_bounds_m=(left, right))


def test_only_the_authored_flanking_car_with_clear_sweep_is_admitted(bay):
    graph, bay = bay
    policy = _policy(graph, bay)
    state = _state(policy, policy.entry_station + 0.4)
    policy.last_state = state
    path = junction_policy_path(policy, state)
    assert path
    # The slot-4 car centre is 27 m ahead and 3.5 m to the left at the entry;
    # in the vehicle frame positive lateral is left.
    front = _detection(24.5, 2.2, 4.4)
    stranger = _detection(10.0, -1.0, 1.0)
    in_bay = _detection(4.0, -0.8, 0.8, "pedestrian")
    kept = policy.admit_obstacles((front, stranger, in_bay), path)
    assert front not in kept
    assert stranger in kept
    assert in_bay in kept
    assert policy.last_admitted_obstacles[0]["matched_slot"] == 4


def test_a_matching_car_on_the_swept_path_is_not_admitted(bay):
    graph, bay = bay
    policy = _policy(graph, bay)
    # At the bay stop, a straight-ahead path would sweep the slot-4 car.
    state = SimpleNamespace(timestamp=0.0, speed_mps=0.0,
                            position=bay.bay_center,
                            heading_rad=bay.bay_heading_rad)
    policy.last_state = state
    straight = tuple((0.05 * index, 0.0) for index in range(220))
    front = _detection(8.0, 2.2, 4.4)
    kept = policy.admit_obstacles((front,), straight)
    assert kept == (front,)


def test_the_planner_uses_the_parking_terminal_margin_not_the_road_margin():
    from group2_autonomy.planning import BasicPlanner

    planner = BasicPlanner(road_only_vision=True)
    # With the road margin (2 m) a 2 m path is already a stop.
    assert planner._road_only_visual_speed_cap(2.0, 1.0) == 0.0
    # The parking terminal margin lets the reference point reach the bay stop.
    assert planner._road_only_visual_speed_cap(2.0, 1.0, margin_m=0.05) > 0.0


def junction_policy_path(policy, state):
    import junction_policy
    points = [policy.path_world[policy.entry_index]]
    points.extend(policy.path_world[policy.entry_index + 1:])
    return junction_policy.world_to_vehicle(state, tuple(points))
