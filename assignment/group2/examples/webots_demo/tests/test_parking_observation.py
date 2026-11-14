"""Parking observation contract: missing data is never 'clear'."""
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
import parking_observation as po
import parking_policy as pp
import vision_navigation_runtime as vnr

from group2_autonomy.core.types import RangeScan

BAY_ID = "PARK_G_V_D_3_4_L_03"


@pytest.fixture(scope="module")
def graph_bay():
    graph, _source, _sha = junction_plan.load_graph()
    return graph, pd.load_bays(graph)[BAY_ID]


def _lane_world(graph, bay):
    return {bay.approach_lane_id: junction_plan.lane_world_points(
        graph, bay.approach_lane_id)}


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


def _state(policy, station, now):
    x, y, heading = _point(policy, station)
    return SimpleNamespace(timestamp=now, speed_mps=0.0, position=(x, y),
                           heading_rad=heading)


def _scan(now, *, ranges=None, max_range=80.0, angle_min=-math.pi / 2,
          increment=0.01, timestamp="now"):
    count = round(math.pi / abs(increment)) + 1
    if ranges is None:
        ranges = (math.inf,) * count
    stamp = now if timestamp == "now" else timestamp
    return RangeScan(timestamp=stamp, angle_min_rad=angle_min,
                     angle_increment_rad=increment, ranges_m=tuple(ranges),
                     max_range_m=max_range)


def _result(now, scan, detections=()):
    return SimpleNamespace(timestamp=now, range_scan=scan, detections=detections)


def _runtime(graph, bay, environ=None):
    runtime = vnr.VisionNavigationRuntime(
        graph, occupancy_probe=lambda: {"clear": True, "status": "clear",
                                        "stamp": 0.0},
        environ=environ or {})
    runtime.parking_bay = bay
    return runtime


def _probe(runtime, state, result, now):
    runtime._now_s = now
    runtime._record_obstacle_snapshot(state, result)
    return runtime._occupancy_probe(now)


def _confirm_policy(graph, bay):
    return pp.ParkingPolicy(None, bay, _lane_world(graph, bay),
                            occupancy_probe=lambda: {"clear": False,
                                                      "status": "no_observation",
                                                      "reason": "range_scan_missing",
                                                      "stamp": None})


def test_missing_scan_is_unknown_not_clear(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    runtime = _runtime(graph, bay)
    probe = _probe(runtime, state, _result(now, None), now)
    assert probe["status"] == po.STATUS_NO_OBSERVATION
    assert probe["clear"] is False


def test_a_reused_old_scan_keeps_its_scan_age(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    old = _scan(now - 2.0)
    runtime = _runtime(graph, bay)
    probe = _probe(runtime, state, _result(now, old), now)
    assert probe["status"] == po.STATUS_STALE
    assert probe["age_s"] >= 1.9
    # The wrapper result is fresh, but the scan itself is old.
    assert probe["stamp"] == pytest.approx(now - 2.0)


def test_invalid_scan_timestamps_are_not_clear(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    for stamp in (None, float("nan"), float("inf"), now + 5.0):
        runtime = _runtime(graph, bay)
        scan = SimpleNamespace(
            timestamp=stamp, angle_min_rad=-math.pi / 2,
            angle_increment_rad=0.01, ranges_m=(math.inf,) * 315,
            max_range_m=80.0)
        probe = _probe(runtime, state, _result(now, scan), now)
        assert probe["clear"] is False
        assert probe["status"] == po.STATUS_INVALID


def test_a_bay_outside_the_scan_coverage_is_not_clear(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    runtime = _runtime(graph, bay)
    # The bay is ~20 m ahead; a 5 m scan cannot cover it.
    probe = _probe(runtime, state, _result(now, _scan(now, max_range=5.0)), now)
    assert probe["status"] == po.STATUS_UNCOVERED
    assert probe["clear"] is False


def test_a_valid_empty_scan_that_covers_the_bay_is_clear(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    runtime = _runtime(graph, bay)
    probe = _probe(runtime, state, _result(now, _scan(now)), now)
    assert probe["status"] == po.STATUS_CLEAR
    assert probe["clear"] is True
    assert probe["coverage"]["fraction"] >= po.MIN_COVERAGE_FRACTION


def test_the_webots_negative_angle_increment_is_a_valid_scan(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    runtime = _runtime(graph, bay)
    # The Webots adapter uses a positive angle_min and a negative increment.
    scan = _scan(now, angle_min=math.pi / 2, increment=-0.01)
    probe = _probe(runtime, state, _result(now, scan), now)
    assert probe["status"] == po.STATUS_CLEAR
    assert probe["clear"] is True


def test_a_return_inside_the_bay_is_occupied(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    scan = _scan(now)
    # Aim one beam at the bay centre.
    vehicle = po._vehicle_frame((state.position[0], state.position[1],
                                 state.heading_rad), [bay.bay_center])[0]
    distance, bearing = po._sensor_frame(scan, vehicle)
    index = round((bearing - scan.angle_min_rad) / scan.angle_increment_rad)
    ranges = list(scan.ranges_m)
    ranges[index] = distance
    scan = _scan(now, ranges=tuple(ranges))
    runtime = _runtime(graph, bay)
    probe = _probe(runtime, state, _result(now, scan), now)
    assert probe["status"] == po.STATUS_OCCUPIED
    assert probe["clear"] is False


def test_fault_injection_is_opt_in_and_recorded(graph_bay):
    graph, bay = graph_bay
    policy = _confirm_policy(graph, bay)
    now = 10.0
    state = _state(policy, policy.confirm_station, now)
    ignored = _runtime(graph, bay, environ={
        "GROUP2_VISION_NAV_OCCUPANCY_FAULT": "no_scan"})
    assert ignored.occupancy_fault == "none"
    probe = _probe(ignored, state, _result(now, _scan(now)), now)
    assert probe["status"] == po.STATUS_CLEAR
    active = _runtime(graph, bay, environ={
        "GROUP2_VISION_NAV_TEST_FAULTS": "1",
        "GROUP2_VISION_NAV_OCCUPANCY_FAULT": "no_scan"})
    assert active.occupancy_fault == "no_scan"
    probe = _probe(active, state, _result(now, _scan(now)), now)
    assert probe["status"] == po.STATUS_NO_OBSERVATION
    assert probe["clear"] is False


def _walk(policy, clock, *, stop_station=None):
    """Drive the policy along its own path; return the final phase."""
    station = policy.takeover_station
    now = 0.0
    while now < 60.0:
        state = _state(policy, station, now)
        clock["t"] = now
        clock["station"] = station
        policy.update(vehicle_state=state, lane=None, vision_path=(),
                      vision_valid=False, vision_reason="test",
                      observation_stamp=now)
        if policy.phase in (pp.PHASE_FAILED, pp.PHASE_COMPLETE):
            return policy.phase
        if stop_station is not None and station >= stop_station:
            now += 0.05
            continue
        station = min(station + 0.08, policy.final_station)
        now += 0.0625


def test_confirm_never_releases_without_a_usable_observation(graph_bay):
    graph, bay = graph_bay
    clock = {"t": 0.0}
    policy = _confirm_policy(graph, bay)
    phase = _walk(policy, clock, stop_station=policy.confirm_station)
    assert phase == pp.PHASE_FAILED
    assert policy.failure["reason"] == pp.STOP_OCCUPANCY_UNAVAILABLE
    # Evidence must stay strict JSON: an unavailable stamp is null, not inf.
    assert policy.failure["detail"]["age_s"] is None


def test_confirm_releases_only_after_a_fresh_covered_clear_observation(graph_bay):
    graph, bay = graph_bay
    clock = {"t": 0.0}
    policy = pp.ParkingPolicy(
        None, bay, _lane_world(graph, bay),
        occupancy_probe=lambda: {"clear": True, "status": "clear",
                                 "stamp": clock["t"]})
    phase = _walk(policy, clock)
    assert phase == pp.PHASE_COMPLETE
    assert policy.completed is True


def test_execute_stops_when_observation_is_lost_before_the_bay(graph_bay):
    graph, bay = graph_bay
    clock = {"t": 0.0}
    lose_at = {"value": None}

    def probe():
        threshold = lose_at["value"]
        if threshold is not None and clock.get("station", 0.0) >= threshold:
            return {"clear": False, "status": "no_observation",
                    "reason": "range_scan_missing", "stamp": None}
        return {"clear": True, "status": "clear", "stamp": clock["t"]}

    policy = pp.ParkingPolicy(None, bay, _lane_world(graph, bay),
                              occupancy_probe=probe)
    # Lose the observation shortly after execution starts, still before the
    # ego is committed into the bay.
    lose_at["value"] = policy.entry_station + 1.0
    phase = _walk(policy, clock)
    assert phase == pp.PHASE_FAILED
    assert policy.failure["reason"] == pp.STOP_OBSERVATION_LOST
    assert policy.completed is False
