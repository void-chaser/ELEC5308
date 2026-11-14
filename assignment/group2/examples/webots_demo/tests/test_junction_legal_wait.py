"""Issue #49 item 5: legal traffic waiting must not consume the stage budget.

A red light or an in-path obstacle can hold the vehicle for longer than the
connector's declared 20 s execution budget. That wait is not a connector
failure, so the driving-phase clock pauses. A visual-reacquire bound and an
operator STOP are deliberately NOT paused: waiting may never extend a visual
handover failure or clear a latched STOP.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_config
import junction_plan
import junction_policy
import junction_sim


@pytest.fixture(scope="module")
def route():
    graph, source, sha = junction_plan.load_graph()
    spec = junction_config.route_spec("j-straight")
    plan = junction_plan.build_plan(graph, spec, route_epoch=1,
                                    graph_source=source, graph_sha256=sha)
    lane_ids = set()
    for segment in plan.segments:
        lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
    lane_world = {lane: junction_plan.lane_world_points(graph, lane)
                  for lane in sorted(lane_ids)}
    return plan, lane_world


def _policy(route):
    plan, lane_world = route
    return plan, junction_policy.JunctionDrivePolicy(plan, lane_world)


def _state(plan, station, timestamp, speed=0.0):
    x, y, heading = junction_sim.route_pose(plan, station)
    return junction_sim.SimVehicle(x, y, heading, speed, timestamp).state()


def _update(policy, plan, station, timestamp, *, vision_valid=True, speed=0.0,
            legal_wait=False, reasons=()):
    state = _state(plan, station, timestamp, speed)
    lane_id, _region = policy.expected_lane_for_state()
    lane = junction_sim.vision_for_state(state, policy.lane_world[lane_id])
    policy.set_drive_context(detections=(), range_scan=None, stamp=timestamp,
                             is_fresh=True, legal_wait=legal_wait,
                             hold_reasons=reasons)
    return policy.update(
        vehicle_state=state,
        lane=lane,
        vision_path=lane.centreline,
        vision_valid=vision_valid,
        vision_reason="test",
        observation_stamp=timestamp,
    )


def _enter_traverse(policy, plan, start=2.0):
    # Approach window starts 20 m before the connector entry (entry 127 m).
    _update(policy, plan, 108.0, start)
    _update(policy, plan, 125.0, start + 0.1)
    assert policy.phase == junction_policy.PHASE_JUNCTION_TRAVERSE


def test_legal_wait_pauses_the_traverse_clock_and_keeps_the_connector(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    latched = policy.latched
    connector_id = latched.connector_id
    exit_lane = latched.exit_lane_id
    epoch = policy.plan.route_epoch

    timestamp = 2.1
    # 30 s of held clock in 0.1 s steps: more than the declared 20 s budget.
    for _ in range(300):
        timestamp += 0.1
        policy.note_legal_wait(held=True, dt_s=0.1,
                               reasons=("traffic_light",), now_s=timestamp)
        _update(policy, plan, 130.0, timestamp, legal_wait=True,
                reasons=("traffic_light",))

    assert policy.failure is None
    assert policy.phase == junction_policy.PHASE_JUNCTION_TRAVERSE
    assert policy.legal_wait_total_s == pytest.approx(30.0, abs=1e-6)
    assert policy.latched.connector_id == connector_id
    assert policy.latched.exit_lane_id == exit_lane
    assert policy.plan.route_epoch == epoch
    assert policy.events[-1]["event"] == "legal_wait_started"


def test_without_a_legal_wait_a_moving_traverse_still_fails(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    timestamp = 2.1
    for _ in range(210):
        timestamp += 0.1
        _update(policy, plan, 130.0, timestamp, speed=5.0)
    assert policy.failure is not None
    assert policy.failure["reason"] == junction_policy.STOP_TRAVERSE_TIMEOUT


def test_unknown_stationary_stall_is_bounded(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    timestamp = 2.1
    for _ in range(90):
        timestamp += 0.1
        _update(policy, plan, 130.0, timestamp, speed=0.0)
    assert policy.failure is not None
    assert policy.failure["reason"] == junction_policy.STOP_TRAVERSE_STALLED_UNKNOWN
    assert policy.failure["detail"]["unknown_wait_s"] == pytest.approx(8.0, abs=0.3)


def test_a_short_creep_does_not_reset_the_unknown_budget(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    timestamp = 2.1
    for _ in range(40):
        timestamp += 0.1
        _update(policy, plan, 130.0, timestamp, speed=0.0)
    assert policy.failure is None
    timestamp += 0.1
    _update(policy, plan, 130.0, timestamp, speed=5.0)
    for _ in range(50):
        timestamp += 0.1
        _update(policy, plan, 130.0, timestamp, speed=0.0)
    assert policy.failure is not None
    assert policy.failure["reason"] == junction_policy.STOP_TRAVERSE_STALLED_UNKNOWN
    assert policy.failure["detail"]["unknown_wait_s"] > 8.0


def test_legal_wait_budget_is_cumulative_and_bounded(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    timestamp = 2.1
    for _ in range(310):
        timestamp += 0.1
        policy.note_legal_wait(held=True, dt_s=0.1,
                               reasons=("traffic_light",), now_s=timestamp)
        _update(policy, plan, 130.0, timestamp, speed=0.0,
                legal_wait=True, reasons=("traffic_light",))
    assert policy.failure is None
    for _ in range(310):
        timestamp += 0.1
        policy.note_legal_wait(held=True, dt_s=0.1,
                               reasons=("traffic_light",), now_s=timestamp)
        _update(policy, plan, 130.0, timestamp, speed=0.0,
                legal_wait=True, reasons=("traffic_light",))
    assert policy.failure is not None
    assert policy.failure["reason"] == junction_policy.STOP_TRAVERSE_TIMEOUT
    assert policy.failure["detail"]["legal_wait_s"] > 60.0


def test_reacquire_is_never_extended_by_waiting(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    # Past the connector exit + 2 m confirm distance enters LANE_REACQUIRE.
    _update(policy, plan, 175.5, 2.2, vision_valid=False)
    assert policy.phase == junction_policy.PHASE_LANE_REACQUIRE
    timestamp = 2.2
    for _ in range(80):
        timestamp += 0.1
        policy.note_legal_wait(held=True, dt_s=0.1,
                               reasons=("obstacle",), now_s=timestamp)
        _update(policy, plan, 175.5, timestamp, vision_valid=False,
                legal_wait=True, reasons=("obstacle",))
    assert policy.failure is not None
    assert policy.failure["reason"] == junction_policy.STOP_REACQUIRE_TIMEOUT


def test_operator_stop_stays_latched_through_a_wait(route):
    plan, policy = _policy(route)
    _enter_traverse(policy, plan)
    policy.request_stop(junction_policy.STOP_OPERATOR, now_s=2.2)
    phase_started = policy.phase_started_s
    policy.note_legal_wait(held=True, dt_s=5.0, reasons=("traffic_light",), now_s=7.2)
    assert policy.phase == junction_policy.PHASE_STOP
    assert policy.stop_latched is True
    assert policy.phase_started_s == phase_started
    assert policy.legal_wait_total_s == 0.0
