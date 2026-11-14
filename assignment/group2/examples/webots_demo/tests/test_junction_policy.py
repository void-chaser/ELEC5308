"""Offline checks for the junction phase policy and its bounded handover.

The ego is advanced along the route by arc length (no controller), so these tests isolate the
decision function: which source each phase executes, when the connector is latched, when vision
is rejected, and which failure reason stops the run. The planner/controller wiring is covered
separately in test_junction_planner_integration.py.
"""
from __future__ import annotations

import dataclasses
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

import junction_config
import junction_plan
import junction_policy
import junction_sim


@pytest.fixture(scope="module")
def bundle():
    graph, source, sha = junction_plan.load_graph()
    return graph, source, sha


def make_plan(bundle, route_id, epoch=1):
    graph, source, sha = bundle
    spec = junction_config.route_spec(route_id)
    return junction_plan.build_plan(graph, spec, route_epoch=epoch,
                                    graph_source=source, graph_sha256=sha)


def make_policy(bundle, plan):
    graph = bundle[0]
    lane_ids = set()
    for segment in plan.segments:
        lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
    lane_world = {lane: junction_plan.lane_world_points(graph, lane)
                  for lane in sorted(lane_ids)}
    return junction_policy.JunctionDrivePolicy(plan, lane_world)


def _lane_points(policy, lane_id):
    return policy.lane_world[lane_id]


def simulate(bundle, route_id, *, vision="aligned", speed=4.0, dt=0.05, max_s=120.0,
             ego_offset_m=None, stop_when=None, replacement=None,
             patch_latched_epoch=None):
    """Drive the policy along the route and return the per-cycle records."""
    plan = make_plan(bundle, route_id)
    policy = make_policy(bundle, plan)
    station = 0.0
    t = 0.0
    records = []
    replaced = False
    while t < max_s:
        x, y, heading = junction_sim.route_pose(plan, station)
        if ego_offset_m is not None:
            offset = ego_offset_m(station)
            # positive = vehicle left of the route tangent
            x += -math.sin(heading) * offset
            y += math.cos(heading) * offset
        state = junction_sim.SimVehicle(x, y, heading, speed, t).state()
        lane_id, _region = policy.expected_lane_for_state()
        valid = True
        lane_points = _lane_points(policy, lane_id)
        if vision == "none_in_traverse" and policy.phase == junction_policy.PHASE_JUNCTION_TRAVERSE:
            valid = False
        if vision == "wrong_exit" and policy.phase == junction_policy.PHASE_LANE_REACQUIRE:
            lane_points = tuple((px, py + 3.5) for px, py in lane_points)
        if (vision == "invalid_after_reacquire"
                and policy.phase == junction_policy.PHASE_LANE_REACQUIRE):
            valid = False
        vision_path = ()
        if valid:
            vision_path = junction_sim.lane_ahead_local(state, lane_points, extent_m=24.0)
            if vision == "starts_at_7m":
                # The real corridor model's nearest metric point is about 7 m ahead.
                vision_path = tuple(point for point in vision_path if point[0] >= 7.0)
        if stop_when is not None:
            stop_when(policy, t)
        if replacement is not None and not replaced:
            accepted = policy.replace_plan(replacement, now_s=t)
            replaced = True
            records.append({"t": t, "replacement_accepted": accepted})
        if patch_latched_epoch is not None and policy.phase == (
                junction_policy.PHASE_JUNCTION_TRAVERSE) and not any(
                    record.get("epoch_patched") for record in records):
            policy.latched = dataclasses.replace(policy.latched,
                                                 route_epoch=patch_latched_epoch)
            records.append({"t": t, "epoch_patched": True})
        decision = policy.update(
            vehicle_state=state,
            lane=None,
            vision_path=vision_path,
            vision_valid=valid,
            vision_reason="valid" if valid else "invalid",
            observation_stamp=t,
        )
        records.append({
            "t": t,
            "station": station,
            "phase": decision.phase,
            "source": decision.path_source,
            "connector": policy.last_diagnostics.get("latched_connector_id"),
            "junction": policy.last_diagnostics.get("latched_junction_id"),
            "action": policy.last_diagnostics.get("latched_action"),
            "stop": decision.stop,
            "stop_reason": decision.stop_reason,
            "emergency": decision.emergency,
            "speed_cap": decision.speed_cap_mps,
            "epoch": policy.last_diagnostics.get("route_epoch"),
        })
        if decision.stop:
            speed = max(0.0, speed - 2.5 * dt)
            if speed <= 0.0:
                break
        else:
            cap = decision.speed_cap_mps if decision.speed_cap_mps is not None else 5.0
            speed = max(1.0, min(speed, cap)) if speed > 1.0 else speed
        station = min(station + speed * dt, plan.goal_station_m)
        t += dt
        if station >= plan.goal_station_m and policy.phase == junction_policy.PHASE_STOP:
            break
    return plan, policy, records


def _phase_changes(records):
    changes = []
    previous = None
    for record in records:
        if record.get("phase") != previous:
            changes.append((record.get("phase"), record.get("station")))
            previous = record.get("phase")
    return changes


def _traverse(records, connector_id=None):
    return [record for record in records
            if record.get("phase") == junction_policy.PHASE_JUNCTION_TRAVERSE
            and (connector_id is None or record.get("connector") == connector_id)]


@pytest.mark.parametrize("route_id,connector,action,exit_lane", [
    ("j-straight", "G_C2:C00073", "straight", "G_V_C_2_3:F0"),
    ("j-left", "G_C2:C00079", "left", "G_H_2_B_C:B2"),
    ("j-right", "G_C2:C00074", "right", "G_H_2_C_D:F0"),
])
def test_each_maneuver_executes_only_its_declared_connector_then_returns_to_vision(
        bundle, route_id, connector, action, exit_lane):
    plan, policy, records = simulate(bundle, route_id)
    phases = [record["phase"] for record in records]
    assert junction_policy.PHASE_JUNCTION_APPROACH in phases
    assert junction_policy.PHASE_JUNCTION_TRAVERSE in phases
    assert junction_policy.PHASE_LANE_REACQUIRE in phases
    traverse = _traverse(records)
    assert traverse, "route never traversed the junction"
    for record in traverse:
        assert record["source"] == junction_policy.SOURCE_CONNECTOR
        assert record["connector"] == connector
        assert record["action"] == action
    after = records[phases.index(junction_policy.PHASE_LANE_REACQUIRE):]
    assert any(record["phase"] == junction_policy.PHASE_ROAD_LANE_KEEP
               and record["source"] == junction_policy.SOURCE_VISION for record in after)
    assert policy.next_index == len(plan.segments)


def test_ordinary_road_is_vision_only_and_map_control_starts_inside_the_bounded_window(bundle):
    plan, _policy, records = simulate(bundle, "j-left")
    entry = plan.segments[0].entry_station_m
    for record in records:
        if record["phase"] in (junction_policy.PHASE_ROAD_LANE_KEEP,
                               junction_policy.PHASE_JUNCTION_APPROACH):
            assert record["source"] == junction_policy.SOURCE_VISION
    first_traverse = _traverse(records)[0]
    # Map control never starts before the declared window, and never later than the
    # handover-latest bound; inside the window it starts only at the station boundary or
    # when the visual lane expires.
    assert first_traverse["station"] >= entry - junction_config.APPROACH_START_M - 0.5
    assert first_traverse["station"] <= entry + junction_config.HANDOVER_LATEST_M + 0.5


def test_high_confidence_incoming_lane_does_not_block_the_selected_turn(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", vision="aligned")
    traverse = _traverse(records)
    assert traverse
    # Vision stayed valid and aligned with the incoming lane for the whole traverse; the
    # decision still used the locked connector.
    assert all(record["source"] == junction_policy.SOURCE_CONNECTOR for record in traverse)
    assert all(record["connector"] == "G_C2:C00079" for record in traverse)


def test_connector_is_executed_when_the_visual_lane_disappears(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", vision="none_in_traverse")
    traverse = _traverse(records)
    assert traverse
    assert not any(record["stop"] for record in traverse)
    assert all(record["source"] == junction_policy.SOURCE_CONNECTOR for record in traverse)


def test_confident_but_wrong_exit_lane_is_never_handed_back_early(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", vision="wrong_exit", speed=4.0)
    reacquire = [record for record in records
                 if record["phase"] == junction_policy.PHASE_LANE_REACQUIRE]
    assert reacquire
    assert all(record["source"] == junction_policy.SOURCE_EXIT_LANE for record in reacquire)
    final = records[-1]
    assert final["stop"] is True
    assert final["stop_reason"] in (junction_policy.STOP_REACQUIRE_DISTANCE,
                                    junction_policy.STOP_REACQUIRE_TIMEOUT)


def test_reacquire_distance_bound_stops_the_run(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", vision="wrong_exit", speed=4.0)
    assert records[-1]["stop_reason"] == junction_policy.STOP_REACQUIRE_DISTANCE


def test_reacquire_time_bound_stops_the_run(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", vision="wrong_exit", speed=2.8)
    assert records[-1]["stop_reason"] == junction_policy.STOP_REACQUIRE_TIMEOUT


def test_reacquire_accepts_a_model_centreline_that_starts_about_seven_metres_ahead(bundle):
    """Regression: a fixed 5 m sample is outside the model's own observed range."""
    _plan, policy, records = simulate(bundle, "j-straight", vision="starts_at_7m")
    assert any(record.get("phase") == junction_policy.PHASE_LANE_REACQUIRE
               for record in records)
    assert records[-1]["phase"] == junction_policy.PHASE_ROAD_LANE_KEEP
    assert records[-1]["source"] == junction_policy.SOURCE_VISION
    assert policy.next_index == 1
    assert policy.failure is None


def test_stable_aligned_vision_is_handed_back_and_the_source_does_not_flap(bundle):
    _plan, _policy, records = simulate(bundle, "j-left")
    handover_index = next(index for index, record in enumerate(records)
                          if record.get("phase") == junction_policy.PHASE_ROAD_LANE_KEEP
                          and index > 0
                          and records[index - 1].get("phase")
                          == junction_policy.PHASE_LANE_REACQUIRE)
    after = records[handover_index:]
    assert after
    assert all(record["source"] == junction_policy.SOURCE_VISION for record in after)
    assert not any(record["phase"] in (junction_policy.PHASE_JUNCTION_APPROACH,
                                       junction_policy.PHASE_JUNCTION_TRAVERSE,
                                       junction_policy.PHASE_LANE_REACQUIRE)
                   for record in after)


def test_two_junctions_do_not_carry_the_previous_connector_state(bundle):
    _plan, policy, records = simulate(bundle, "j-two-junction")
    first = _traverse(records, "G_C2:C00073")
    second = _traverse(records, "G_C3:C00102")
    assert first and second
    assert max(record["t"] for record in first) < min(record["t"] for record in second)
    assert all(record["junction"] == "G_C2" for record in first)
    assert all(record["junction"] == "G_C3" for record in second)
    # The first handover must complete before the second approach begins.
    first_handover = next(record["t"] for record in records
                          if record["phase"] == junction_policy.PHASE_ROAD_LANE_KEEP
                          and record["t"] > first[0]["t"])
    second_approach = min(record["t"] for record in records
                          if record["phase"] == junction_policy.PHASE_JUNCTION_APPROACH
                          and record["t"] > first_handover)
    assert first_handover < second_approach
    assert policy.next_index == 2


def test_stale_route_epoch_in_the_latched_connector_stops_the_run(bundle):
    _plan, _policy, records = simulate(bundle, "j-left", patch_latched_epoch=99)
    assert records[-1]["stop"] is True
    assert records[-1]["stop_reason"] == junction_policy.STOP_IDENTITY_MISMATCH


@pytest.mark.parametrize("target_phase", [
    junction_policy.PHASE_ROAD_LANE_KEEP,
    junction_policy.PHASE_JUNCTION_APPROACH,
    junction_policy.PHASE_JUNCTION_TRAVERSE,
    junction_policy.PHASE_LANE_REACQUIRE,
])
def test_operator_stop_is_effective_in_every_phase(bundle, target_phase):
    requested = {"done": False}

    def stop_when(policy, t):
        if not requested["done"] and policy.phase == target_phase:
            if target_phase == junction_policy.PHASE_ROAD_LANE_KEEP and t < 1.0:
                return
            policy.request_stop(junction_policy.STOP_OPERATOR, now_s=t)
            requested["done"] = True

    vision = "wrong_exit" if target_phase == junction_policy.PHASE_LANE_REACQUIRE else "aligned"
    _plan, policy, records = simulate(bundle, "j-left", vision=vision, stop_when=stop_when)
    assert requested["done"]
    stopped = [record for record in records if record.get("stop")]
    assert stopped
    assert stopped[0]["emergency"] is True
    assert stopped[0]["stop_reason"] == junction_policy.STOP_OPERATOR
    assert policy.phase == junction_policy.PHASE_STOP


def test_operator_stop_cannot_be_cleared_by_a_later_route_request(bundle):
    plan = make_plan(bundle, "j-straight")
    policy = make_policy(bundle, plan)
    policy.request_stop(junction_policy.STOP_OPERATOR, now_s=1.0)
    new_plan = make_plan(bundle, "j-right", epoch=2)
    assert policy.replace_plan(new_plan, now_s=2.0) is False
    assert policy.stop_latched is True


def test_route_replacement_is_refused_for_a_stale_epoch_or_a_different_start_lane(bundle):
    plan = make_plan(bundle, "j-straight")
    policy = make_policy(bundle, plan)
    x, y, heading = junction_sim.route_pose(plan, 10.0)
    state = junction_sim.SimVehicle(x, y, heading, 3.0, 1.0).state()
    decision = policy.update(vehicle_state=state, lane=None, vision_path=(),
                             vision_valid=True, vision_reason="valid",
                             observation_stamp=1.0)
    assert decision.path_source == junction_policy.SOURCE_VISION
    stale = make_plan(bundle, "j-right", epoch=1)
    assert policy.replace_plan(stale, now_s=2.0) is False
    other_lane = make_plan(bundle, "j-left", epoch=2)
    assert policy.replace_plan(other_lane, now_s=2.0) is False
    same_lane = make_plan(bundle, "j-right", epoch=2)
    assert policy.replace_plan(same_lane, now_s=2.0) is True
    assert policy.plan.route_id == "j-right"
    assert policy.replacements


def test_handover_misalignment_fails_safe_instead_of_forcing_the_connector(bundle):
    def offset(station):
        entry = 127.0
        return 1.5 if entry - 12.0 <= station <= entry + 8.0 else 0.0

    _plan, _policy, records = simulate(bundle, "j-left", ego_offset_m=offset)
    assert not any(record.get("phase") == junction_policy.PHASE_JUNCTION_TRAVERSE
                   for record in records)
    assert records[-1]["stop"] is True
    assert records[-1]["stop_reason"] == junction_policy.STOP_HANDOVER_FAILED


def test_ordinary_road_vision_loss_is_not_replaced_by_map_following(bundle):
    """Before the bounded approach window, a lost lane is a planner stop, never the connector."""
    plan = make_plan(bundle, "j-left")
    policy = make_policy(bundle, plan)
    station = 0.0
    t = 0.0
    records = []
    while t < 60.0:
        x, y, heading = junction_sim.route_pose(plan, station)
        state = junction_sim.SimVehicle(x, y, heading, 3.0, t).state()
        valid = station < 100.0
        lane_id, _ = policy.expected_lane_for_state()
        vision_path = ()
        if valid:
            vision_path = junction_sim.lane_ahead_local(
                state, _lane_points(policy, lane_id), extent_m=24.0)
        decision = policy.update(vehicle_state=state, lane=None, vision_path=vision_path,
                                 vision_valid=valid, vision_reason="invalid",
                                 observation_stamp=t)
        records.append({"station": station, "phase": decision.phase,
                        "source": decision.path_source, "stop": decision.stop,
                        "stop_reason": decision.stop_reason})
        if decision.path_source != junction_policy.SOURCE_VISION:
            # The planner brakes to a stop on the last valid visual geometry.
            break
        station += 3.0 * 0.05
        t += 0.05
    assert records[-1]["source"] == junction_policy.SOURCE_NONE
    assert records[-1]["stop_reason"] == "vision_unavailable"
    assert all(record["source"] != junction_policy.SOURCE_CONNECTOR for record in records)
    assert policy.phase == junction_policy.PHASE_ROAD_LANE_KEEP
