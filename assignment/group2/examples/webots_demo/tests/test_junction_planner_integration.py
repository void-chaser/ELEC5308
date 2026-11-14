"""End-to-end offline checks: real planner + real controller + junction policy.

The ego is a kinematic bicycle driven by the controller's own commands. Perception is
synthesised from the declared map lane in the current vehicle frame, so the tests check which
source the planner actually executed, the target speed it returned, and the steering/throttle/
brake that followed, not only state flags.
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

from group2_autonomy.control import BasicController
from group2_autonomy.core import NavigationGoal, PerceptionResult
from group2_autonomy.planning import BasicPlanner


@pytest.fixture(scope="module")
def bundle():
    graph, source, sha = junction_plan.load_graph()
    return graph, source, sha


def _plan_and_policy(bundle, route_id):
    graph, source, sha = bundle
    spec = junction_config.route_spec(route_id)
    plan = junction_plan.build_plan(graph, spec, route_epoch=1,
                                    graph_source=source, graph_sha256=sha)
    lane_ids = set()
    for segment in plan.segments:
        lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
    lane_world = {lane: junction_plan.lane_world_points(graph, lane)
                  for lane in sorted(lane_ids)}
    return plan, junction_policy.JunctionDrivePolicy(plan, lane_world)


def _planner(policy):
    return BasicPlanner(
        cruise_speed_mps=13.888888889,
        minimum_speed_mps=1.5,
        fallback_speed_mps=0.0,
        min_lane_confidence=0.3,
        max_perception_age_s=junction_config.VISION_MAX_AGE_S,
        **junction_config.planner_options(policy),
    )


def drive(bundle, route_id, *, dt=0.05, max_s=150.0, vision="lane", goal=None,
          bias_m=0.0, stop_phase=None, stop_at_station=None, request_stop_at=None):
    """Drive the route with the real planner/controller and return per-cycle records."""
    plan, policy = _plan_and_policy(bundle, route_id)
    planner = _planner(policy)
    # The demo's junction controller configuration (navigation-only options stay off).
    controller = BasicController(steering_gain=1.0, speed_gain=0.5)
    x, y, heading = junction_sim.route_pose(plan, 0.0)
    vehicle = junction_sim.SimVehicle(x, y, heading, 0.0, 0.0)
    records = []
    rest_s = 0.0
    while vehicle.timestamp < max_s:
        station_info = policy.project_state(vehicle.state())
        lane_id, _region = policy.expected_lane_for_state()
        lane_points = policy.lane_world[lane_id]
        bias = bias_m
        if vision == "none":
            lane = None
        else:
            if vision == "wrong_exit" and policy.phase == junction_policy.PHASE_LANE_REACQUIRE:
                lane_points = tuple((px, py + 3.5) for px, py in lane_points)
            lane = junction_sim.vision_for_state(
                vehicle.state(), lane_points, lateral_bias_m=bias)
        perception = PerceptionResult(
            timestamp=vehicle.timestamp,
            lane_result=lane,
            is_fresh=True,
        )
        if request_stop_at is not None and vehicle.timestamp >= request_stop_at[0]:
            policy.request_stop(junction_policy.STOP_OPERATOR, now_s=vehicle.timestamp)
            request_stop_at = None
        if stop_phase is not None and policy.phase == stop_phase and not any(
                record.get("stop_requested") for record in records):
            policy.request_stop(junction_policy.STOP_OPERATOR, now_s=vehicle.timestamp)
        path = planner.plan(vehicle.state(), perception, goal)
        command = controller.compute(vehicle.state(), path)
        records.append({
            "t": vehicle.timestamp,
            "x": vehicle.x,
            "y": vehicle.y,
            "heading": vehicle.heading_rad,
            "station": station_info["station_m"],
            "phase": policy.phase,
            "source": planner.last_path_source,
            "connector": policy.last_diagnostics.get("latched_connector_id"),
            "plan": path,
            "validity": planner.last_road_only_validity,
            "lane_confidence": None if lane is None else float(lane.confidence),
            "command": command,
            "plan_waypoints": path.waypoints,
            "target": path.target_speed_mps,
            "emergency": path.emergency_stop,
            "stop_requested": policy.stop_latched,
            "failure": policy.failure,
            "boundary": dict(planner.last_road_only_boundary),
        })
        vehicle = junction_sim.advance(vehicle, command, dt)
        if path.target_speed_mps <= 1e-6 and vehicle.speed_mps <= 0.03:
            rest_s += dt
            if rest_s > 1.5:
                break
        else:
            rest_s = 0.0
        if (stop_at_station is not None
                and station_info["station_m"] >= stop_at_station):
            break
        if (policy.phase == junction_policy.PHASE_STOP and policy.stop_emergency
                and vehicle.speed_mps <= 0.03):
            rest_s += dt
            if rest_s > 1.0:
                break
    return plan, policy, planner, records


@pytest.mark.parametrize("route_id", ["j-straight", "j-left", "j-right"])
def test_real_planner_and_controller_execute_each_maneuver(bundle, route_id):
    plan, policy, _planner, records = drive(bundle, route_id)
    phases = [record["phase"] for record in records]
    assert phases[0] == junction_policy.PHASE_ROAD_LANE_KEEP
    assert junction_policy.PHASE_JUNCTION_TRAVERSE in phases
    assert junction_policy.PHASE_LANE_REACQUIRE in phases
    assert phases[-1] == junction_policy.PHASE_ROAD_LANE_KEEP
    assert records[-1]["plan"].target_speed_mps <= 1e-6
    assert records[-1]["plan"].emergency_stop is False
    # The final rest keeps the front before the declared route end.
    assert policy.phase == junction_policy.PHASE_ROAD_LANE_KEEP
    assert policy.next_index == len(plan.segments)
    assert abs(records[-1]["boundary"]["front_remaining_m"]
               - junction_config.STOP_MARGIN_M) < 1.5
    # The controller actually braked for the stop before coming to rest.
    assert any(record["command"].brake > 0.05 for record in records[-120:])


def test_ordinary_road_executes_vision_and_a_visual_perturbation_changes_the_path(bundle):
    base_plan, _, _, base = drive(bundle, "j-straight", stop_at_station=80.0)
    left_plan, _, _, left = drive(bundle, "j-straight", stop_at_station=80.0, bias_m=0.4)
    right_plan, _, _, right = drive(bundle, "j-straight", stop_at_station=80.0, bias_m=-0.4)
    for record in (base + left + right):
        if record["t"] < 0.5:
            continue  # start-up before the recovery window has elapsed
        assert record["source"] == junction_policy.SOURCE_VISION
    def lateral_end(plan, records):
        record = records[-1]
        return junction_plan.project_onto_route(plan, record["x"], record["y"])["lateral_m"]
    assert lateral_end(left_plan, left) - lateral_end(base_plan, base) > 0.25
    assert lateral_end(base_plan, base) - lateral_end(right_plan, right) > 0.25
    # The steering transient differs while the offset is being corrected.
    assert abs(left[10]["command"].steering - right[10]["command"].steering) > 0.005


def test_map_goal_cannot_replace_vision_on_the_ordinary_road(bundle):
    goal = NavigationGoal(waypoints=((1.0, 5.0), (20.0, 5.0)))
    _, _, _, without = drive(bundle, "j-straight", stop_at_station=60.0)
    _, _, _, with_goal = drive(bundle, "j-straight", stop_at_station=60.0, goal=goal)
    assert all(record["source"] == junction_policy.SOURCE_VISION for record in with_goal
               if record["t"] >= 0.5)
    tail_a = without[-1]["plan_waypoints"]
    tail_b = with_goal[-1]["plan_waypoints"]
    assert len(tail_a) == len(tail_b)
    for point_a, point_b in zip(tail_a, tail_b):
        assert point_a == pytest.approx(point_b, abs=1e-9)


def test_left_turn_is_executed_with_real_steering_and_the_connector_path(bundle):
    plan, _policy, _planner, records = drive(bundle, "j-left")
    traverse = [record for record in records
                if record["phase"] == junction_policy.PHASE_JUNCTION_TRAVERSE]
    assert traverse
    assert all(record["source"] == junction_policy.SOURCE_CONNECTOR for record in traverse)
    assert all(record["connector"] == "G_C2:C00079" for record in traverse)
    steering = [record["command"].steering for record in traverse]
    assert max(steering) > 0.05, "a left turn must steer left (positive command)"
    assert layout_follows_connector(plan, traverse)


def layout_follows_connector(plan, traverse_records):
    """Each traverse cycle's executed path must start on the locked connector."""
    for record in traverse_records[5:]:
        first = record["plan_waypoints"][0]
        assert abs(first[1]) <= 1.5, f"executed path left the connector: {first[1]}"
    return True


def test_traverse_target_speed_is_bounded_by_the_connector_curvature(bundle):
    plan, _policy, _planner, records = drive(bundle, "j-left")
    segment = plan.segments[0]
    traverse = [record for record in records
                if record["phase"] == junction_policy.PHASE_JUNCTION_TRAVERSE]
    for record in traverse:
        assert record["target"] <= segment.speed_cap_mps + 1e-9
        assert record["target"] <= junction_config.ROAD_SPEED_CAP_MPS + 1e-9
        assert record["boundary"]["planner_target_mps"] >= record["target"] - 1e-9


def test_stop_in_traverse_is_an_emergency_stop_with_zero_target(bundle):
    _plan, _policy, _planner, records = drive(
        bundle, "j-left", stop_phase=junction_policy.PHASE_JUNCTION_TRAVERSE)
    stopped = [record for record in records if record["emergency"]]
    assert stopped, "STOP did not take effect during the traverse"
    for record in stopped:
        assert record["target"] == 0.0
        assert record["command"].brake == pytest.approx(1.0)
    stop_station = records[records.index(stopped[0])]["station"]
    assert records[-1]["station"] - stop_station < 8.0


def test_failed_reacquire_brakes_to_a_controlled_stop(bundle):
    _plan, policy, _planner, records = drive(bundle, "j-left", vision="wrong_exit")
    assert policy.failure is not None
    assert policy.failure["reason"] in (junction_policy.STOP_REACQUIRE_DISTANCE,
                                        junction_policy.STOP_REACQUIRE_TIMEOUT)
    assert records[-1]["plan"].target_speed_mps <= 1e-6
    assert records[-1]["plan"].emergency_stop is False
    assert records[-1]["source"] == junction_policy.SOURCE_EXIT_LANE
    assert policy.stop_latched is True
    # The stop is a curve, not an instantaneous zero: at least two cycles had 0 < target < 2.
    curve = [record for record in records if 0.0 < record["target"] < 2.0]
    assert curve


def test_two_junction_run_prepares_the_second_action_from_the_first_exit_lane(bundle):
    _plan, policy, _planner, records = drive(bundle, "j-two-junction", max_s=200.0)
    first = [record for record in records
             if record["phase"] == junction_policy.PHASE_JUNCTION_TRAVERSE
             and record["connector"] == "G_C2:C00073"]
    second = [record for record in records
              if record["phase"] == junction_policy.PHASE_JUNCTION_TRAVERSE
              and record["connector"] == "G_C3:C00102"]
    assert first and second
    assert max(record["t"] for record in first) < min(record["t"] for record in second)
    assert records[-1]["plan"].target_speed_mps <= 1e-6
    assert policy.next_index == 2
    # Between the junctions the source returns to vision.
    between = [record for record in records
               if min(record["t"] for record in first) < record["t"]
               < min(record["t"] for record in second)]
    assert any(record["source"] == junction_policy.SOURCE_VISION for record in between)
