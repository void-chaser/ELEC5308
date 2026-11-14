"""Checks for the junction run mode: configuration, request channel and demo wiring."""
from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
DEMO = CONTROLLER_DIR / "group2_demo.py"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_config
import junction_plan
import junction_policy
import junction_runtime
import junction_sim

from group2_autonomy.core import ControlCommand, LaneResult, PerceptionResult


@pytest.fixture(scope="module")
def graph_bundle():
    return junction_plan.load_graph()


def _runtime(graph_bundle, route_id="j-straight", request_path=None, epoch=1):
    graph, source, sha = graph_bundle
    return junction_runtime.JunctionRuntime(
        graph=graph, graph_source=source, graph_sha256=sha,
        route_id=route_id, route_epoch=epoch, request_path=request_path)


def test_mode_needs_both_the_argument_and_the_authorisation(monkeypatch):
    assert junction_config.resolve_run_mode(["junction_test"], {})["error"]
    assert junction_config.resolve_run_mode(
        [], {junction_config.AUTHORISATION_ENV: "1"})["junction"] is False
    ok = junction_config.resolve_run_mode(
        ["junction_test"], {junction_config.AUTHORISATION_ENV: "1"})
    assert ok["junction"] is True and ok["error"] is None
    both = junction_config.resolve_run_mode(
        ["junction_test", "road_only_test"],
        {junction_config.AUTHORISATION_ENV: "1"})
    assert both["error"]
    nav = junction_config.resolve_run_mode(
        ["junction_test", "navigation_guidance"],
        {junction_config.AUTHORISATION_ENV: "1"})
    assert nav["error"]


def test_runtime_manifest_records_the_plan_calibration_and_limits(graph_bundle):
    runtime = _runtime(graph_bundle, "j-two-junction")
    manifest = runtime.manifest()
    assert manifest["mode"] == "junction_test"
    assert manifest["route_id"] == "j-two-junction"
    assert [segment["connector_id"] for segment in manifest["plan"]["segments"]] == [
        "G_C2:C00073", "G_C3:C00102"]
    assert manifest["plan"]["segments"][0]["exit_lane_id"] == \
        manifest["plan"]["segments"][1]["entry_lane_id"]
    assert manifest["calibration_profiles"]
    assert manifest["limits"]["reacquire_max_distance_m"] == \
        junction_config.REACQUIRE_MAX_DISTANCE_M
    assert manifest["suppress_vision_on_reacquire"] is False


def test_start_validation_refuses_the_wrong_lane_or_a_past_start(graph_bundle):
    runtime = _runtime(graph_bundle, "j-left")
    plan = runtime.plan
    x, y, heading = junction_sim.route_pose(plan, 0.0)
    state = junction_sim.SimVehicle(x, y, heading, 0.0, 0.0).state()
    detail = runtime.validate_start(state)
    assert detail["start_lane_id"] == "G_V_C_1_2:F1"
    assert abs(detail["lateral_m"]) < 0.01
    # On the neighbouring lane: 3.5 m right of the route.
    wrong = junction_sim.SimVehicle(x + 3.5, y, heading, 0.0, 0.0).state()
    with pytest.raises(junction_runtime.JunctionRuntimeError, match="from the route start lane"):
        runtime.validate_start(wrong)
    x, y, heading = junction_sim.route_pose(plan, 20.0)
    past = junction_sim.SimVehicle(x, y, heading, 0.0, 0.0).state()
    with pytest.raises(junction_runtime.JunctionRuntimeError, match="past the declared route start"):
        runtime.validate_start(past)


def test_request_file_stop_latches_and_route_replacement_uses_a_higher_epoch(
        graph_bundle, tmp_path):
    request_path = tmp_path / "request.json"
    runtime = _runtime(graph_bundle, "j-straight", request_path=request_path)
    x, y, heading = junction_sim.route_pose(runtime.plan, 5.0)
    state = junction_sim.SimVehicle(x, y, heading, 2.0, 1.0)

    request_path.write_text(json.dumps({
        "request_id": "r2", "action": "navigate",
        "route_id": "j-right", "route_epoch": 2}), encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.plan.route_id == "j-right"
    assert runtime.plan.route_epoch == 2
    assert runtime.policy.plan.route_id == "j-right"

    state = junction_sim.SimVehicle(x, y, heading, 2.0, 2.0)
    request_path.write_text(json.dumps({
        "request_id": "r3", "action": "navigate",
        "route_id": "j-left", "route_epoch": 3}), encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.plan.route_id == "j-right"
    assert runtime.request_errors[-1]["reason"] == "replacement_refused"

    state = junction_sim.SimVehicle(x, y, heading, 2.0, 3.0)
    request_path.write_text(json.dumps({
        "request_id": "stop-1", "action": "stop",
        "route_id": None, "route_epoch": None}), encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.policy.stop_latched is True
    assert runtime.policy.stop_reason == junction_policy.STOP_OPERATOR


def test_stale_epoch_and_unknown_route_do_not_replace_the_plan(graph_bundle, tmp_path):
    request_path = tmp_path / "request.json"
    runtime = _runtime(graph_bundle, "j-straight", request_path=request_path)
    x, y, heading = junction_sim.route_pose(runtime.plan, 5.0)
    state = junction_sim.SimVehicle(x, y, heading, 2.0, 1.0)
    request_path.write_text(json.dumps({
        "request_id": "r1", "action": "navigate",
        "route_id": "j-right", "route_epoch": 1}), encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.plan.route_id == "j-straight"
    assert runtime.request_errors[-1]["reason"] == "stale_route_epoch"
    state = junction_sim.SimVehicle(x, y, heading, 2.0, 2.0)
    request_path.write_text(json.dumps({
        "request_id": "r2", "action": "navigate",
        "route_id": "NO_SUCH_ROUTE", "route_epoch": 2}), encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.plan.route_id == "j-straight"
    assert runtime.request_errors[-1]["reason"] == "invalid_request"
    assert runtime.policy.stop_latched is True


def test_invalid_request_file_latches_a_safe_stop(graph_bundle, tmp_path):
    request_path = tmp_path / "request.json"
    runtime = _runtime(graph_bundle, "j-straight", request_path=request_path)
    x, y, heading = junction_sim.route_pose(runtime.plan, 5.0)
    state = junction_sim.SimVehicle(x, y, heading, 2.0, 1.0)
    request_path.write_text("{not json", encoding="utf-8")
    runtime.poll(state.state())
    assert runtime.policy.stop_latched is True
    assert runtime.request_errors[-1]["reason"] == "invalid_request"


def test_perception_adapter_applies_the_validated_profile_only_on_its_lanes(graph_bundle):
    runtime = _runtime(graph_bundle, "j-straight")
    lane = LaneResult(centreline=((2.0, 1.0), (10.0, 1.0)), confidence=0.9)
    result = PerceptionResult(timestamp=3.0, lane_result=lane, is_fresh=True)
    calibrated = runtime.perception_adapter(None, result)
    assert calibrated.lane_result.centreline[0][1] == pytest.approx(
        1.0 - junction_config.APPROACH_CALIBRATION.bias_m, abs=1e-9)
    assert calibrated.timestamp == 3.0
    # The exit lane has no validated profile in this round: no correction is applied.
    exit_only = junction_config.calibration_for_lane("G_V_C_2_3:F0")
    assert exit_only is None
    uncalibrated = runtime.perception_adapter(None, PerceptionResult(
        timestamp=3.0, lane_result=lane, is_fresh=True))
    assert uncalibrated.lane_result is not None


def test_vision_suppression_marks_the_lane_unavailable_without_changing_the_timestamp(
        graph_bundle):
    runtime = _runtime(graph_bundle, "j-straight")
    runtime.policy.suppress_vision()
    lane = LaneResult(centreline=((2.0, 0.0), (10.0, 0.0)), confidence=0.9)
    result = PerceptionResult(timestamp=7.5, lane_result=lane, is_fresh=True)
    masked = runtime.perception_adapter(None, result)
    assert masked.timestamp == 7.5
    assert masked.is_fresh is True
    assert masked.lane_result is not None
    assert masked.lane_result.centreline == ()
    assert masked.lane_result.confidence == 0.0


def test_frame_record_carries_phase_source_identity_and_target(graph_bundle):
    runtime = _runtime(graph_bundle, "j-left")
    x, y, heading = junction_sim.route_pose(runtime.plan, 120.0)
    state = junction_sim.SimVehicle(x, y, heading, 3.0, 4.0).state()
    runtime.policy.project_state(state)
    lane = junction_sim.lane_result_from_points(((2.0, 0.0), (12.0, 0.0)))
    runtime.policy.update(vehicle_state=state, lane=lane, vision_path=lane.centreline,
                          vision_valid=True, vision_reason="valid", observation_stamp=4.0)
    path = type("Path", (), {"target_speed_mps": 3.2, "emergency_stop": False})()
    command = ControlCommand(steering=0.1, throttle=0.2, brake=0.0, timestamp=4.0)
    record = runtime.frame_record(state=state, path=path, command=command)
    assert record["driving_phase"] == junction_policy.PHASE_JUNCTION_APPROACH
    assert record["route_id"] == "j-left"
    assert record["route_epoch"] == 1
    assert record["junction_id"] == "G_C2"
    assert record["connector_id"] == "G_C2:C00079"
    assert record["action"] == "left"
    assert record["exit_lane_id"] == "G_H_2_B_C:B2"
    # The left approach F1 is not covered by the fitted F0 profile.
    assert record["calibration_profile"] is None
    assert record["planned_target_mps"] == 3.2
    assert record["command"]["steering"] == 0.1
    assert record["map_region"]["connector_id"] == "G_C2:C00079"

    # The profile is reported on the lane it was fitted on.
    straight = _runtime(graph_bundle, "j-straight")
    x, y, heading = junction_sim.route_pose(straight.plan, 60.0)
    state = junction_sim.SimVehicle(x, y, heading, 3.0, 4.0).state()
    straight.policy.project_state(state)
    straight.policy.update(vehicle_state=state, lane=lane, vision_path=lane.centreline,
                           vision_valid=True, vision_reason="valid", observation_stamp=4.0)
    record_f0 = straight.frame_record(state=state, path=path, command=command)
    assert record_f0["calibration_lane_id"] == "G_V_C_1_2:F0"
    assert record_f0["calibration_profile"] == junction_config.APPROACH_CALIBRATION.name
    assert record_f0["calibration_bias_m"] == junction_config.APPROACH_CALIBRATION.bias_m


# ---------------------------------------------------------------------------
# Structural isolation of the demo wiring
# ---------------------------------------------------------------------------

FORBIDDEN_IN_JUNCTION_BRANCH = {
    "NavigationAdvisor", "CityTrafficLightMatcher", "OvertakingPlanner",
    "OvertakingLeadTracker", "OvertakingLifecycleCoordinator",
    "TargetLaneObservationBuilder", "WebotsTruthSnapshotReader",
    "build_a2_perception", "SimTimedGreenFallback", "SimLeftTurnSignalPolicy",
}


def _collect_body(nodes):
    """Calls reachable in a guard's junction body, never its else branch or siblings."""
    calls = set()
    for node in nodes:
        if isinstance(node, ast.If):
            names = {child.id for child in ast.walk(node.test)
                     if isinstance(child, ast.Name)}
            if "junction" in names:
                calls |= _collect_body(node.body)
            continue
        if isinstance(node, (ast.ClassDef, ast.Lambda)):
            continue
        if isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name):
                calls.add(node.func.id)
            elif isinstance(node.func, ast.Attribute):
                calls.add(node.func.attr)
        calls |= _collect_body(list(ast.iter_child_nodes(node)))
    return calls


def _calls_in_junction_bodies(tree):
    calls = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.If):
            names = {child.id for child in ast.walk(node.test)
                     if isinstance(child, ast.Name)}
            if "junction" in names:
                calls |= _collect_body(node.body)
    return calls


def test_demo_junction_branches_build_no_optional_component():
    tree = ast.parse(DEMO.read_text(encoding="utf-8"))
    calls = _calls_in_junction_bodies(tree)
    assert "build_road_only_perception" in calls
    assert "planner_options" in calls
    assert not (calls & FORBIDDEN_IN_JUNCTION_BRANCH)


def test_demo_uses_the_runtime_perception_adapter_and_no_post_controller_hook():
    text = DEMO.read_text(encoding="utf-8")
    assert "junction_runtime_state.perception_adapter" in text
    assert "junction_config.planner_options(" in text
    assert "junction_runtime_state.validate_start(" in text
    assert "junction_runtime_state.poll(" in text


def test_planner_options_wire_the_policy_and_the_route_end_boundary(graph_bundle):
    runtime = _runtime(graph_bundle, "j-straight")
    options = junction_config.planner_options(runtime.policy)
    assert options["junction_path_policy"] is runtime.policy
    assert options["road_only_boundary_cap_fn"] == runtime.policy.boundary_cap
    assert options["road_only_vision"] is True
