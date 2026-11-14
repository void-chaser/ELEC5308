"""Configuration, route, motion, and independent-oracle checks for Issue #22."""
from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
CONTROLLERS = REPO / "examples" / "webots_demo" / "controllers"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(CONTROLLERS / "group2_demo"))
sys.path.insert(0, str(CONTROLLERS / "lane_change_truth"))

import generate_issue22_city_matrix as generator
import run_issue22_scenario as harness
import verify_issue21_scenario as issue21_verifier
import verify_issue22_scenario as verifier
from lane_change_scenario_runtime import LaneChangeScenarioRuntime, _physics_solid_export
from navigation_route_planner import create_required_edge_route, create_required_edges_route

MATRIX_PATH = REPO / "examples" / "webots_demo" / "scenarios" / "issue22_city_matrix.json"


def test_installed_webots_version_uses_the_selected_installation_release_marker(tmp_path):
    version_file = tmp_path / "resources" / "version.txt"
    version_file.parent.mkdir()
    version_file.write_text("R2025a\n", encoding="utf-8")

    result = harness._installed_webots_version(tmp_path)

    assert result["available"] is True
    assert result["version_text"] == "R2025a"
    assert result["probe_method"] == "WEBOTS_HOME/resources/version.txt"
    assert result["version_file"] == str(version_file.resolve())
    assert result["version_file_sha256"] == harness.sha256(version_file)


def test_installed_webots_version_fails_closed_for_missing_or_invalid_marker(tmp_path):
    assert harness._installed_webots_version(tmp_path)["available"] is False

    version_file = tmp_path / "resources" / "version.txt"
    version_file.parent.mkdir()
    version_file.write_text("R2025a-custom", encoding="utf-8")
    result = harness._installed_webots_version(tmp_path)
    assert result["available"] is False
    assert "error" in result


def test_matrix_is_schema_valid_and_covers_directions_sides_and_required_cases():
    matrix = json.loads(MATRIX_PATH.read_text(encoding="utf-8"))
    cases = matrix["cases"]
    assert len(cases) == 37
    assert {(case["lane_change"]["direction"], case["lane_change"]["side"])
            for case in cases} == {("F", "left"), ("F", "right"),
                                   ("B", "left"), ("B", "right")}
    ids = {case["scenario_id"] for case in cases}
    assert "open_lane_F_left" in ids
    assert "open_lane_B_right" in ids
    assert "dynamic_rear_ttc_F_left" in ids
    assert "dynamic_rear_ttc_B_right" in ids
    for condition in ("front_gap_below_15", "rear_gap_below_15", "far_equal_speed",
                      "far_slow_vehicle", "front_and_rear_far", "adjacent_lane_actor"):
        for direction in ("F", "B"):
            for side in ("left", "right"):
                assert f"{condition}_{direction}_{side}" in ids
    for raw in cases:
        config = {**raw, "scene": matrix["scene"]}
        assert harness._validate_case(config, config["scenario_id"]) == []


def _matrix_index():
    matrix = json.loads(MATRIX_PATH.read_text(encoding="utf-8"))
    return matrix, {case["scenario_id"]: case for case in matrix["cases"]}


def _waypoint_graph():
    path = REPO / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
    return json.loads(path.read_text(encoding="utf-8"))


def _lane_polyline(graph, lane_id):
    nodes = [graph["waypoints"][waypoint_id]
             for waypoint_id in graph["lanes"][lane_id]["waypoint_ids"]]
    points = [(float(node["x"]), float(node["y"])) for node in nodes]
    stations = [float(node["road_s_m"]) for node in nodes]
    return points, stations


def test_committed_matrix_is_exactly_what_the_generator_writes():
    matrix = generator.build_matrix()
    # read_text normalises a core.autocrlf=true worktree; content edits still fail.
    assert MATRIX_PATH.read_text(encoding="utf-8") == generator.render(matrix)


def test_dynamic_rear_cases_are_reachable_and_start_inside_the_target_lane():
    from lane_change_observation import _project_polyline

    _matrix, cases = _matrix_index()
    graph = _waypoint_graph()
    dynamic = {name: case for name, case in cases.items()
               if name.startswith("dynamic_rear_ttc_")}
    assert set(dynamic) == {"dynamic_rear_ttc_F_left", "dynamic_rear_ttc_B_right"}
    for name, case in dynamic.items():
        trigger = case["request_trigger"]
        speed = trigger["rear_speed_mps"]
        low, high = trigger["gap_window_m"]
        # Worst case is the lower edge of the trigger band.
        assert (low - 15.0) / speed >= 0.75 + 2 * 0.05 + 0.25, name
        assert case["stop_condition"]["duration_s"] == 0.75
        ego = case["ego"]["initial_pose"]
        actor = case["actors"][0]["position"]
        tangent = case["lane_change"]["lane_tangent_xy"]
        signed = ((actor["x_m"] - ego["x_m"]) * tangent[0]
                  + (actor["y_m"] - ego["y_m"]) * tangent[1])
        assert signed == pytest.approx(-42.0, abs=1e-6), name
        assert (abs(signed) - high) / speed >= trigger["stable_window_s"] + 0.25
        points, stations = _lane_polyline(graph, case["lane_change"]["to_lane_id"])
        station, _offset, _heading, lateral = _project_polyline(
            points, stations, actor["x_m"], actor["y_m"])
        assert lateral < 1e-3, name
        assert min(stations) < station < max(stations), name
        assert min(abs(station - stations[0]),
                   abs(station - stations[-1])) >= 2.0, name


def test_adjacent_actor_waits_behind_the_source_lane_outside_the_stop_band():
    from lane_change_observation import _project_polyline

    _matrix, cases = _matrix_index()
    graph = _waypoint_graph()
    checked = 0
    for name, case in cases.items():
        if not name.startswith("adjacent_lane_actor_"):
            continue
        checked += 1
        actor = case["actors"][0]
        assert actor["control_mode"] == "parked_proto"
        ego = case["ego"]["initial_pose"]
        tangent = case["lane_change"]["lane_tangent_xy"]
        position = actor["position"]
        signed = ((position["x_m"] - ego["x_m"]) * tangent[0]
                  + (position["y_m"] - ego["y_m"]) * tangent[1])
        assert signed == pytest.approx(-20.0, abs=1e-6), name
        gap = generator.bumper_gap_behind_ego_m(abs(signed))
        assert gap == pytest.approx(15.6225, abs=1e-6), name
        assert gap > 5.0 + 1.0, name
        assert gap >= 9.4, name
        points, stations = _lane_polyline(graph, case["lane_change"]["from_lane_id"])
        station, _offset, _heading, lateral = _project_polyline(
            points, stations, position["x_m"], position["y_m"])
        assert lateral < 1e-3, name
        assert min(abs(station - stations[0]),
                   abs(station - stations[-1])) >= 2.0, name
    assert checked == 4


def test_case_budgets_match_the_measured_class():
    _matrix, cases = _matrix_index()
    for name, case in cases.items():
        if name == "publisher_pause_before_edge_execution_F":
            # This fault case must keep running until the lane change completes.
            assert case["limits"] == generator.COMPLETE_LIMITS, name
        elif case.get("faults"):
            assert case["limits"] == generator.FAULT_LIMITS, name
        elif case["expected"]["outcome"] == "deny":
            assert case["limits"] == generator.DENY_LIMITS, name
        else:
            assert case["limits"] == generator.COMPLETE_LIMITS, name




def test_pre_execution_pause_contains_the_request_and_stales_the_first_packet():
    _matrix, cases = _matrix_index()
    case = cases["publisher_pause_before_edge_execution_F"]
    pause = case["faults"][0]
    start = pause["start_condition"]["at_s"]
    duration = pause["duration_s"]
    request = case["request_trigger"]["at_s"]
    assert pause["fault"] == "pause_publisher"
    assert start <= request <= start + duration
    # Packets are published every 10 ms; the last one before the pause is at
    # start - 0.01 s, so the first gate at request + 0.01 s sees a stale packet.
    last_packet = start - 0.01
    first_gate_age = (request + 0.01) - last_packet
    assert first_gate_age > 0.15
    graph = _waypoint_graph()
    source = graph["waypoints"][case["lane_change"]["from_waypoint_id"]]
    ego = case["ego"]["initial_pose"]
    theta = float(source["heading_rad"])
    tangent = [math.cos(theta), math.sin(theta)]
    signed = ((ego["x_m"] - source["x"]) * tangent[0]
              + (ego["y_m"] - source["y"]) * tangent[1])
    assert signed == pytest.approx(-3.0, abs=1e-6)
    assert case["stop_condition"]["type"] == "completion_feedback_and_lane_stable"


def test_rendering_toggle_reaches_the_real_webots_argv_and_is_exposed_by_wrapper():
    world = REPO / "examples/webots_demo/worlds/group2_city_demo.wbt"
    rendered = harness._webots_command(world, rendering_enabled=True)
    headless = harness._webots_command(world, rendering_enabled=False)
    realtime = harness._webots_command(world, rendering_enabled=True,
                                       mode="realtime", batch=False)
    wrapper = (TOOLS / "run_issue22_scenario.ps1").read_text(encoding="utf-8")

    assert "--heartbeat=1000" in rendered
    assert rendered[-1] == str(world)
    assert harness._webots_project_cwd(world) == REPO / "examples/webots_demo"
    assert "--no-rendering" not in rendered
    assert "--no-rendering" in headless
    assert "--rendering" in (TOOLS / "run_issue22_scenario.py").read_text(encoding="utf-8")
    assert "[bool]$Rendering = $true" in wrapper
    assert "--rendering" in wrapper and "--no-rendering" in wrapper
    assert rendered[:2] == [str(harness.WEBOTS_EXE), "--mode=fast"]
    assert "--batch" in rendered
    assert realtime[:2] == [str(harness.WEBOTS_EXE), "--mode=realtime"]
    assert "--batch" not in realtime
    assert "[string]$Mode = 'fast'" in wrapper
    assert "[bool]$Batch = $true" in wrapper


def test_production_route_helper_retains_only_the_configured_map_edge():
    matrix = json.loads(MATRIX_PATH.read_text(encoding="utf-8"))
    graph = json.loads((REPO / matrix["scene"]["waypoint_graph"]).read_text(encoding="utf-8"))
    for raw in matrix["cases"]:
        config = {**raw, "scene": matrix["scene"]}
        lane_change = config["lane_change"]
        pose = config["ego"]["initial_pose"]
        route = create_required_edge_route(
            graph, (pose["x_m"], pose["y_m"], pose["heading_rad"]),
            lane_change["from_waypoint_id"], lane_change["to_waypoint_id"],
            lane_change["goal_waypoint_id"],
        )
        exact = [edge for edge in route["edges"]
                 if edge.get("from") == lane_change["from_waypoint_id"]
                 and edge.get("to") == lane_change["to_waypoint_id"]]
        assert len(exact) == 1
        assert exact[0]["type"] == "change_" + lane_change["side"]
        assert graph["lane_change_map"]["valid"] is True


def test_production_route_helper_retains_two_required_edges_in_order():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"]
                if item["scenario_id"] == "continuous_two_changes_F")
    details, _static_route = issue21_verifier._run_case(graph, case)
    start = details["start"]
    required_edges = [{"from_waypoint_id": edge["from_waypoint_id"],
                       "to_waypoint_id": edge["to_waypoint_id"]}
                      for edge in details["expected_change_edges"]]
    route = create_required_edges_route(
        graph,
        (start["position_xy_m"][0], start["position_xy_m"][1], start["heading_rad"]),
        required_edges,
        details["goal"]["waypoint_id"],
    )
    actual = [(edge["from"], edge["to"], edge["type"]) for edge in route["edges"]]
    expected = [(edge["from_waypoint_id"], edge["to_waypoint_id"], "change_left")
                for edge in details["expected_change_edges"]]
    positions = [actual.index(edge) for edge in expected]
    assert positions == sorted(positions)
    assert route["request_mode"] == "issue22_test_required_edges"

    with pytest.raises(ValueError, match="multi-edge route requires"):
        create_required_edges_route(graph, (0.0, 0.0, 0.0), [], "missing")
    with pytest.raises(ValueError, match="malformed"):
        create_required_edges_route(
            graph, (0.0, 0.0, 0.0), [*required_edges, {"typo": "bad"}],
            details["goal"]["waypoint_id"],
        )


def test_invalid_config_is_rejected_by_schema_validation():
    matrix = json.loads(MATRIX_PATH.read_text(encoding="utf-8"))
    config = {**matrix["cases"][0], "scene": matrix["scene"]}
    config["unexpected"] = True
    assert any("unexpected property" in error
               for error in harness._validate_case(config, config["scenario_id"]))


def test_issue21_action_and_fault_adapter_fields_are_optional_and_schema_checked():
    matrix, raw = harness._load_case(MATRIX_PATH, "open_lane_F_left")
    config = {**raw, "scene": matrix["scene"]}
    assert harness._validate_case(config, config["scenario_id"]) == []

    config["issue21_actions"] = [{
        "action": "cancel_navigation",
        "start_condition": {"type": "planner_state", "equals": "EXECUTING"},
    }]
    config["issue21_fault_windows"] = [{
        "fault": "drop_observation", "start_condition": {
            "type": "planner_state", "equals": "EXECUTING",
        }, "duration_s": 0.6, "edge_key": "*",
    }]
    assert harness._validate_case(config, config["scenario_id"]) == []
    config["issue21_actions"][0]["ignored"] = True
    assert any("unexpected property" in issue
               for issue in harness._validate_case(config, config["scenario_id"]))


def test_dynamic_actor_export_has_a_physics_body_and_vehicle_marker():
    text = _physics_solid_export("GRID_PARKED_001", (-155.25, -99.45, 0.65), 1.57)
    assert "DEF GRID_PARKED_001 Solid" in text
    assert 'model "Issue22DynamicVehicle"' in text
    assert "boundingObject Box" in text
    assert "physics Physics { mass 1300 }" in text




def test_independent_ttc_oracle_matches_measured_gap_and_closing_speed():
    graph = {
        "lanes": {"target": {"waypoint_ids": ["a", "b"]}},
        "waypoints": {
            "a": {"x": -100.0, "y": 0.0, "heading_rad": 0.0},
            "b": {"x": 100.0, "y": 0.0, "heading_rad": 0.0},
        },
    }
    trace = [{
        "simulation_time_s": 4.0,
        "packet_source": "webots_supervisor_world_truth",
        "packet_session_id": "session-a",
        "packet_sequence": 7,
        "packet_timestamp_s": 4.0,
        "packet_age_s": 0.0,
        "coverage_valid": True,
        "actor_ids": ["REAR"],
        "expected_actor_ids": ["REAR"],
        "ego_position_xy_m": [0.0, 0.0],
        "ego_speed_mps": 0.5,
        "rear_actor": {"id": "REAR", "position_xy_m": [-20.0, 0.0],
                       "world_velocity_xy_mps": [15.0, 0.0]},
        "rear_gap_m": 20.0,
        "rear_closing_speed_mps": 14.5,
        "rear_ttc_s": 20.0 / 14.5,
    }]
    actual = verifier._traffic_oracle(
        trace, [{"simulation_time_s": 4.0, "channel": 42, "payload": {
            "source": "webots_supervisor_world_truth", "session_id": "session-a",
            "sequence": 7, "timestamp_s": 4.0, "coverage_valid": True,
            "actor_ids": ["REAR"], "expected_actor_ids": ["REAR"],
            "actors": [{"def": "REAR", "x_m": -20.0, "y_m": 0.0,
                        "vx_mps": 15.0, "vy_mps": 0.0}],
        }}], graph,
        {"to_lane_id": "target", "from_waypoint_id": "a"},
        {"gap_m": 1.0, "closing_speed_mps": 1.0, "ttc_s": 0.35,
         "expected_ego_speed_window_mps": [0.0, 1.0]},
        "REAR",
    )
    match = actual["rear_gap_gt_15_and_ttc_lt_3_matches"]
    assert len(match) == 1
    assert match[0]["gap_m"] == pytest.approx(20.0)
    assert match[0]["closing_speed_mps"] == pytest.approx(14.5)
    assert match[0]["ttc_s"] == pytest.approx(20.0 / 14.5)


def test_receiver_observations_correlate_to_continuous_channel_42_packets():
    packets = []
    trace = []
    for sequence in range(4):
        stamp = 1.0 + sequence * 0.1
        payload = {"source": "webots_supervisor_world_truth", "session_id": "s1",
                   "sequence": sequence, "timestamp_s": stamp, "coverage_valid": True,
                   "actor_ids": ["A"], "expected_actor_ids": ["A"]}
        packets.append({"channel": 42, "simulation_time_s": stamp, "payload": payload})
        trace.append({"simulation_time_s": stamp, "packet_source": payload["source"],
                      "packet_session_id": "s1", "packet_sequence": sequence,
                      "packet_timestamp_s": stamp, "packet_age_s": 0.0,
                      "coverage_valid": True, "actor_ids": ["A"],
                      "expected_actor_ids": ["A"]})
    result = verifier._receiver_publisher_correlation(trace, packets)
    assert result["status"] == "PASS"
    assert result["sequence_range"] == [0, 3]
    assert result["age_min_s"] == pytest.approx(0.0)

    wrong_identity = [dict(row) for row in trace]
    wrong_identity[2]["packet_timestamp_s"] += 0.01
    broken_sequence = verifier._receiver_publisher_correlation(wrong_identity, packets)
    assert broken_sequence["status"] == "FAIL"
    assert broken_sequence["correlated_observation_rows"] == 3


def test_receiver_correlation_marks_unread_startup_cycles_not_applicable():
    startup = {"simulation_time_s": 0.1, "packet_source": None,
               "packet_session_id": None, "packet_sequence": None,
               "packet_timestamp_s": None, "coverage_valid": False}
    claimed_but_unmatched = {"simulation_time_s": 0.2,
                             "packet_source": "webots_supervisor_world_truth",
                             "packet_session_id": "s1", "packet_sequence": 4,
                             "packet_timestamp_s": 0.2, "coverage_valid": True}
    result = verifier._receiver_publisher_correlation(
        [startup, claimed_but_unmatched], [])
    assert result["correlation_not_applicable_count"] == 1
    assert result["correlation_not_applicable_samples"][0]["trace_index"] == 0
    assert [item["trace_index"] for item in result["correlation_failures"]] == [1]


def _template_resolution_fixture(tmp_path):
    tmp_path.mkdir(parents=True, exist_ok=True)
    world = tmp_path / "group2_city_demo.wbt"
    world.write_text("current city world fields", encoding="utf-8")
    source_paths = {}
    groups = {}
    for name in ("Leather", "Road", "Pavement"):
        source = tmp_path / f"{name}.proto"
        source.write_text(f"R2025a {name} source", encoding="utf-8")
        source_paths[name] = source
        generated = [] if name == "Road" else [f"https://assets.invalid/{name}.jpg"]
        groups[name] = {
            "source_file": str(source),
            "source_sha256": harness.sha256(source),
            "source_version": "R2025a",
            "status": "R2025A_VERSION_BOUND_ENUMERATION_PASS_REAL_WORLD_LOAD_NOT_VERIFIED",
            "current_instance_values": {"group": name, "fields": "current"},
            "generated_current_uri_count": len(generated),
            "generated_current_uris": generated,
        }
    closure = {
        "missing_dependencies": [],
        "unresolved_dependencies": [
            {"uri": "%<dynamic-template-url>%", "from": str(source_paths[name]),
             "reason": "dynamic/template URI is not statically resolvable"}
            for name in source_paths
        ],
        "recursive_closure_complete": False,
    }
    derived = []
    for name in ("Leather", "Pavement"):
        derived.append({
            "requested_uri": groups[name]["generated_current_uris"][0],
            "requiredness": f"required_by_current_{name}_instance",
            "obtain_status": "PRESENT",
            "existing_file_or_cache": {"path": str(tmp_path / f"{name}.jpg")},
            "sha256": hashlib.sha256(name.encode()).hexdigest(),
        })
    evaluation = {
        "overall_resource_status": "CURRENT_WORLD_TEMPLATE_EVALUATION_PASS",
        "source_inputs": {"world_sha256": harness.sha256(world)},
        "template_groups": groups,
        "resource_entries": derived,
    }
    return world, source_paths, closure, evaluation


def _mock_template_evaluator(monkeypatch, evaluation):
    def fake_run(command, **_kwargs):
        output_path = Path(command[command.index("--output") + 1])
        output_path.write_text(json.dumps(evaluation), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="template evaluation passed", stderr="")

    monkeypatch.setattr(harness.subprocess, "run", fake_run)


def test_current_template_resolution_accepts_only_current_hashed_groups(tmp_path, monkeypatch):
    world, _sources, closure, evaluation = _template_resolution_fixture(tmp_path)
    _mock_template_evaluator(monkeypatch, evaluation)

    resolved, audit = harness._apply_current_template_resolution(
        world, closure, {"version_text": "Webots version: R2025a"}, tmp_path / "evidence")

    assert audit["status"] == "PASS"
    assert resolved["recursive_closure_complete"] is True
    assert resolved["unresolved_dependencies"] == []
    assert resolved["template_resolution"]["verified_generated_resource_count"] == 2


def test_current_template_resolution_fails_closed_for_missing_texture_and_extra_unresolved(
        tmp_path, monkeypatch):
    world, _sources, closure, evaluation = _template_resolution_fixture(tmp_path)
    evaluation["resource_entries"][0]["obtain_status"] = "MISSING_FROM_SCANNED_R2025A_LOCATIONS"
    _mock_template_evaluator(monkeypatch, evaluation)
    with pytest.raises(ValueError, match="missing or unreadable"):
        harness._apply_current_template_resolution(
            world, closure, {"version_text": "Webots version: R2025a"}, tmp_path / "missing")

    _world, _sources, closure, evaluation = _template_resolution_fixture(tmp_path / "extra")
    closure["unresolved_dependencies"].append({"uri": "unknown-template", "from": "other.proto"})
    _mock_template_evaluator(monkeypatch, evaluation)
    with pytest.raises(ValueError, match="additional unresolved dependencies"):
        harness._apply_current_template_resolution(
            _world, closure, {"version_text": "Webots version: R2025a"}, tmp_path / "extra-out")


def test_current_template_resolution_does_not_reuse_old_world_or_source_hashes(tmp_path, monkeypatch):
    world, sources, closure, evaluation = _template_resolution_fixture(tmp_path)
    world.write_text("changed current world parameter", encoding="utf-8")
    _mock_template_evaluator(monkeypatch, evaluation)
    with pytest.raises(ValueError, match="current city world hash"):
        harness._apply_current_template_resolution(
            world, closure, {"version_text": "Webots version: R2025a"}, tmp_path / "world-changed")

    world, sources, closure, evaluation = _template_resolution_fixture(tmp_path / "source-change")
    sources["Leather"].write_text("changed Leather source", encoding="utf-8")
    _mock_template_evaluator(monkeypatch, evaluation)
    with pytest.raises(ValueError, match="source changed after template evaluation"):
        harness._apply_current_template_resolution(
            world, closure, {"version_text": "Webots version: R2025a"}, tmp_path / "source-changed")


def test_denial_oracle_requires_final_gate_deny_for_the_measured_hazard_window(tmp_path):
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    config = {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t", "side": "left"},
        "expected": {"gate_branch": "rear_ttc_below_3s", "expected_actor_id": "REAR"},
        "stop_condition": {"duration_s": 0.2},
        "tolerances": {"stable_sample_gap_s": 0.12},
    }
    trace = [{"simulation_time_s": 1.0 + i * 0.1, "edge_key": "2:3:f->t",
              "route_epoch": 2, "final_gate_reason": "rear_ttc_below_3s",
              "final_gate_result": "denied"} for i in range(4)]
    traffic = {"all_rear_gap_gt_15_and_ttc_lt_3_matches": [
        {"trace_index": i, "actor_id": "REAR"} for i in range(4)
    ]}
    assert verifier._rejection_gate_oracle(trace, traffic, config)["status"] == "PASS"
    trace[2].update(final_gate_reason="planner_accepted_exact_edge", final_gate_result="accepted")
    failed = verifier._rejection_gate_oracle(trace, traffic, config)
    assert failed["status"] == "FAIL"
    assert failed["unsafe_accepted_or_maintained_rows"]


def test_lane_completion_oracle_latches_identity_then_checks_later_stable_frames(tmp_path):
    config = {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t",
                        "side": "left", "to_lane_id": "target"},
        "tolerances": {"lane_center_error_m": 0.75, "stable_window_s": 0.75},
    }
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    graph = {
        "lanes": {"target": {"waypoint_ids": ["a", "b"]}},
        "waypoints": {"a": {"x": 3.0, "y": 0.0}, "b": {"x": 3.0, "y": 10.0}},
    }
    trace = [
        {"simulation_time_s": 1.0, "edge_key": "2:3:f->t",
         "route_epoch": 2,
         "final_gate_reason": "planner_accepted_exact_edge",
         "final_gate_result": "accepted",
         "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 2},
         "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"},
        *[{"simulation_time_s": 1.0 + index * 0.1, "route_epoch": 2,
           "edge_key": "2:3:f->t",
           "ego_position_xy_m": [3.0, 1.0 + index * 0.1], "planner_state": "IDLE"}
          for index in range(1, 9)],
    ]
    result = verifier._lane_completion_oracle(trace, graph, config)
    assert result["identity_completion_feedback_rows"] == 1
    assert result["stable_target_lane_span_s"] == pytest.approx(0.8)
    assert result["complete"] is True


def test_lane_completion_oracle_does_not_join_stable_fragments_across_instability(tmp_path):
    config = {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t",
                        "side": "left", "to_lane_id": "target"},
        "tolerances": {"lane_center_error_m": 0.75, "stable_window_s": 0.75,
                       "stable_sample_gap_s": 0.12},
    }
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    graph = {
        "lanes": {"target": {"waypoint_ids": ["a", "b"]}},
        "waypoints": {"a": {"x": 3.0, "y": 0.0}, "b": {"x": 3.0, "y": 10.0}},
    }
    trace = [{"simulation_time_s": 1.0, "route_epoch": 2, "edge_key": "2:3:f->t",
              "final_gate_reason": "planner_accepted_exact_edge",
              "final_gate_result": "accepted",
              "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 2},
              "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"}]
    trace.extend({"simulation_time_s": 1.0 + index * 0.1, "route_epoch": 2,
                  "edge_key": "2:3:f->t",
                  "ego_position_xy_m": [3.0 + (4.0 if index == 5 else 0.0),
                                        1.0 + index * 0.1], "planner_state": "IDLE"}
                 for index in range(1, 10))
    result = verifier._lane_completion_oracle(trace, graph, config)
    assert result["complete"] is False
    assert result["stable_target_lane_span_s"] < 0.75


def test_lane_completion_oracle_breaks_window_on_gap_and_wrong_epoch(tmp_path):
    config = {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t",
                        "side": "left", "to_lane_id": "target"},
        "tolerances": {"lane_center_error_m": 0.75, "stable_window_s": 0.75,
                       "stable_sample_gap_s": 0.12},
    }
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    graph = {
        "lanes": {"target": {"waypoint_ids": ["a", "b"]}},
        "waypoints": {"a": {"x": 3.0, "y": 0.0}, "b": {"x": 3.0, "y": 10.0}},
    }
    trace = [{"simulation_time_s": 1.0, "route_epoch": 2, "edge_key": "2:3:f->t",
              "final_gate_reason": "planner_accepted_exact_edge",
              "final_gate_result": "accepted",
              "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 2},
              "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"}]
    trace.extend([
        {"simulation_time_s": 1.1, "route_epoch": 2, "edge_key": "2:3:f->t",
         "ego_position_xy_m": [3.0, 1.1], "planner_state": "IDLE"},
        {"simulation_time_s": 1.8, "route_epoch": 2, "edge_key": "2:3:f->t",
         "ego_position_xy_m": [3.0, 1.8], "planner_state": "IDLE"},
        {"simulation_time_s": 1.9, "route_epoch": 9, "edge_key": "2:3:f->t",
         "ego_position_xy_m": [3.0, 1.9], "planner_state": "IDLE"},
        {"simulation_time_s": 2.0, "route_epoch": 2, "edge_key": "2:3:f->t",
         "ego_position_xy_m": [3.0, 2.0], "planner_state": "IDLE"},
    ])
    result = verifier._lane_completion_oracle(trace, graph, config)
    assert result["complete"] is False


def test_lane_completion_oracle_rejects_wrong_feedback_identity_and_non_idle_sample(tmp_path):
    config = {
        "_run_dir": str(tmp_path),
        "lane_change": {"from_waypoint_id": "f", "to_waypoint_id": "t",
                        "side": "left", "to_lane_id": "target"},
        "tolerances": {"lane_center_error_m": 0.75, "stable_window_s": 0.75,
                       "stable_sample_gap_s": 0.12},
    }
    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    graph = {"lanes": {"target": {"waypoint_ids": ["a", "b"]}},
             "waypoints": {"a": {"x": 3.0, "y": 0.0}, "b": {"x": 3.0, "y": 10.0}}}
    trace = [{"simulation_time_s": 1.0, "route_epoch": 2, "edge_key": "2:3:f->t",
              "final_gate_reason": "planner_accepted_exact_edge", "final_gate_result": "accepted",
              "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 9},
              "ego_position_xy_m": [3.0, 1.0], "planner_state": "IDLE"}]
    trace.extend({"simulation_time_s": 1.0 + i * 0.1, "route_epoch": 2,
                  "edge_key": "2:3:f->t", "ego_position_xy_m": [3.0, 1.0 + i * 0.1],
                  "planner_state": "IDLE" if i != 4 else "EXECUTING"}
                 for i in range(1, 10))
    result = verifier._lane_completion_oracle(trace, graph, config)
    assert result["identity_completion_feedback_rows"] == 0
    assert result["complete"] is False


def test_runtime_completion_window_uses_new_continuous_feedback_identity_samples(tmp_path):
    class Field:
        def getSFVec3f(self):
            return [3.0, 1.0, 0.0]

    class Ego:
        def getField(self, _name):
            return Field()

    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime.config = {
        "navigation_request": {"from_waypoint_id": "f", "to_waypoint_id": "t"},
        "lane_change": {"target_lane_reference_xy_m": [3.0, 0.0],
                        "lane_tangent_xy": [0.0, 1.0]},
        "tolerances": {"stable_sample_gap_s": 0.12},
        "stop_condition": {"type": "completion_feedback_and_lane_stable",
                           "stable_window_s": 0.75, "lateral_tolerance_m": 0.75,
                           "stable_sample_gap_s": 0.12},
    }
    runtime.navigation_dir = navigation
    runtime._completion_stable_since = None
    runtime._completion_stable_last_sample_time = None
    runtime._completion_stable_last_sample_record = None
    runtime._completion_feedback_seen = None
    runtime._last_planner_state = "IDLE"
    runtime.ego = Ego()
    def set_sample(timestamp):
        runtime._last_trace_record = {
            "simulation_time_s": timestamp, "edge_key": "2:3:f->t", "route_epoch": 2,
            "planner_state": "IDLE",
            "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 2},
        }

    set_sample(1.0)
    assert runtime._should_stop(1.0) is False
    assert runtime._should_stop(1.5) is False  # repeated stale trace row adds no duration
    for timestamp in [1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8]:
        set_sample(timestamp)
        complete = runtime._should_stop(timestamp)
    assert complete is True


def test_runtime_completion_window_resets_on_duplicate_time_with_changed_edge_identity(tmp_path):
    class Field:
        def getSFVec3f(self):
            return [3.0, 1.0, 0.0]

    class Ego:
        def getField(self, _name):
            return Field()

    navigation = tmp_path / "navigation"
    navigation.mkdir()
    (navigation / "current_route.json").write_text(json.dumps({
        "route_epoch": 2,
        "edges": [{"from": "f", "to": "t", "type": "change_left", "edge_key": "2:3:f->t"}],
    }), encoding="utf-8")
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime.config = {
        "navigation_request": {"from_waypoint_id": "f", "to_waypoint_id": "t"},
        "lane_change": {"target_lane_reference_xy_m": [3.0, 0.0],
                        "lane_tangent_xy": [0.0, 1.0]},
        "tolerances": {"stable_sample_gap_s": 0.12},
        "stop_condition": {"type": "completion_feedback_and_lane_stable",
                           "stable_window_s": 0.75, "lateral_tolerance_m": 0.75,
                           "stable_sample_gap_s": 0.12},
    }
    runtime.navigation_dir = navigation
    runtime._completion_stable_since = None
    runtime._completion_stable_last_sample_time = None
    runtime._completion_stable_last_sample_record = None
    runtime._completion_feedback_seen = None
    runtime._last_planner_state = "IDLE"
    runtime.ego = Ego()

    def record(timestamp, edge="2:3:f->t"):
        runtime._last_trace_record = {
            "simulation_time_s": timestamp, "edge_key": edge, "route_epoch": 2,
            "planner_state": "IDLE",
            "completion_feedback": {"edge_key": "2:3:f->t", "route_epoch": 2},
        }

    record(1.0)
    assert runtime._should_stop(1.0) is False
    record(1.0, edge="9:10:g->h")
    assert runtime._should_stop(1.0) is False
    for timestamp in [1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8]:
        record(timestamp)
        complete = runtime._should_stop(timestamp)
    assert complete is False


def test_controller_python_probe_and_runtime_ini_use_selected_interpreter(tmp_path, monkeypatch):
    selected = tmp_path / "python-controller.exe"
    selected.write_bytes(b"test placeholder")
    original = b"[general]\nMODE = retained\n"
    runtime_ini = tmp_path / "controller" / "runtime.ini"
    runtime_ini.parent.mkdir()
    runtime_ini.write_bytes(original)
    assert "COMMAND = " + selected.resolve().as_posix() in \
        harness._python_runtime_ini_content(original, selected).decode("utf-8")

    calls = []

    class Result:
        returncode = 0
        stdout = "imported\n"
        stderr = ""

    def fake_run(command, **_kwargs):
        calls.append(command)
        if command[-1].endswith("print(sys.executable); print(sys.version)"):
            return type("VersionResult", (), {"returncode": 0,
                                              "stdout": f"{selected}\nPython 3.12.14\n",
                                              "stderr": ""})()
        return Result()

    monkeypatch.setattr(harness.subprocess, "run", fake_run)
    probe = harness._dependency_probe(selected)
    assert calls and all(command[0] == str(selected) for command in calls)
    assert probe["controller_python"]["version"] == "Python 3.12.14"

    evidence = tmp_path / "runtime_ini.json"
    with harness.temporary_controller_python([runtime_ini.parent], selected, evidence):
        assert b"COMMAND = " + selected.resolve().as_posix().encode() in runtime_ini.read_bytes()
    assert runtime_ini.read_bytes() == original
    assert json.loads(evidence.read_text(encoding="utf-8"))["entries"][0]["restore_status"] == "restored"


def test_resource_scanner_reads_top_level_proto_and_reports_its_missing_closure(tmp_path):
    world = tmp_path / "city.wbt"
    road = tmp_path / "Road.proto"
    world.write_text('#VRML_SIM R2025a utf8\nEXTERNPROTO "Road.proto"\n', encoding="utf-8")
    road.write_text('EXTERNPROTO "Missing.proto"\nImageTexture { url [ "missing.png" ] }\n'
                    'Mesh { url [ "missing.obj" ] }\n',
                    encoding="utf-8")
    result = harness.scan_resource_closure(world)
    assert result["recursive_closure_complete"] is False
    assert {item.get("uri") for item in result["missing_dependencies"]} >= {
        "Missing.proto", "missing.png", "missing.obj",
    }
    assert str(road.resolve()) in result["scanned_source_files"]


def test_resource_scanner_deduplicates_shared_dependencies_and_cycles(tmp_path):
    world = tmp_path / "city.wbt"
    a = tmp_path / "A.proto"
    b = tmp_path / "B.proto"
    c = tmp_path / "C.proto"
    asset = tmp_path / "shared.png"
    world.write_text('EXTERNPROTO "A.proto"\nEXTERNPROTO "C.proto"\n', encoding="utf-8")
    a.write_text('EXTERNPROTO "B.proto"\nImageTexture { url "shared.png" }\n', encoding="utf-8")
    b.write_text('EXTERNPROTO "A.proto"\nImageTexture { url "shared.png" }\n', encoding="utf-8")
    c.write_text('ImageTexture { url "shared.png" }\n', encoding="utf-8")
    asset.write_bytes(b"complete local texture")
    result = harness.scan_resource_closure(world)
    assert result["recursive_closure_complete"] is True
    assert result["missing_dependencies"] == []
    assert result["local_dependency_file_count"] == 4
    assert len(result["scanned_source_files"]) == 4


def test_resource_scanner_follows_obj_mtl_texture_links(tmp_path):
    world = tmp_path / "city.wbt"
    proto = tmp_path / "Road.proto"
    mesh = tmp_path / "road.obj"
    material = tmp_path / "road.mtl"
    texture = tmp_path / "road.png"
    world.write_text('EXTERNPROTO "Road.proto"\n', encoding="utf-8")
    proto.write_text('Shape { geometry Mesh { url "road.obj" } }\n', encoding="utf-8")
    mesh.write_text('mtllib road.mtl\n', encoding="utf-8")
    material.write_text('newmtl road\nmap_Kd road.png\n', encoding="utf-8")
    texture.write_bytes(b"texture")
    result = harness.scan_resource_closure(world)
    assert result["recursive_closure_complete"] is True
    assert result["local_dependency_file_count"] == 4
    assert str(texture.resolve()) in result["local_dependency_inventory"]


def test_resource_scanner_resolves_local_file_uri_and_relative_child(tmp_path):
    world = tmp_path / "worlds" / "city.wbt"
    proto = tmp_path / "protos" / "Road.proto"
    texture = tmp_path / "protos" / "images" / "road.png"
    world.parent.mkdir()
    proto.parent.mkdir()
    texture.parent.mkdir()
    world.write_text(f'EXTERNPROTO "{proto.as_uri()}"\n', encoding="utf-8")
    proto.write_text('ImageTexture { url "images/road.png" }\n', encoding="utf-8")
    texture.write_bytes(b"local texture")
    result = harness.scan_resource_closure(world)
    assert result["recursive_closure_complete"] is True
    assert str(proto.resolve()) in result["scanned_source_files"]
    assert str(texture.resolve()) in result["local_dependency_inventory"]


def test_resource_scanner_maps_remote_project_uri_through_exact_url_cache_key(tmp_path):
    cache = tmp_path / "cache"
    cache.mkdir()
    world = tmp_path / "city.wbt"
    proto_uri = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/road/protos/Road.proto"
    texture_uri = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/road/protos/textures/road.png"
    proto_cache = cache / hashlib.sha1(proto_uri.encode("utf-8")).hexdigest()
    texture_cache = cache / hashlib.sha1(texture_uri.encode("utf-8")).hexdigest()
    world.write_text(f'EXTERNPROTO "{proto_uri}"\n', encoding="utf-8")
    proto_cache.write_text('ImageTexture { url "textures/road.png" }\n', encoding="utf-8")
    texture_cache.write_bytes(b"cached texture")
    result = harness.scan_resource_closure(world, projects_roots=[], cache_roots=[cache])
    assert result["recursive_closure_complete"] is True
    assert len(result["cache_mappings"]) == 2
    assert {item["mapping"] for item in result["cache_mappings"]} == {"sha1(exact URL)"}


def test_resource_scanner_marks_unresolved_dynamic_and_remote_world_urls(tmp_path):
    world = tmp_path / "city.wbt"
    world.write_text('ImageTexture { url [ "https://example.invalid/sky.png" ] }\n'
                     'EXTERNPROTO "%< template_url >%.proto"\n', encoding="utf-8")
    result = harness.scan_resource_closure(world)
    assert result["recursive_closure_complete"] is False
    assert result["unresolved_dependencies"]
    assert result["scanned_paths"]


def test_check_only_manifest_never_reports_runtime_pass(tmp_path, monkeypatch):
    matrix, raw = harness._load_case(MATRIX_PATH, "open_lane_F_left")
    config = {**raw, "scene": matrix["scene"]}
    monkeypatch.setattr(harness, "_preflight", lambda _config, _case, _controller_python, _evidence_dir=None: {
        "check_result": "CHECKED", "runtime_result": "NOT_RUN", "errors": [],
    })
    output = tmp_path / "check-only"
    assert harness.run_case(config, output, check_only=True,
                             controller_python=harness.DEFAULT_CONTROLLER_PYTHON) == 0
    manifest = json.loads((output / "scenario_manifest.json").read_text(encoding="utf-8"))
    assert manifest["check_only"] is True
    assert manifest["preflight"]["runtime_result"] == "NOT_RUN"
    assert not (output / "acceptance_summary.json").exists()


def test_powershell_wrapper_passes_distinct_runner_and_controller_interpreters():
    wrapper = (TOOLS / "run_issue22_scenario.ps1").read_text(encoding="utf-8")
    assert "[string]$RunnerPython" in wrapper
    assert "[string]$ControllerPython" in wrapper
    assert "'--controller-python', $ControllerPython" in wrapper
    assert "& $RunnerPython @arguments" in wrapper


def test_powershell_wrapper_has_no_contributor_specific_interpreter_default():
    """The shared runner must work on a workstation that is not the author's."""
    wrapper = (TOOLS / "run_issue22_scenario.ps1").read_text(encoding="utf-8")
    assert "C:\\Users\\" not in wrapper
    assert "[string]$RunnerPython = ''" in wrapper
    assert "[string]$ControllerPython = ''" in wrapper
    # Resolution order: parameter -> GROUP2_PYTHON -> Conda -> PATH.
    assert "$env:GROUP2_PYTHON" in wrapper
    assert "$env:CONDA_PREFIX" in wrapper
    assert "Get-Command python" in wrapper
    # An unspecified controller interpreter follows the runner interpreter.
    assert "$ControllerPython = $RunnerPython" in wrapper
