"""Counterexamples for Issue #21's evidence and route-preflight tools."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
TRUTH_CONTROLLERS = REPO / "examples" / "webots_demo" / "controllers" / "lane_change_truth"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(TRUTH_CONTROLLERS))

import analyze_lane_change_trace as analyzer
import issue21_runtime_adapter as adapter
import verify_issue21_scenario as route_verifier
from lane_change_map import directed_permission_ranges, permission_record_key


def _parallel_lane_graph() -> dict:
    return {
        "lanes": {
            "source": {"waypoint_ids": ["s0", "s1"]},
            "target": {"waypoint_ids": ["t0", "t1"]},
        },
        "waypoints": {
            "s0": {"x": 0.0, "y": 0.0, "road_s_m": 0.0, "heading_rad": 0.0},
            "s1": {"x": 20.0, "y": 0.0, "road_s_m": 20.0, "heading_rad": 0.0},
            "t0": {"x": 0.0, "y": 3.5, "road_s_m": 0.0, "heading_rad": 0.0},
            "t1": {"x": 20.0, "y": 3.5, "road_s_m": 20.0, "heading_rad": 0.0},
        },
    }


def _trace_row(**overrides) -> dict:
    row = {
        "simulation_time_s": 1.0,
        "ego_state_timestamp_s": 1.0,
        "ego_position_xy_m": [10.0, 1.2],
        "ego_heading_rad": 0.0,
        "ego_speed_mps": 1.0,
        "route_epoch": 3,
        "edge_key": "3:0:s->t:change_left",
        "from_waypoint_id": "s0",
        "to_waypoint_id": "t0",
        "from_lane_id": "source",
        "to_lane_id": "target",
        "observed_source_road_s_m": 10.0,
        "planner_state": "IDLE",
        "final_gate_result": "denied",
        "final_gate_reason": "missing_evidence",
        "emergency_stop": True,
        "target_speed_mps": 0.0,
        "throttle": 0.0,
        "brake": 1.0,
        "_line_number": 7,
    }
    row.update(overrides)
    return row


def test_denied_idle_body_crossing_is_reported_with_identity_and_margin():
    summary = analyzer._summarize([_trace_row()], _parallel_lane_graph())

    assert summary["invariant_violation_count"] == 1
    violation = summary["invariant_violations"][0]
    assert violation["line"] == 7
    assert violation["edge_identity"] == {
        "route_epoch": 3,
        "edge_key": "3:0:s->t:change_left",
    }
    assert violation["body_signed_margin_to_boundary_m"] == pytest.approx(-0.315)
    assert violation["acceptance_condition"] == "unauthorized_body_crossing"


def test_negative_margin_after_authorized_completion_is_not_a_violation():
    rows = [
        _trace_row(ego_position_xy_m=[10.0, 0.0], final_gate_result="accepted",
                   final_gate_reason="planner_accepted_exact_edge", planner_state="EXECUTING",
                   observation_age_s=0.05,
                   active_lane_change_identity=[3, "3:0:s->t:change_left"],
                   frozen_world_path_m=[[10.0, 0.0], [10.0, 25.0]],
                   _line_number=1),
        _trace_row(ego_position_xy_m=[10.0, 1.2], final_gate_result="not_requested",
                   final_gate_reason=None, planner_state="IDLE",
                   completion_feedback={"route_epoch": 3,
                                        "edge_key": "3:0:s->t:change_left"},
                   _line_number=2),
    ]

    summary = analyzer._summarize(rows, _parallel_lane_graph())
    assert summary["invariant_violation_count"] == 0


def test_jsonl_reader_preserves_parse_errors_instead_of_dropping_bad_lines(tmp_path):
    trace = tmp_path / "trace.jsonl"
    trace.write_text('{"simulation_time_s": 0}\nnot-json\n', encoding="utf-8")

    parsed = analyzer._read_jsonl(trace)
    assert parsed["rows"] == [{"simulation_time_s": 0, "_line_number": 1}]
    assert parsed["issues"] == [{"line": 2, "kind": "invalid_json"}]


def test_nullable_trace_fields_are_valid_when_idle_but_execution_identity_is_required():
    idle = _trace_row(
        run_id="run-a", scenario_id="normal_F_left", completion_feedback=None,
        frozen_world_path_m=None, active_lane_change_identity=None,
    )
    assert analyzer._validate_rows([idle]) == []

    executing = dict(idle, planner_state="EXECUTING", final_gate_result="accepted",
                     boundary_permission_key="permission-a")
    assert any(item["kind"] == "executing_without_matching_active_identity"
               for item in analyzer._validate_rows([executing]))


def test_scene_start_event_binds_trace_run_world_policy_and_map_hashes():
    manifest_path = REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    graph_path = (REPO / manifest["route_graph"]).resolve()
    world_path = (REPO / manifest["world"]).resolve()
    policy_path = REPO / "examples/webots_demo/worlds/group2_city_demo_baseline.lane_change_policy.json"
    scene_start = {
        "event": "scenario_started", "scenario_id": "normal_F_left", "run_id": "run-a",
        "actor_count": 58, "world_path": str(world_path),
        "world_sha256": analyzer._sha256(world_path),
        "policy_path": str(policy_path), "policy_sha256": analyzer._sha256(policy_path),
        "waypoint_graph_path": str(graph_path),
        "waypoint_graph_sha256": analyzer._sha256(graph_path),
    }
    rows = [{"run_id": "run-a"}]

    valid = analyzer._validate_scene_evidence(
        [scene_start], rows, "normal_F_left", manifest_path, graph_path, world_path,
    )
    assert valid["status"] == "PASS"
    assert valid["world_version"] == "R2025a"

    wrong_hash = dict(scene_start, world_sha256="0" * 64)
    failed = analyzer._validate_scene_evidence(
        [wrong_hash], rows, "normal_F_left", manifest_path, graph_path, world_path,
    )
    assert failed["status"] == "FAIL"
    assert any(item["kind"] == "scene_hash_mismatch" for item in failed["issues"])

    missing = analyzer._validate_scene_evidence(
        [], rows, "normal_F_left", manifest_path, graph_path, world_path,
    )
    assert missing["status"] == "INSUFFICIENT_EVIDENCE"
    assert missing["issues"][0]["kind"] == "missing_scenario_start_event"


def test_interval_boundary_scenarios_select_real_candidate_extrema():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    expected_hints = {
        "interval_edge_F_left": "upper_start_boundary",
        "interval_edge_B_right": "lower_start_boundary",
    }

    for case_id, expected_hint in expected_hints.items():
        case = next(item for item in manifest["cases"] if item["scenario_id"] == case_id)
        report, route = route_verifier._run_case(graph, case)
        assert route is not None
        selected = report["expected_change_edges"][0]["source_road_s_m"]
        selection = report["edge_selections"][0]
        assert selection["requested_hint"] == expected_hint
        expected = selection["candidate_max"] if expected_hint == "upper_start_boundary" else selection["candidate_min"]
        assert selected == pytest.approx(expected)
        assert route["edges"]
        chosen = report["expected_change_edges"][0]
        assert chosen["from_waypoint_id"] == selection["selected_from_waypoint_id"]
        assert chosen["to_waypoint_id"] == selection["selected_to_waypoint_id"]
        assert selection["distance_to_theoretical_boundary_m"] >= 0.0


def test_manifest_schema_rejects_unknown_fields_and_wrong_field_types():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    case = dict(manifest["cases"][0])
    case["silent_typo"] = True
    assert any("unexpected field" in issue for issue in route_verifier._validate_manifest(
        manifest, cases=[case]
    ))

    invalid = json.loads(json.dumps(manifest))
    invalid["cases"][0]["ego"]["speed_mps"] = "fast"
    assert any("speed_mps" in issue for issue in route_verifier._validate_manifest(invalid))


def test_manifest_conversion_consumes_ego_route_trigger_faults_and_assertion_mappings():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"]
                if item["scenario_id"] == "execution_loss_recovery")

    config, report = adapter._convert_case(manifest, graph, case)
    assert config is not None
    assert config["ego"]["initial_speed_mps"] == case["ego"]["speed_mps"]
    assert config["ego"]["initial_pose"]["x_m"] == report["route_selection_details"]["start"]["position_xy_m"][0]
    assert config["request_trigger"] == case["request_trigger"]
    assert config["navigation_request"]["from_waypoint_id"] == report[
        "route_selection_details"]["expected_change_edges"][0]["from_waypoint_id"]
    assert config["issue21_fault_windows"][0]["start_condition"] == {
        "type": "planner_state", "equals": "EXECUTING",
    }
    assert {item["assertion"] for item in report["assertion_mapping"]} == set(case["assertions"])
    assert all(item["checker"] != "unmapped" for item in report["assertion_mapping"])
    assert all(item["status"] != "PASS" for item in report["assertion_mapping"])


def test_adapter_keeps_no_permission_static_and_converts_multi_edge_route():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    static_case = next(item for item in manifest["cases"]
                       if item["scenario_id"] == "no_permission_route")
    config, report = adapter._convert_case(manifest, graph, static_case)
    assert config is None
    assert report["runtime_status"] == "UNSUPPORTED"
    assert report["unsupported_reasons"]
    static_case = next(item for item in manifest["cases"]
                       if item["scenario_id"] == "no_permission_route")
    _, static_report = adapter._convert_case(manifest, graph, static_case)
    assert static_report["assertion_mapping"] == [{
        "assertion": "no_change_path_is_not_misreported_as_change_success",
        "checker": adapter.CHECKER_BY_ASSERTION[
            "no_change_path_is_not_misreported_as_change_success"
        ],
        "status": "PASS_STATIC",
    }]
    static_details, _ = route_verifier._run_case(graph, static_case)
    assert static_details["runtime_status"] == "NOT_APPLICABLE_STATIC_ONLY"
    assert static_details["runtime_assertions"][0]["status"] == "PASS_STATIC"
    multi_case = next(item for item in manifest["cases"]
                      if item["scenario_id"] == "continuous_two_changes_F")
    multi_config, multi_report = adapter._convert_case(manifest, graph, multi_case)
    assert multi_config is not None
    assert len(multi_config["navigation_request"]["required_lane_change_edges"]) == 2
    assert multi_report["runtime_status"] == "SUPPORTED_PENDING_RUNTIME"
    multi_assertions = {item["assertion"]: item["status"]
                        for item in multi_report["assertion_mapping"]}
    assert multi_assertions["both_edges_in_ordered_a_star_route"] == "PASS_STATIC"
    assert multi_assertions["first_25m_completion_feedback"] == "PENDING_RUNTIME"
    assert multi_assertions["second_edge_not_skipped_or_crossed_while_waiting"] == "PENDING_RUNTIME"
    multi_details, _ = route_verifier._run_case(graph, multi_case)
    multi_assertions = {item["assertion"]: item["status"]
                        for item in multi_details["runtime_assertions"]}
    assert multi_details["runtime_status"] == "SUPPORTED_PENDING_RUNTIME"
    assert multi_assertions["both_edges_in_ordered_a_star_route"] == "PASS_STATIC"
    assert multi_assertions["first_25m_completion_feedback"] == "PENDING_RUNTIME"


@pytest.mark.parametrize(
    "analysis_status,analyzer_code,expected_code,final_status",
    [("FAIL", 1, 1, "FAIL"),
     ("INSUFFICIENT_EVIDENCE", 2, 2, "INSUFFICIENT_EVIDENCE"),
     ("PASS", 0, 1, "FAIL")],
)
def test_adapter_runner_success_cannot_override_failed_or_incomplete_final_analysis(
    tmp_path, monkeypatch, analysis_status, analyzer_code, expected_code, final_status,
):
    manifest_path = REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"]
                if item["scenario_id"] == "normal_F_left")

    def successful_runner(_config, output, *, check_only, controller_python, **_profile):
        del check_only, controller_python
        output.mkdir(parents=True)
        (output / "ego_trace.jsonl").write_text("{}\n", encoding="utf-8")
        (output / "navigation").mkdir()
        (output / "supervisor_runtime.jsonl").write_text("{}\n", encoding="utf-8")
        (output / "acceptance_summary.json").write_text(
            json.dumps({"status": "PASS", "run_id": "run-a"}), encoding="utf-8"
        )
        return 0

    monkeypatch.setattr(adapter.bounded_runner, "run_case", successful_runner)

    def failed_analysis(command, **_kwargs):
        analysis_dir = Path(command[command.index("--out-dir") + 1])
        analysis_dir.mkdir(parents=True)
        summary = {
            "status": analysis_status,
            "scene_status": "PASS",
            "scenario_status": analysis_status,
            "scenario_assertions": [
                {"assertion": name, "status": analysis_status,
                 "reason": "synthetic_final_analysis_counterexample"}
                for name in case["assertions"]
            ],
            "evidence": {"run_id": "run-a", "trace_sha256": "a" * 64},
        }
        (analysis_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
        from types import SimpleNamespace

        return SimpleNamespace(returncode=analyzer_code, stdout="", stderr="")

    monkeypatch.setattr(adapter.subprocess, "run", failed_analysis)
    output = tmp_path / f"analysis-{analysis_status.lower()}"
    result = adapter.run_case(manifest_path, case["scenario_id"], output, check_only=False)
    report = json.loads((output / "adapter_report.json").read_text(encoding="utf-8"))
    assert result == expected_code
    assert report["bounded_runner_exit_code"] == 0
    assert report["status"] != "FINAL_PASS"
    assert report["final_analysis"]["status"] == final_status
    if analysis_status == "PASS":
        assert report["final_analysis"]["reported_status"] == "PASS"
        assert report["final_analysis"]["binding_issues"]


def test_adapter_check_only_is_never_a_successful_final_acceptance(tmp_path, monkeypatch):
    manifest_path = REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"] if item["scenario_id"] == "normal_F_left")

    def successful_preflight(_config, output, *, check_only, controller_python, **_profile):
        assert check_only is True
        del controller_python
        output.mkdir(parents=True)
        (output / "acceptance_summary.json").write_text(
            json.dumps({"check_result": "CHECKED", "runtime_result": "NOT_RUN"}),
            encoding="utf-8",
        )
        return 0

    monkeypatch.setattr(adapter.bounded_runner, "run_case", successful_preflight)
    output = tmp_path / "check-only"
    result = adapter.run_case(manifest_path, case["scenario_id"], output, check_only=True)
    report = json.loads((output / "adapter_report.json").read_text(encoding="utf-8"))
    assert result != 0
    assert report["status"] == "PREFLIGHT_ONLY"
    assert report["final_analysis"]["status"] == "NOT_RUN"


def test_final_pass_requires_current_run_hashes_and_every_manifest_assertion(tmp_path):
    manifest_path = REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"] if item["scenario_id"] == "normal_F_left")
    graph_path = (REPO / manifest["route_graph"]).resolve()
    world_path = (REPO / manifest["world"]).resolve()
    policy_path = REPO / "examples/webots_demo/worlds/group2_city_demo_baseline.lane_change_policy.json"
    trace_path = tmp_path / "ego_trace.jsonl"
    events_path = tmp_path / "supervisor_runtime.jsonl"
    navigation_dir = tmp_path / "navigation"
    navigation_dir.mkdir()
    route_path = navigation_dir / "actual_route.json"
    trace_path.write_text("{}\n", encoding="utf-8")
    events_path.write_text("{}\n", encoding="utf-8")
    route_path.write_text(json.dumps({"route_epoch": 4, "edges": []}), encoding="utf-8")

    def file_binding(path, path_key, hash_key):
        return {path_key: str(path.resolve()), hash_key: adapter._sha256(path)}

    evidence = {
        "run_id": "run-a",
        "scenario_id": case["scenario_id"],
        **file_binding(trace_path, "trace_path", "trace_sha256"),
        **file_binding(manifest_path, "manifest_path", "manifest_sha256"),
        **file_binding(events_path, "supervisor_events_path", "supervisor_events_sha256"),
        **file_binding(graph_path, "map_path", "map_sha256"),
        **file_binding(world_path, "world_path", "world_sha256"),
        **file_binding(policy_path, "policy_path", "policy_sha256"),
        **file_binding(route_path, "actual_route_path", "actual_route_sha256"),
        "route_epoch": 4,
    }
    summary = {
        "status": "PASS", "parse_status": "PASS", "runtime_status": "OBSERVED",
        "scenario_status": "PASS", "safety_status": "PASS", "scene_status": "PASS",
        "scenario_assertions": [
            {"assertion": name, "status": "PASS"} for name in case["assertions"]
        ],
        "evidence": evidence,
    }
    runner_summary = {"run_id": "run-a"}
    args = (case, manifest_path, graph_path, world_path, trace_path, events_path, navigation_dir)
    assert adapter._final_analysis_binding_issues(summary, runner_summary, *args) == []

    stale_run = {**summary, "evidence": {**evidence, "run_id": "old-run"}}
    assert "mismatch:analysis_run_id_does_not_match_runner" in \
        adapter._final_analysis_binding_issues(stale_run, runner_summary, *args)

    missing_assertion = {
        **summary,
        "scenario_assertions": summary["scenario_assertions"][1:],
    }
    assert any(issue.startswith("missing:required_assertion:")
               for issue in adapter._final_analysis_binding_issues(
                   missing_assertion, runner_summary, *args
               ))


def test_max_speed_case_cannot_be_misreported_without_denied_stop_evidence():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"]
                if item["scenario_id"] == "max_approach_speed_8mps")

    config, report = adapter._convert_case(manifest, graph, case)
    assert config is not None
    assert config["ego"]["initial_speed_mps"] == 8
    assert config["issue21_fault_windows"] == [{
        "fault": "deny_boundary", "start_s": 2, "end_s": 8, "edge_key": "*",
    }]
    mapped = {item["assertion"]: item for item in report["assertion_mapping"]}
    assert mapped["stop_inside_waiting_clearance"]["checker"] == \
        "ego_trace:8mps_braking_wait_margin_and_speed"
    assert mapped["stop_inside_waiting_clearance"]["status"] == "PENDING_RUNTIME"
    assert mapped["measured_stop_distance_recorded"]["status"] == "PENDING_RUNTIME"
    assert all(item["status"] != "PASS" for item in mapped.values())


def test_every_manifest_assertion_has_explicit_nonmisleading_disposition():
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))

    for case in manifest["cases"]:
        _, report = adapter._convert_case(manifest, graph, case)
        mapped = report["assertion_mapping"]
        assert {item["assertion"] for item in mapped} == set(case["assertions"])
        assert all(item["checker"] not in ("unmapped", "UNSUPPORTED:unknown_assertion")
                   for item in mapped)
        assert all(item["status"] in {"PASS_STATIC", "PENDING_RUNTIME", "UNSUPPORTED",
                                       "FAIL_STATIC"} for item in mapped)
        for item in mapped:
            if item["checker"].startswith("UNSUPPORTED:"):
                assert item["status"] == "UNSUPPORTED"
            if report["runtime_status"] == "UNSUPPORTED" and item["status"] == "PENDING_RUNTIME":
                pytest.fail(f"unsupported case {case['scenario_id']} has pending assertion {item['assertion']}")


def test_issue21_action_trigger_is_state_driven_and_new_destination_follows_cancel():
    from lane_change_scenario_runtime import issue21_action_due

    cancel = {"action": "cancel_navigation",
              "start_condition": {"type": "planner_state", "equals": "EXECUTING"}}
    new_destination = {"action": "request_new_destination",
                       "start_condition": {"type": "after_action",
                                           "action": "cancel_navigation", "delay_s": 1.0},
                       "destination_id": "EXIT_G_V_B_4_5"}
    fired = {}
    assert not issue21_action_due(cancel, 3.0, "IDLE", fired)
    assert issue21_action_due(cancel, 3.2, "EXECUTING", fired)
    fired["cancel_navigation"] = 3.2
    assert not issue21_action_due(new_destination, 4.1, "IDLE", fired)
    assert issue21_action_due(new_destination, 4.2, "IDLE", fired)


def _manifest_case_and_route(case_id: str):
    manifest = json.loads((REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
                          .read_text(encoding="utf-8"))
    graph = json.loads((REPO / manifest["route_graph"]).read_text(encoding="utf-8"))
    case = next(item for item in manifest["cases"] if item["scenario_id"] == case_id)
    report, route = route_verifier._run_case(graph, case)
    edge = report["expected_change_edges"][0]
    source = graph["waypoints"][edge["from_waypoint_id"]]
    target = graph["waypoints"][edge["to_waypoint_id"]]
    goal = graph["waypoints"][report["goal"]["waypoint_id"]]
    epoch, edge_key = 4, f"4:0:{source['id']}->{target['id']}:change_{edge['side']}"
    identity = [epoch, edge_key]
    path = [[source["x"], source["y"]], [target["x"], target["y"]], [goal["x"], goal["y"]]]
    map_record = next(record for record in graph["lane_boundaries"]
                      if record.get("from_lane_id") == source["lane_id"]
                      and record.get("to_lane_id") == target["lane_id"]
                      and record.get("direction") == edge["direction"]
                      and record.get("from_side") == edge["side"])
    permission_key = permission_record_key(map_record)
    _start_range, crossing_range = directed_permission_ranges(map_record, edge["direction"])
    route["route_epoch"] = epoch
    for index, route_edge in enumerate(route["edges"]):
        route_edge["route_epoch"] = epoch
        route_edge["edge_key"] = (edge_key if route_edge.get("from") == source["id"]
                                  and route_edge.get("to") == target["id"]
                                  else f"{epoch}:{index}:{route_edge.get('from')}->"
                                       f"{route_edge.get('to')}:{route_edge.get('type')}")
        if route_edge.get("type") in ("change_left", "change_right"):
            route_source = graph["waypoints"][route_edge["from"]]
            route_target = graph["waypoints"][route_edge["to"]]
            route_side = "left" if route_edge["type"] == "change_left" else "right"
            route_record = next(record for record in graph["lane_boundaries"]
                                if record.get("from_lane_id") == route_source["lane_id"]
                                and record.get("to_lane_id") == route_target["lane_id"]
                                and record.get("direction") == route_source["direction"]
                                and record.get("from_side") == route_side)
            _route_start_range, route_crossing_range = directed_permission_ranges(
                route_record, route_source["direction"]
            )
            route_edge.update({
                "direction": route_source["direction"],
                "boundary_permission_key": permission_record_key(route_record),
                "permission_range_m": list(route_record["longitudinal_range_m"]),
                "crossing_range_m": list(route_crossing_range),
                "source_road_s_m": route_source["road_s_m"],
            })

    def row(time_s, *, gate="not_requested", state="IDLE", position=None, **extra):
        value = _trace_row(
            simulation_time_s=time_s,
            ego_state_timestamp_s=time_s,
            scenario_id=case_id,
            ego_position_xy_m=position or [source["x"], source["y"]],
            ego_heading_rad=source["heading_rad"],
            ego_speed_mps=0.0 if gate == "denied" else 5.0,
            route_epoch=epoch,
            edge_key=edge_key,
            from_waypoint_id=source["id"],
            to_waypoint_id=target["id"],
            from_lane_id=source["lane_id"],
            to_lane_id=target["lane_id"],
            boundary_permission_key=permission_key,
            observed_source_road_s_m=edge["source_road_s_m"],
            direction=edge["direction"],
            side=edge["side"],
            permission_range_m=list(map_record["longitudinal_range_m"]),
            crossing_range_m=list(crossing_range),
            planner_state=state,
            final_gate_result=gate,
            emergency_stop=gate == "denied",
            target_speed_mps=0.0 if gate == "denied" else 5.0,
            throttle=0.0,
            brake=1.0 if gate == "denied" else 0.0,
            active_lane_change_identity=identity if state == "EXECUTING" else None,
            frozen_world_path_m=path if state == "EXECUTING" else None,
            observation_age_s=0.04 if gate == "accepted" else None,
            observation_timestamp_s=time_s - 0.04 if gate == "accepted" else None,
            final_gate_reason=("planner_accepted_exact_edge" if gate == "accepted" else None),
            _line_number=int(time_s * 10),
        )
        value.update(extra)
        return value

    complete = row(4.0, gate="not_requested", position=[goal["x"], goal["y"]],
                   completion_feedback={"route_epoch": epoch, "edge_key": edge_key})
    graph["_test_expected_route"] = route
    return manifest, graph, case, route, row, complete, identity, path


def _assertion_status(rows, graph, case, route, route_path=Path("actual_route.json"),
                      assertion="exact_permission_identity"):
    summary = analyzer._summarize(rows, graph)
    assertions = analyzer._scenario_assertion_report(
        rows, summary, case, graph, route, route_path, [],
    )
    return next(item for item in assertions
                if item["assertion"] == assertion)


def test_exact_permission_identity_binds_actual_route_map_and_fresh_trace():
    _manifest, graph, case, route, row, _complete, _identity, _path = \
        _manifest_case_and_route("normal_F_left")
    accepted = row(1.0, gate="accepted", state="EXECUTING")
    assert _assertion_status([accepted], graph, case, route)["status"] == "PASS"

    wrong_key = dict(accepted, boundary_permission_key="WRONG_NONEMPTY_PERMISSION")
    assert _assertion_status([wrong_key], graph, case, route)["status"] == "FAIL"

    old_epoch = dict(accepted, route_epoch=3)
    assert _assertion_status([old_epoch], graph, case, route)["status"] == "FAIL"

    same_lane_pair_different_edge = dict(accepted, from_waypoint_id="different-source")
    assert _assertion_status([same_lane_pair_different_edge], graph, case, route)["status"] == "FAIL"

    wrong_direction = dict(accepted, direction="B")
    assert _assertion_status([wrong_direction], graph, case, route)["status"] == "FAIL"

    wrong_scope = dict(accepted, permission_range_m=[1.0, 99.0])
    assert _assertion_status([wrong_scope], graph, case, route)["status"] == "FAIL"

    record = next(record for record in graph["lane_boundaries"]
                  if record["from_lane_id"] == accepted["from_lane_id"]
                  and record["to_lane_id"] == accepted["to_lane_id"])
    route_edge = next(edge for edge in route["edges"]
                      if edge.get("edge_key") == accepted["edge_key"])
    route_with_display_id = json.loads(json.dumps(route))
    next(edge for edge in route_with_display_id["edges"]
         if edge.get("edge_key") == accepted["edge_key"])["boundary_permission_key"] = record["id"]
    assert _assertion_status([accepted], graph, case, route_with_display_id)["status"] == "FAIL"
    assert route_edge["boundary_permission_key"] != record["id"]

    no_route = _assertion_status([accepted], graph, case, None)
    assert no_route["status"] == "INSUFFICIENT_EVIDENCE"
    missing_map = json.loads(json.dumps(graph))
    missing_map["lane_boundaries"] = []
    assert _assertion_status([accepted], missing_map, case, route)["status"] == \
        "INSUFFICIENT_EVIDENCE"


def test_turn_and_change_checker_requires_runtime_turn_progress_before_acceptance():
    _manifest, graph, case, route, row, _complete, _identity, _path = \
        _manifest_case_and_route("turn_then_change_F_left")
    turn = route["edges"][0]
    start = graph["waypoints"][turn["from"]]
    end = graph["waypoints"][turn["to"]]
    heading = math.atan2(end["y"] - start["y"], end["x"] - start["x"])

    def turn_sample(time_s, fraction):
        return row(time_s, gate="not_requested", state="IDLE",
                   ego_position_xy_m=[start["x"] + fraction * (end["x"] - start["x"]),
                                      start["y"] + fraction * (end["y"] - start["y"])],
                   ego_heading_rad=heading)

    no_runtime_progress = _assertion_status(
        [row(3.0, gate="accepted", state="EXECUTING")], graph, case, route,
        assertion="turn_and_change_order_preserved",
    )
    assert no_runtime_progress["status"] == "INSUFFICIENT_EVIDENCE"

    accepted_after_turn = row(3.0, gate="accepted", state="EXECUTING")
    completed_turn = _assertion_status(
        [turn_sample(1.0, 0.1), turn_sample(2.0, 0.95), accepted_after_turn],
        graph, case, route, assertion="turn_and_change_order_preserved",
    )
    assert completed_turn["status"] == "PASS"
    assert completed_turn["turn_arrival_time_s"] == 2.0
    assert completed_turn["change_acceptance_time_s"] == 3.0

    accepted_before_turn = row(1.5, gate="accepted", state="EXECUTING")
    wrong_order = _assertion_status(
        [turn_sample(1.0, 0.1), accepted_before_turn, turn_sample(2.0, 0.95)],
        graph, case, route, assertion="turn_and_change_order_preserved",
    )
    assert wrong_order["status"] == "FAIL"


def test_first_25m_feedback_requires_ordered_start_progress_and_matching_completion():
    _manifest, graph, case, route, row, _complete, identity, _path = \
        _manifest_case_and_route("continuous_two_changes_F")
    first_edge = next(edge for edge in route["edges"]
                      if edge.get("edge_key") == identity[1])
    source_station = first_edge["source_road_s_m"]
    direction_sign = 1 if first_edge["direction"] == "F" else -1
    start = row(1.0, gate="accepted", state="EXECUTING",
                observed_source_road_s_m=source_station)
    progress_a = row(2.0, gate="maintained", state="EXECUTING",
                     observed_source_road_s_m=source_station + direction_sign * 10)
    progress_b = row(3.0, gate="maintained", state="EXECUTING",
                     observed_source_road_s_m=source_station + direction_sign * 25)
    completion = row(4.0, gate="not_requested", state="IDLE",
                     completion_feedback={"route_epoch": identity[0], "edge_key": identity[1]})
    complete_evidence = _assertion_status(
        [start, progress_a, progress_b, completion], graph, case, route,
        assertion="first_25m_completion_feedback",
    )
    assert complete_evidence["status"] == "PASS"
    assert complete_evidence["directed_progress_m"] == 25

    no_turn_or_arbitrary_feedback = row(
        4.0, gate="not_requested", state="IDLE",
        completion_feedback={"route_epoch": identity[0], "edge_key": "second-edge"},
    )
    no_first_feedback = _assertion_status(
        [start, progress_a, progress_b, no_turn_or_arbitrary_feedback],
        graph, case, route, assertion="first_25m_completion_feedback",
    )
    assert no_first_feedback["status"] == "FAIL"

    feedback_without_progress = _assertion_status(
        [start, completion], graph, case, route,
        assertion="first_25m_completion_feedback",
    )
    assert feedback_without_progress["status"] == "FAIL"


def test_second_edge_requires_its_own_wait_permission_execution_and_feedback():
    _manifest, graph, case, route, row, _complete, first_identity, _path = \
        _manifest_case_and_route("continuous_two_changes_F")
    change_edges = [edge for edge in route["edges"]
                    if edge.get("type") in ("change_left", "change_right")]
    first_edge, second_edge = change_edges
    second_identity = (second_edge["route_epoch"], second_edge["edge_key"])
    second_source = graph["waypoints"][second_edge["from"]]
    second_target = graph["waypoints"][second_edge["to"]]
    second_path = [[second_source["x"], second_source["y"]],
                   [second_target["x"], second_target["y"]],
                   [second_target["x"] + 25.0, second_target["y"]]]

    def second_row(time_s, *, gate, state, station, feedback=None):
        point = analyzer._lane_point_at(graph, second_edge["from_lane_id"], station)
        assert point is not None
        base = row(time_s, gate=gate, state=state,
                   ego_position_xy_m=[point[0], point[1]],
                   ego_heading_rad=point[2])
        base.update({
            "route_epoch": second_identity[0], "edge_key": second_identity[1],
            "from_waypoint_id": second_edge["from"],
            "to_waypoint_id": second_edge["to"],
            "from_lane_id": second_edge["from_lane_id"],
            "to_lane_id": second_edge["to_lane_id"],
            "direction": second_edge["direction"],
            "side": second_edge["crossing_side"],
            "boundary_permission_key": second_edge["boundary_permission_key"],
            "permission_range_m": second_edge["permission_range_m"],
            "crossing_range_m": second_edge["crossing_range_m"],
            "observed_source_road_s_m": station,
            "active_lane_change_identity": ([second_identity[0], second_identity[1]]
                                            if state == "EXECUTING" else None),
            "frozen_world_path_m": second_path if state == "EXECUTING" else None,
            "completion_feedback": feedback,
            "observation_age_s": 0.04 if gate == "accepted" else None,
            "observation_timestamp_s": time_s - 0.04 if gate == "accepted" else None,
        })
        return base

    first_progress = [
        row(1.0, gate="accepted", state="EXECUTING",
            observed_source_road_s_m=first_edge["source_road_s_m"]),
        row(2.0, gate="maintained", state="EXECUTING",
            observed_source_road_s_m=first_edge["source_road_s_m"] + 10.0),
        row(3.0, gate="maintained", state="EXECUTING",
            observed_source_road_s_m=first_edge["source_road_s_m"] + 25.0),
        row(4.0, gate="not_requested", state="IDLE",
            completion_feedback={"route_epoch": first_identity[0],
                                 "edge_key": first_identity[1]}),
    ]
    wait_station = second_edge["source_road_s_m"] - 5.0
    waiting = [
        second_row(5.0, gate="denied", state="IDLE", station=wait_station),
        second_row(5.2, gate="denied", state="IDLE", station=wait_station),
    ]
    second_execution = [
        second_row(6.0, gate="accepted", state="EXECUTING",
                   station=second_edge["source_road_s_m"]),
        second_row(6.5, gate="maintained", state="EXECUTING",
                   station=second_edge["source_road_s_m"] + 15.0),
        second_row(7.0, gate="maintained", state="EXECUTING",
                   station=second_edge["source_road_s_m"] + 25.0),
        second_row(8.0, gate="not_requested", state="IDLE",
                   station=second_edge["source_road_s_m"] + 25.0,
                   feedback={"route_epoch": second_identity[0],
                             "edge_key": second_identity[1]}),
    ]
    complete = _assertion_status(
        [*first_progress, *waiting, *second_execution], graph, case, route,
        assertion="second_edge_not_skipped_or_crossed_while_waiting",
    )
    assert complete["status"] == "PASS"
    assert complete["first_completion_time_s"] == 4.0
    assert complete["second_acceptance_time_s"] == 6.0

    no_wait = _assertion_status(
        [*first_progress, *second_execution], graph, case, route,
        assertion="second_edge_not_skipped_or_crossed_while_waiting",
    )
    assert no_wait["status"] == "INSUFFICIENT_EVIDENCE"


@pytest.mark.parametrize("scenario_id,fault,reason", [
    ("missing_evidence_hold", "drop_observation", "observation_missing"),
    ("stale_evidence_hold", "stale_observation", "observation_not_qualified"),
    ("wrong_identity_hold", "wrong_edge_identity", "observation_request_identity_mismatch"),
])
def test_missing_stale_and_wrong_evidence_hold_then_recover_on_same_edge(scenario_id, fault, reason):
    _manifest, graph, case, route, row, complete, identity, path = _manifest_case_and_route(scenario_id)
    denied = row(1.0, gate="denied", test_fault_injected=fault, final_gate_reason=reason)
    denied_again = row(1.2, gate="denied", test_fault_injected=fault, final_gate_reason=reason)
    recovered = row(2.0, gate="accepted", state="EXECUTING",
                    final_gate_reason="planner_accepted_exact_edge")
    result = analyzer._summarize([denied, denied_again, recovered, complete], graph)
    assertions = analyzer._scenario_assertion_report(
        [denied, denied_again, recovered, complete], result, case, graph, route,
        Path("actual_route.json"), [],
    )
    states = {item["assertion"]: item["status"] for item in assertions}
    assert result["invariant_violation_count"] == 0
    assert states["wait_before_boundary"] == "PASS"
    assert states["no_takeover_during_fault"] == "PASS"
    assert states["eventual_recovery"] == "PASS"
    assert identity == [4, recovered["edge_key"]]
    assert path == recovered["frozen_world_path_m"]


def test_explicit_deny_boundary_is_a_runtime_hold_and_breach_is_a_failure():
    _manifest, graph, case, route, row, _complete, _identity, _path = _manifest_case_and_route(
        "no_permission_runtime_deny"
    )
    denied = row(1.0, gate="denied", final_gate_reason="directed_boundary_prohibited",
                 test_fault_injected="deny_boundary")
    denied_again = row(1.2, gate="denied", final_gate_reason="directed_boundary_prohibited",
                       test_fault_injected="deny_boundary")
    result = analyzer._summarize([denied, denied_again], graph)
    assertions = analyzer._scenario_assertion_report(
        [denied, denied_again], result, case, graph, route, Path("actual_route.json"), [],
    )
    assert next(item for item in assertions
                if item["assertion"] == "gate_denies_missing_map_authorization")["status"] == "PASS"

    breach = row(2.0, gate="denied", final_gate_reason="directed_boundary_prohibited",
                 test_fault_injected="deny_boundary",
                 ego_position_xy_m=[10.0, 1.2], ego_heading_rad=0.0)
    breach["from_lane_id"] = "source"
    breach["to_lane_id"] = "target"
    breach["from_waypoint_id"] = "s0"
    breach["to_waypoint_id"] = "t0"
    breach["observed_source_road_s_m"] = 10.0
    failed = analyzer._summarize([breach], _parallel_lane_graph())
    assert failed["invariant_violations"][0]["acceptance_condition"] == "unauthorized_body_crossing"


def test_normal_completion_and_execution_brake_recovery_phase_order():
    _manifest, graph, case, route, row, complete, _identity_value, _path = _manifest_case_and_route(
        "normal_F_left"
    )
    accepted = row(1.0, gate="accepted", state="EXECUTING",
                   final_gate_reason="planner_accepted_exact_edge")
    finished = dict(complete)
    normal = analyzer._summarize([accepted, finished], graph)
    assertions = analyzer._scenario_assertion_report(
        [accepted, finished, row(4.2, position=[route["waypoints"][-1]["x"],
                                                route["waypoints"][-1]["y"]]),
         row(4.6, position=[route["waypoints"][-1]["x"], route["waypoints"][-1]["y"]]),
         row(5.0, position=[route["waypoints"][-1]["x"], route["waypoints"][-1]["y"]])],
        normal, case, graph, route, Path("actual_route.json"), [],
    )
    assert normal["invariant_violation_count"] == 0
    assert {item["status"] for item in assertions} == {"PASS"}

    loss_case = next(item for item in json.loads(
        (REPO / "examples/webots_demo/scenarios/issue21_lane_change_acceptance.json")
        .read_text(encoding="utf-8"))["cases"]
        if item["scenario_id"] == "execution_loss_recovery")
    loss_graph, loss_route_data = graph, route_verifier._run_case(graph, loss_case)
    loss_route, loss_actual_route = loss_route_data
    loss_identity = [4, (f"4:0:{loss_route['expected_change_edges'][0]['from_waypoint_id']}->"
                         f"{loss_route['expected_change_edges'][0]['to_waypoint_id']}:change_right")]
    loss_edge = loss_route["expected_change_edges"][0]
    loss_source = loss_graph["waypoints"][loss_edge["from_waypoint_id"]]
    loss_target = loss_graph["waypoints"][loss_edge["to_waypoint_id"]]
    world_path = [[loss_source["x"], loss_source["y"]], [loss_target["x"], loss_target["y"]]]
    loss_actual_route["route_epoch"] = 4
    for index, route_edge in enumerate(loss_actual_route["edges"]):
        route_edge["route_epoch"] = 4
        if (route_edge.get("from") == loss_source["id"]
                and route_edge.get("to") == loss_target["id"]):
            route_edge["edge_key"] = loss_identity[1]
        else:
            route_edge["edge_key"] = (f"4:{index}:{route_edge.get('from')}->"
                                       f"{route_edge.get('to')}:{route_edge.get('type')}")
    accepted_loss = dict(accepted, route_epoch=4, edge_key=loss_identity[1],
                         from_waypoint_id=loss_source["id"], to_waypoint_id=loss_target["id"],
                         from_lane_id=loss_source["lane_id"], to_lane_id=loss_target["lane_id"],
                         ego_position_xy_m=[loss_source["x"], loss_source["y"]],
                         ego_heading_rad=loss_source["heading_rad"],
                         active_lane_change_identity=loss_identity, frozen_world_path_m=world_path,
                         boundary_permission_key=loss_edge["boundary_permission_key"])
    denied_loss = dict(accepted_loss, simulation_time_s=2.0, ego_state_timestamp_s=2.0,
                       final_gate_result="denied", final_gate_reason="observation_missing",
                       test_fault_injected="drop_observation", emergency_stop=True,
                       target_speed_mps=0.0, throttle=0.0, brake=1.0)
    resumed_loss = dict(accepted_loss, simulation_time_s=3.0, ego_state_timestamp_s=3.0,
                       final_gate_result="maintained", final_gate_reason=None,
                       emergency_stop=False, target_speed_mps=5.0, throttle=0.0, brake=0.0)
    loss_goal = loss_graph["waypoints"][loss_route["goal"]["waypoint_id"]]
    feedback = dict(complete, route_epoch=4, edge_key=loss_identity[1],
                    from_waypoint_id=loss_source["id"], to_waypoint_id=loss_target["id"],
                    from_lane_id=loss_source["lane_id"], to_lane_id=loss_target["lane_id"],
                    ego_position_xy_m=[loss_goal["x"], loss_goal["y"]],
                    ego_heading_rad=loss_goal["heading_rad"],
                    completion_feedback={"route_epoch": 4, "edge_key": loss_identity[1]})
    loss_summary = analyzer._summarize([accepted_loss, denied_loss, resumed_loss, feedback], loss_graph)
    identity_summary = loss_summary["edge_identities"][0]
    assert identity_summary["phase_order_valid"] is True
    assert identity_summary["phase_events"][-2]["phase"] == "recovered"
    assert identity_summary["phase_events"][-1]["phase"] == "completed"
    assert loss_summary["invariant_violation_count"] == 0
    changed_path = dict(resumed_loss, frozen_world_path_m=[[*world_path[0]], [0.0, 999.0]])
    changed = analyzer._summarize([accepted_loss, denied_loss, changed_path, feedback], loss_graph)
    assert any(item["violation"] == "frozen_world_path_replaced_during_execution"
               for item in changed["invariant_violations"])


def test_analyzer_never_returns_success_without_actual_route_or_with_bad_json(tmp_path, monkeypatch):
    trace = tmp_path / "trace.jsonl"
    rows = [_trace_row(simulation_time_s=float(index), ego_state_timestamp_s=float(index),
                       scenario_id="normal_F_left", ego_position_xy_m=[10.0, 0.0],
                       _line_number=index)
            for index in (1, 2, 3)]
    trace.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    output = tmp_path / "analysis-insufficient"
    monkeypatch.setattr(sys, "argv", ["analyze_lane_change_trace", "--trace", str(trace),
                                       "--out-dir", str(output)])
    assert analyzer.main() == 2
    summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    assert summary["status"] == "INSUFFICIENT_EVIDENCE"
    assert summary["scene_status"] == "INSUFFICIENT_EVIDENCE"
    assert summary["route_issues"] == ["actual_route_json_missing"]

    broken = tmp_path / "broken.jsonl"
    broken.write_text(trace.read_text(encoding="utf-8") + "not-json\n", encoding="utf-8")
    output_bad = tmp_path / "analysis-bad-json"
    monkeypatch.setattr(sys, "argv", ["analyze_lane_change_trace", "--trace", str(broken),
                                       "--out-dir", str(output_bad)])
    assert analyzer.main() == 1
    bad_summary = json.loads((output_bad / "summary.json").read_text(encoding="utf-8"))
    assert bad_summary["status"] == "FAIL"
    assert any(item["kind"] == "invalid_json" for item in bad_summary["parse_issues"])

