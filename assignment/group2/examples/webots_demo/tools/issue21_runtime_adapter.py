"""Thin Issue #21 manifest adapter for the bounded Issue #22 Webots runner."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
CONTROLLER = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(TOOLS), str(CONTROLLER)]

import run_issue22_scenario as bounded_runner
import verify_issue21_scenario as route_verifier

DEFAULT_MANIFEST = REPO / "examples" / "webots_demo" / "scenarios" / "issue21_lane_change_acceptance.json"

CHECKER_BY_ASSERTION = {
    "expected_edge_in_a_star_route": "preflight_and_actual_route:exact_edge_identity",
    "exact_permission_identity": "actual_route+map+trace:permission_record_hash_and_scope",
    "lane_change_complete": "ego_trace:matching_completion_feedback",
    "no_change_path_is_not_misreported_as_change_success": "preflight:permission_filtered_graph_route",
    "gate_denies_missing_map_authorization": "ego_trace:explicit_deny_boundary_or_map_rejection",
    "wait_before_boundary": "ego_trace:denied_body_margin_nonnegative",
    "no_takeover_during_fault": "ego_trace:fault_window_and_planner_state",
    "eventual_recovery": "ego_trace:hold_then_same_edge_recovery",
    "held_before_boundary": "ego_trace:hold_precedes_body_boundary_crossing",
    "correct_fresh_evidence_reauthorizes_same_route_edge": "ego_trace:hold_then_fresh_same_edge_acceptance",
    "frozen_world_path_retained": "ego_trace:frozen_path_hash_stable_during_execution",
    "emergency_brake_output": "ego_trace:emergency_stop_target_throttle_brake",
    "fresh_same_edge_evidence_resumes": "ego_trace:held_execution_then_same_identity_resume",
    "old_authorization_stays_revoked": "supervisor_events_and_trace:cancel_epoch_revocation",
    "fixed_world_path_brakes": "ego_trace:frozen_path_and_brake_during_cancel",
    "old_feedback_not_consumed_by_new_epoch": "supervisor_events:completion_feedback_epoch_match",
    "candidate_inside_start_interval": "actual_route_and_trace:directional_candidate_range",
    "full_crossing_inside_marked_range": "ego_trace:full_25m_crossing_range",
    "turn_precedes_change_edge": "actual_route:turn_before_change_order",
    "turn_and_change_order_preserved": "actual_route+trace:turn_progress_before_change_acceptance",
    "both_edges_in_ordered_a_star_route": "actual_route:two_exact_edges_in_order",
    "first_25m_completion_feedback": "actual_route+trace:first_edge_start_progress_completion",
    "second_edge_not_skipped_or_crossed_while_waiting": "actual_route+trace:second_edge_wait_completion_correlation",
    "stop_inside_waiting_clearance": "ego_trace:8mps_braking_wait_margin_and_speed",
    "no_boundary_crossing_before_authorization": "ego_trace:authorization_before_negative_body_margin",
    "measured_stop_distance_recorded": "ego_trace:measured_speed_and_stop_distance",
}


DEFAULT_SIMULATION_TIME_S = 120.0
DEFAULT_WALL_TIME_S = 180.0


def _apply_budget(config: dict, info: dict, *, simulation_time_s: float | None,
                  wall_time_s: float | None) -> None:
    """Apply an explicit run budget; it changes when the run stops, never what passes."""
    if simulation_time_s is not None:
        if not math.isfinite(simulation_time_s) or simulation_time_s <= 0:
            raise ValueError("simulation_time_s must be positive")
        config["limits"]["simulation_time_s"] = float(simulation_time_s)
        config["stop_condition"] = {"type": "simulation_time", "at_s": float(simulation_time_s)}
    if wall_time_s is not None:
        if not math.isfinite(wall_time_s) or wall_time_s <= 0:
            raise ValueError("wall_time_s must be positive")
        config["limits"]["wall_time_s"] = float(wall_time_s)
    info["run_budget"] = {"limits": dict(config["limits"]),
                          "stop_condition": dict(config["stop_condition"]),
                          "overridden": simulation_time_s is not None or wall_time_s is not None}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _final_analysis_binding_issues(
    summary: dict,
    runner_summary: dict,
    case: dict,
    manifest_path: Path,
    graph_path: Path,
    world_path: Path,
    trace_path: Path,
    events_path: Path,
    navigation_dir: Path,
) -> list[str]:
    """Require a PASS summary to describe this run's complete evidence set."""
    issues = []
    for field in ("parse_status", "runtime_status", "scenario_status", "safety_status", "scene_status"):
        expected = "OBSERVED" if field == "runtime_status" else "PASS"
        if summary.get(field) != expected:
            issues.append(f"missing:summary_{field}_not_{expected.lower()}")

    required = set(case.get("assertions", []))
    assertion_rows = summary.get("scenario_assertions")
    if not isinstance(assertion_rows, list):
        issues.append("missing:scenario_assertions")
        assertion_rows = []
    observed = {}
    for row in assertion_rows:
        if not isinstance(row, dict) or not isinstance(row.get("assertion"), str):
            continue
        name = row["assertion"]
        if name in required:
            if name in observed:
                issues.append(f"mismatch:duplicate_required_assertion:{name}")
            observed[name] = row
    for name in sorted(required - observed.keys()):
        issues.append(f"missing:required_assertion:{name}")
    for name, row in observed.items():
        if row.get("status") != "PASS":
            status = row.get("status")
            kind = "mismatch" if status == "FAIL" else "missing"
            issues.append(f"{kind}:required_assertion_not_passed:{name}:{status}")

    evidence = summary.get("evidence")
    if not isinstance(evidence, dict):
        return [*issues, "missing:evidence_object"]
    expected_run_id = runner_summary.get("run_id")
    if not isinstance(expected_run_id, str) or not expected_run_id:
        issues.append("missing:runner_run_id")
    elif not isinstance(evidence.get("run_id"), str) or not evidence.get("run_id"):
        issues.append("missing:analysis_run_id")
    elif evidence.get("run_id") != expected_run_id:
        issues.append("mismatch:analysis_run_id_does_not_match_runner")
    if not isinstance(evidence.get("scenario_id"), str) or not evidence.get("scenario_id"):
        issues.append("missing:analysis_scenario_id")
    elif evidence.get("scenario_id") != case.get("scenario_id"):
        issues.append("mismatch:analysis_scenario_id_does_not_match_manifest_case")

    policy_path = (REPO / "examples/webots_demo/worlds"
                   / "group2_city_demo_baseline.lane_change_policy.json").resolve()
    expected_files = {
        "trace": (trace_path, "trace_path", "trace_sha256"),
        "manifest": (manifest_path, "manifest_path", "manifest_sha256"),
        "supervisor_events": (events_path, "supervisor_events_path", "supervisor_events_sha256"),
        "map": (graph_path, "map_path", "map_sha256"),
        "world": (world_path, "world_path", "world_sha256"),
        "policy": (policy_path, "policy_path", "policy_sha256"),
    }
    for name, (expected_path, path_field, hash_field) in expected_files.items():
        observed_path = evidence.get(path_field)
        if not isinstance(observed_path, str) or not observed_path:
            issues.append(f"missing:{path_field}")
        elif Path(observed_path).resolve() != expected_path.resolve():
            issues.append(f"mismatch:{path_field}")
        observed_hash = evidence.get(hash_field)
        if not isinstance(observed_hash, str) or len(observed_hash) != 64:
            issues.append(f"missing:{hash_field}")
        elif not expected_path.is_file() or observed_hash.lower() != _sha256(expected_path):
            issues.append(f"mismatch:{hash_field}")

    route_value = evidence.get("actual_route_path")
    route_hash = evidence.get("actual_route_sha256")
    route_epoch = evidence.get("route_epoch")
    if not isinstance(route_value, str) or not route_value:
        issues.append("missing:actual_route_path")
    else:
        route_path = Path(route_value).resolve()
        try:
            route_path.relative_to(navigation_dir.resolve())
        except ValueError:
            issues.append("mismatch:actual_route_outside_current_navigation_output")
        if not route_path.is_file():
            issues.append("missing:actual_route_file")
        elif not isinstance(route_hash, str) or len(route_hash) != 64:
            issues.append("missing:actual_route_sha256")
        elif route_hash.lower() != _sha256(route_path):
            issues.append("mismatch:actual_route_sha256")
        else:
            try:
                actual_route = json.loads(route_path.read_text(encoding="utf-8"))
            except (OSError, TypeError, ValueError):
                issues.append("missing:actual_route_json")
            else:
                actual_epoch = actual_route.get("route_epoch")
                if (not isinstance(actual_epoch, int) or isinstance(actual_epoch, bool)
                        or route_epoch != actual_epoch):
                    issues.append("mismatch:actual_route_epoch")
    return issues


def _action_config(actions: list[dict]) -> list[dict]:
    result = []
    for action in actions:
        start = action.get("start_condition")
        if start is None:
            start = {"type": "simulation_time", "at_s": float(action["start_s"])}
        item = {"action": action["action"], "start_condition": start}
        if action.get("destination_id"):
            item["destination_id"] = action["destination_id"]
        result.append(item)
    return result


def _fault_config(case: dict) -> dict:
    return {
        "schema_version": 1,
        "test_only": True,
        "enabled": bool(case.get("fault_windows")),
        "windows": [
            {key: value for key, value in fault.items()
             if key in {"fault", "start_s", "end_s", "start_condition", "duration_s"}}
            | {"edge_key": "*"}
            for fault in case.get("fault_windows", [])
        ],
    }


def _unsupported_reasons(case: dict, route: dict | None) -> list[str]:
    selection = case.get("route_selection", {})
    if selection.get("mode") == "a_star_without_permission":
        return ["runtime_no_permission_case_requires_a_pending_candidate; static filtering remains separate"]
    edges = selection.get("edges", [])
    if not isinstance(edges, list) or not edges:
        return ["manifest route preflight did not produce required change edges"]
    if not isinstance(route, dict) or not route.get("edges"):
        return ["manifest route preflight did not produce a route"]
    unsupported = [assertion for assertion in case.get("assertions", [])
                   if CHECKER_BY_ASSERTION.get(assertion, "UNSUPPORTED").startswith("UNSUPPORTED:")]
    return [f"assertion has no runtime checker: {item}" for item in unsupported]


def _convert_case(manifest: dict, graph: dict, case: dict) -> tuple[dict | None, dict]:
    details, route = route_verifier._run_case(graph, case)
    unsupported = _unsupported_reasons(case, route)
    faults = _fault_config(case)
    route_edges = route.get("edges", []) if isinstance(route, dict) else []
    expected_change_edges = details.get("expected_change_edges", [])
    expected_sequence = [
        (edge.get("from_waypoint_id"), edge.get("to_waypoint_id"), edge.get("edge_type"))
        for edge in expected_change_edges
    ]
    actual_sequence = [(edge.get("from"), edge.get("to"), edge.get("type"))
                       for edge in route_edges if isinstance(edge, dict)]
    ordered_positions = [actual_sequence.index(edge) for edge in expected_sequence
                         if edge in actual_sequence]
    expected_sequence_present = (len(ordered_positions) == len(expected_sequence)
                                 and ordered_positions == sorted(ordered_positions))
    assertion_map = []
    for name in case.get("assertions", []):
        checker = CHECKER_BY_ASSERTION.get(name, "UNSUPPORTED:unknown_assertion")
        if checker.startswith("UNSUPPORTED:"):
            status = "UNSUPPORTED"
        elif name == "no_change_path_is_not_misreported_as_change_success":
            status = ("PASS_STATIC" if details.get("status") == "PASS_STATIC_NO_CHANGE_GRAPH"
                      else "FAIL_STATIC")
        elif name == "both_edges_in_ordered_a_star_route":
            status = ("PASS_STATIC" if route and expected_sequence_present
                      else "FAIL_STATIC")
        elif unsupported:
            status = "UNSUPPORTED"
        else:
            status = "PENDING_RUNTIME"
        assertion_map.append({"assertion": name, "checker": checker, "status": status})
    adapter_info = {
        "scenario_id": case.get("scenario_id"),
        "static_route_status": ("PASS_STATIC" if route
                                 or details.get("status") == "PASS_STATIC_NO_CHANGE_GRAPH"
                                 else "FAIL_PREFLIGHT"),
        "runtime_status": "UNSUPPORTED" if unsupported else "SUPPORTED_PENDING_RUNTIME",
        "unsupported_reasons": unsupported,
        "manifest_fields_consumed": [
            "ego.start_offset_m", "ego.speed_mps", "route_selection", "request_trigger",
            "fault_windows", "actions", "assertions",
        ],
        "assertion_mapping": assertion_map,
        "expected_route": route,
        "route_selection_details": details,
    }
    if unsupported:
        return None, adapter_info
    graph_path = (REPO / manifest["route_graph"]).resolve()
    world_path = (REPO / manifest["world"]).resolve()
    policy_path = (REPO / "examples/webots_demo/worlds"
                   / "group2_city_demo_baseline.lane_change_policy.json").resolve()
    selectors = case["route_selection"]["edges"]
    required_edges = details["expected_change_edges"]
    selector = selectors[0]
    required = required_edges[0]
    source = graph["waypoints"][required["from_waypoint_id"]]
    target = graph["waypoints"][required["to_waypoint_id"]]
    goal = graph["waypoints"][details["goal"]["waypoint_id"]]
    heading = float(source["heading_rad"])
    pose = details["start"]
    speed = float(case["ego"]["speed_mps"])
    config = {
        "schema_version": 1,
        "test_only": True,
        "scenario_id": case["scenario_id"],
        "scene": {
            "world": str(world_path.relative_to(REPO)), "world_sha256": _sha256(world_path),
            "policy": str(policy_path.relative_to(REPO)), "policy_sha256": _sha256(policy_path),
            "waypoint_graph": str(graph_path.relative_to(REPO)),
            "waypoint_graph_sha256": _sha256(graph_path),
        },
        "actor_registry": {"source": "city_world_controllerArgs", "expected_count": 58},
        "lane_change": {
            "road_id": selector["road_id"],
            "from_lane_id": source["lane_id"], "to_lane_id": target["lane_id"],
            "direction": selector["direction"], "side": selector["side"],
            "from_waypoint_id": source["id"], "to_waypoint_id": target["id"],
            "goal_waypoint_id": goal["id"],
            "lane_tangent_xy": [math.cos(heading), math.sin(heading)],
            "target_lane_reference_xy_m": [goal["x"], goal["y"]],
        },
        "ego": {
            "initial_pose": {"x_m": pose["position_xy_m"][0], "y_m": pose["position_xy_m"][1],
                             "z_m": 0.65, "heading_rad": pose["heading_rad"]},
            "initial_speed_mps": speed, "target_speed_mps": max(0.1, speed),
        },
        "actors": [],
        "navigation_request": {
            "from_waypoint_id": source["id"],
            "to_waypoint_id": target["id"],
            "goal_waypoint_id": goal["id"],
            **({"required_lane_change_edges": [
                {"from_waypoint_id": item["from_waypoint_id"],
                 "to_waypoint_id": item["to_waypoint_id"]}
                for item in required_edges
            ]} if len(required_edges) > 1 else {}),
        },
        "request_trigger": case["request_trigger"],
        "issue21_actions": _action_config(case.get("actions", [])),
        "issue21_fault_windows": faults["windows"],
        "faults": [],
        "limits": {"simulation_time_s": DEFAULT_SIMULATION_TIME_S,
                   "wall_time_s": DEFAULT_WALL_TIME_S},
        "expected": {
            "gate_branch": ("navigation_cancelled_during_change_hold_fixed_path"
                            if case["scenario_id"] == "cancel_then_replan"
                            else "planner_accepted_exact_edge"),
            "outcome": ("deny" if case["scenario_id"] == "cancel_then_replan"
                        else "lane_change_complete"),
        },
        "stop_condition": {"type": "simulation_time", "at_s": DEFAULT_SIMULATION_TIME_S},
        "tolerances": {
            "lane_center_error_m": 0.75, "speed_mps": 0.75, "gap_m": 1.0,
            "closing_speed_mps": 1.0, "ttc_s": 0.35,
            "actor_velocity_derivative_mps": 1.0, "stable_window_s": 0.75,
        },
    }
    adapter_info["fault_config"] = faults
    adapter_info["converted_request"] = config["navigation_request"]
    adapter_info["converted_ego"] = config["ego"]
    return config, adapter_info


def run_case(manifest_path: Path, case_id: str, output: Path, *, check_only: bool,
             mode: str = "fast", batch: bool = True,
             rendering_enabled: bool = True,
             simulation_time_s: float | None = None,
             wall_time_s: float | None = None) -> int:
    manifest_path = manifest_path.resolve()
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    validation_issues = [*route_verifier._validate_manifest(manifest),
                         *route_verifier._validate_destination_references(manifest, manifest_path)]
    cases = [case for case in manifest.get("cases", []) if case.get("scenario_id") == case_id]
    if len(cases) != 1:
        validation_issues.append(f"scenario id not unique in manifest: {case_id}")
    if validation_issues:
        report = {"status": "FAIL_MANIFEST_SCHEMA", "validation_issues": validation_issues}
        (output / "adapter_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        return 1
    case = cases[0]
    graph_path = (REPO / manifest["route_graph"]).resolve()
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    config, info = _convert_case(manifest, graph, case)
    (output / "issue21_expected_route.json").write_text(
        json.dumps(info.get("expected_route"), indent=2) + "\n", encoding="utf-8"
    )
    if config is None:
        info["status"] = "UNSUPPORTED"
        (output / "adapter_report.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({"output": str(output), "status": "UNSUPPORTED",
                          "scenario_id": case_id, "reasons": info["unsupported_reasons"]}, indent=2))
        return 3
    _apply_budget(config, info, simulation_time_s=simulation_time_s, wall_time_s=wall_time_s)
    fault_path = output / "issue21_fault_config.json"
    fault_path.write_text(json.dumps(info.pop("fault_config"), indent=2) + "\n", encoding="utf-8")
    scenario_path = output / "issue21_converted_scenario.json"
    scenario_path.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    previous_fault_config = os.environ.get("LANE_CHANGE_TEST_FAULT_CONFIG")
    os.environ["LANE_CHANGE_TEST_FAULT_CONFIG"] = str(fault_path)
    try:
        controller_python = Path(os.environ.get(
            "ISSUE22_CONTROLLER_PYTHON", str(bounded_runner.DEFAULT_CONTROLLER_PYTHON)
        ))
        runner_code = bounded_runner.run_case(
            config, output / "webots", check_only=check_only,
            controller_python=controller_python,
            mode=mode, batch=batch, rendering_enabled=rendering_enabled,
            owner_issue=21,
        )
    finally:
        if previous_fault_config is None:
            os.environ.pop("LANE_CHANGE_TEST_FAULT_CONFIG", None)
        else:
            os.environ["LANE_CHANGE_TEST_FAULT_CONFIG"] = previous_fault_config
    webots_output = output / "webots"
    webots_summary = webots_output / "acceptance_summary.json"
    if webots_summary.is_file():
        info["bounded_runner_summary"] = json.loads(webots_summary.read_text(encoding="utf-8"))
    else:
        info["bounded_runner_summary"] = {}
    info["bounded_runner_exit_code"] = runner_code
    final_code = runner_code
    if check_only:
        info["status"] = "PREFLIGHT_ONLY"
        info["final_analysis"] = {"status": "NOT_RUN", "reason": "check_only_did_not_collect_runtime_evidence"}
        final_code = 2
    else:
        trace_path = webots_output / "ego_trace.jsonl"
        events_path = webots_output / "supervisor_runtime.jsonl"
        world_path = (REPO / manifest["world"]).resolve()
        analysis_output = output / "issue21_analysis"
        if trace_path.is_file():
            command = [
                sys.executable, str(TOOLS / "analyze_lane_change_trace.py"),
                "--trace", str(trace_path), "--graph", str(graph_path),
                "--manifest", str(manifest_path), "--scenario-id", case_id,
                "--route-json", str(webots_output / "navigation"),
                "--events", str(events_path), "--world", str(world_path),
                "--out-dir", str(analysis_output),
            ]
            info["final_analysis_command"] = command
            try:
                analysis_process = subprocess.run(
                    command, cwd=REPO, capture_output=True, text=True, timeout=180,
                    check=False,
                )
                (output / "issue21_analysis_stdout.log").write_text(
                    analysis_process.stdout, encoding="utf-8"
                )
                (output / "issue21_analysis_stderr.log").write_text(
                    analysis_process.stderr, encoding="utf-8"
                )
                summary_path = analysis_output / "summary.json"
                analysis_summary = (json.loads(summary_path.read_text(encoding="utf-8"))
                                    if summary_path.is_file() else None)
                if analysis_summary is None:
                    info["final_analysis"] = {
                        "status": "INSUFFICIENT_EVIDENCE",
                        "reason": "analyzer_did_not_write_summary",
                        "analyzer_exit_code": analysis_process.returncode,
                    }
                    analysis_code = 2
                else:
                    reported_status = analysis_summary.get("status")
                    binding_issues = []
                    if reported_status == "PASS":
                        binding_issues = _final_analysis_binding_issues(
                            analysis_summary,
                            info["bounded_runner_summary"],
                            case,
                            manifest_path,
                            graph_path,
                            world_path,
                            trace_path,
                            events_path,
                            webots_output / "navigation",
                        )
                        if analysis_process.returncode != 0:
                            binding_issues.append("mismatch:analyzer_exit_code_not_zero")
                    final_status = reported_status
                    if binding_issues:
                        final_status = ("FAIL" if any(issue.startswith("mismatch:")
                                                       for issue in binding_issues)
                                        else "INSUFFICIENT_EVIDENCE")
                    info["final_analysis"] = {
                        "status": final_status,
                        "reported_status": reported_status,
                        "binding_issues": binding_issues,
                        "summary_path": str(summary_path),
                        "evidence": analysis_summary.get("evidence"),
                        "scene_status": analysis_summary.get("scene_status"),
                        "scenario_status": analysis_summary.get("scenario_status"),
                        "scenario_assertions": analysis_summary.get("scenario_assertions", []),
                        "analyzer_exit_code": analysis_process.returncode,
                    }
                    final_assertions = {
                        item.get("assertion"): item
                        for item in analysis_summary.get("scenario_assertions", [])
                        if isinstance(item, dict)
                    }
                    for item in info["assertion_mapping"]:
                        result = final_assertions.get(item["assertion"])
                        item["status"] = result.get("status", "INSUFFICIENT_EVIDENCE") \
                            if result else "INSUFFICIENT_EVIDENCE"
                        if result and result.get("reason"):
                            item["final_reason"] = result["reason"]
                    analysis_code = analysis_process.returncode
                    if final_status == "PASS":
                        analysis_code = 0
                    elif final_status == "FAIL":
                        analysis_code = 1
                    else:
                        analysis_code = 2
            except (OSError, subprocess.TimeoutExpired) as error:
                info["final_analysis"] = {
                    "status": "INSUFFICIENT_EVIDENCE",
                    "reason": f"analysis_invocation_failed:{type(error).__name__}",
                    "error": str(error),
                }
                analysis_code = 2
        else:
            info["final_analysis"] = {
                "status": "INSUFFICIENT_EVIDENCE",
                "reason": "runtime_trace_missing_after_collection",
            }
            analysis_code = 2
        if runner_code == bounded_runner.workstation_lock.BUSY_EXIT_CODE:
            info["status"] = bounded_runner.workstation_lock.BUSY_STATUS
            final_code = runner_code
        elif runner_code != 0:
            info["status"] = "RUNNER_FAILED"
            final_code = runner_code
        elif analysis_code == 0:
            info["status"] = "FINAL_PASS"
            final_code = 0
        elif analysis_code == 1:
            info["status"] = "FINAL_FAIL"
            final_code = 1
        else:
            info["status"] = "FINAL_INSUFFICIENT_EVIDENCE"
            final_code = 2
    info["actual_route_candidates"] = [
        {"path": str(path), "sha256": _sha256(path)}
        for path in sorted((webots_output / "navigation").rglob("*.json"))
    ]
    (output / "adapter_report.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(output), "status": info["status"],
                      "scenario_id": case_id,
                      "bounded_runner_exit_code": runner_code,
                      "final_analysis_status": info["final_analysis"]["status"],
                      "assertions": info["assertion_mapping"]}, indent=2))
    return final_code


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--mode", choices=("fast", "realtime"), default="fast")
    parser.add_argument("--batch", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--rendering", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--simulation-time-s", type=float, default=None,
                        help=f"simulation stop time (default {DEFAULT_SIMULATION_TIME_S:g})")
    parser.add_argument("--wall-time-s", type=float, default=None,
                        help=f"wall-clock limit for the Webots process (default {DEFAULT_WALL_TIME_S:g})")
    args = parser.parse_args()
    return run_case(args.manifest if args.manifest.is_absolute() else REPO / args.manifest,
                    args.case,
                    args.output if args.output.is_absolute() else REPO / args.output,
                    check_only=args.check_only, mode=args.mode, batch=args.batch,
                    rendering_enabled=args.rendering,
                    simulation_time_s=args.simulation_time_s, wall_time_s=args.wall_time_s)


if __name__ == "__main__":
    raise SystemExit(main())
