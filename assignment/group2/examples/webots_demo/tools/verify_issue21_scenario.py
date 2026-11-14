"""Check Issue #21's fixed route scenarios against the checked-in city graph."""
from __future__ import annotations

import argparse
import json
import math
import sys
import uuid
from itertools import pairwise
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
CONTROLLER = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
TOOLS = REPO / "examples" / "webots_demo" / "tools"
sys.path[:0] = [str(CONTROLLER), str(TOOLS)]

from lane_change_map import directed_permission_ranges
from navigation_route_planner import graph_with_safe_lane_changes
from plan_waypoint_route import astar

DEFAULT_MANIFEST = REPO / "examples" / "webots_demo" / "scenarios" / "issue21_lane_change_acceptance.json"

MANIFEST_FIELDS = {"schema_version", "issue", "fault_injection", "world", "route_graph",
                   "destination_catalog", "cases"}
CASE_FIELDS = {"scenario_id", "route_selection", "request_trigger", "ego", "fault_windows",
               "state_triggers", "actions", "assertions"}
SELECTOR_FIELDS = {"road_id", "direction", "side", "from_lane_index", "station_hint_m"}
ASSERTIONS = {
    "expected_edge_in_a_star_route", "exact_permission_identity", "lane_change_complete",
    "no_change_path_is_not_misreported_as_change_success", "gate_denies_missing_map_authorization",
    "wait_before_boundary", "no_takeover_during_fault", "eventual_recovery",
    "held_before_boundary", "correct_fresh_evidence_reauthorizes_same_route_edge",
    "frozen_world_path_retained", "emergency_brake_output", "fresh_same_edge_evidence_resumes",
    "old_authorization_stays_revoked", "fixed_world_path_brakes",
    "old_feedback_not_consumed_by_new_epoch", "candidate_inside_start_interval",
    "full_crossing_inside_marked_range", "turn_precedes_change_edge",
    "turn_and_change_order_preserved", "both_edges_in_ordered_a_star_route",
    "first_25m_completion_feedback", "second_edge_not_skipped_or_crossed_while_waiting",
    "stop_inside_waiting_clearance", "no_boundary_crossing_before_authorization",
    "measured_stop_distance_recorded",
}
FAULTS = {"drop_observation", "stale_observation", "wrong_edge_identity", "deny_boundary"}


def _number(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _validate_selector(selector: dict, label: str) -> list[str]:
    errors = []
    if not isinstance(selector, dict):
        return [f"{label} must be an object"]
    for key in selector.keys() - SELECTOR_FIELDS:
        errors.append(f"{label}.{key}: unexpected field")
    for field in ("road_id", "direction", "side", "station_hint_m"):
        if field not in selector:
            errors.append(f"{label}: missing required field {field}")
    if not isinstance(selector.get("road_id"), str) or not selector.get("road_id"):
        errors.append(f"{label}.road_id must be a nonempty string")
    if selector.get("direction") not in ("F", "B"):
        errors.append(f"{label}.direction must be F or B")
    if selector.get("side") not in ("left", "right"):
        errors.append(f"{label}.side must be left or right")
    hint = selector.get("station_hint_m")
    if (hint not in ("upper_start_boundary", "lower_start_boundary")
            and not _number(hint)):
        errors.append(f"{label}.station_hint_m must be finite numeric or a boundary enum")
    lane_index = selector.get("from_lane_index")
    if lane_index is not None and (isinstance(lane_index, bool) or not isinstance(lane_index, int)):
        errors.append(f"{label}.from_lane_index must be an integer")
    return errors


def _validate_manifest(manifest: dict, cases: list[dict] | None = None) -> list[str]:
    errors = []
    if not isinstance(manifest, dict):
        return ["manifest must be an object"]
    for key in manifest.keys() - MANIFEST_FIELDS:
        errors.append(f"manifest.{key}: unexpected field")
    for key in MANIFEST_FIELDS - {"fault_injection", "destination_catalog", "state_triggers"}:
        if key not in manifest:
            errors.append(f"manifest: missing required field {key}")
    if manifest.get("schema_version") != 1 or manifest.get("issue") != 21:
        errors.append("manifest schema_version/issue must be 1/21")
    for field in ("world", "route_graph", "destination_catalog"):
        if not isinstance(manifest.get(field), str) or not manifest.get(field):
            errors.append(f"manifest.{field} must be a nonempty path string")
    fault_settings = manifest.get("fault_injection")
    if (not isinstance(fault_settings, dict)
            or fault_settings.keys() != {"test_mode_required", "default_enabled"}
            or not isinstance(fault_settings.get("test_mode_required"), bool)
            or not isinstance(fault_settings.get("default_enabled"), bool)):
        errors.append("manifest.fault_injection requires boolean test_mode_required/default_enabled")
    selected_cases = manifest.get("cases") if cases is None else cases
    if not isinstance(selected_cases, list) or not selected_cases:
        return [*errors, "manifest.cases must be a nonempty array"]
    seen = set()
    for index, case in enumerate(selected_cases):
        label = f"cases[{index}]"
        if not isinstance(case, dict):
            errors.append(f"{label} must be an object")
            continue
        for key in case.keys() - CASE_FIELDS:
            errors.append(f"{label}.{key}: unexpected field")
        for key in ("scenario_id", "route_selection", "request_trigger", "ego",
                    "fault_windows", "assertions"):
            if key not in case:
                errors.append(f"{label}: missing required field {key}")
        scenario_id = case.get("scenario_id")
        if not isinstance(scenario_id, str) or not scenario_id:
            errors.append(f"{label}.scenario_id must be a nonempty string")
        elif scenario_id in seen:
            errors.append(f"{label}.scenario_id is duplicated")
        seen.add(scenario_id)
        trigger = case.get("request_trigger")
        if (not isinstance(trigger, dict) or trigger.keys() != {"type", "at_s"}
                or trigger.get("type") != "simulation_time"
                or not _number(trigger.get("at_s")) or trigger["at_s"] < 0):
            errors.append(f"{label}.request_trigger must be a nonnegative simulation_time trigger")
        ego = case.get("ego")
        if not isinstance(ego, dict) or ego.keys() - {"start_offset_m", "speed_mps"}:
            errors.append(f"{label}.ego must contain only start_offset_m and speed_mps")
        else:
            for field in ("start_offset_m", "speed_mps"):
                if not _number(ego.get(field)):
                    errors.append(f"{label}.ego.{field} must be finite numeric")
            if _number(ego.get("start_offset_m")) and ego["start_offset_m"] <= 0:
                errors.append(f"{label}.ego.start_offset_m must be positive")
            if _number(ego.get("speed_mps")) and not 0 <= ego["speed_mps"] <= 8:
                errors.append(f"{label}.ego.speed_mps must be within [0, 8]")
        selection = case.get("route_selection")
        if not isinstance(selection, dict):
            errors.append(f"{label}.route_selection must be an object")
        else:
            mode = selection.get("mode")
            allowed_selection_keys = ({"mode", "edge"} if mode == "a_star_without_permission"
                                      else {"mode", "edges", "goal_offset_m", "start_selector"})
            for key in selection.keys() - allowed_selection_keys:
                errors.append(f"{label}.route_selection.{key}: unexpected field")
            if mode == "a_star_without_permission":
                errors.extend(_validate_selector(selection.get("edge"), f"{label}.route_selection.edge"))
            elif mode == "a_star_required_edges":
                edge_selectors = selection.get("edges")
                if not isinstance(edge_selectors, list) or not edge_selectors:
                    errors.append(f"{label}.route_selection.edges must be a nonempty array")
                else:
                    for edge_index, selector in enumerate(edge_selectors):
                        errors.extend(_validate_selector(
                            selector, f"{label}.route_selection.edges[{edge_index}]"
                        ))
                if "goal_offset_m" in selection and not _number(selection["goal_offset_m"]):
                    errors.append(f"{label}.route_selection.goal_offset_m must be finite numeric")
                if selection.get("start_selector") not in (None, "upstream_connected_road"):
                    errors.append(f"{label}.route_selection.start_selector is unsupported")
            else:
                errors.append(f"{label}.route_selection.mode is unsupported")
        faults = case.get("fault_windows")
        if not isinstance(faults, list):
            errors.append(f"{label}.fault_windows must be an array")
        else:
            for fault_index, fault in enumerate(faults):
                fault_label = f"{label}.fault_windows[{fault_index}]"
                if not isinstance(fault, dict):
                    errors.append(f"{fault_label} must be an object")
                    continue
                if fault.keys() - {"fault", "start_s", "end_s", "start_condition", "duration_s"}:
                    errors.append(f"{fault_label} has unexpected fields")
                if fault.get("fault") not in FAULTS:
                    errors.append(f"{fault_label}.fault is unsupported")
                if "start_condition" in fault:
                    condition = fault["start_condition"]
                    if (condition != {"type": "planner_state", "equals": "EXECUTING"}
                            or not _number(fault.get("duration_s"))
                            or fault["duration_s"] <= 0):
                        errors.append(f"{fault_label} has invalid state trigger or duration")
                elif (not _number(fault.get("start_s")) or not _number(fault.get("end_s"))
                      or fault["start_s"] < 0 or fault["end_s"] <= fault["start_s"]):
                    errors.append(f"{fault_label} requires a valid start_s/end_s window")
        actions = case.get("actions", [])
        if not isinstance(actions, list):
            errors.append(f"{label}.actions must be an array")
        else:
            action_kinds = set()
            for action_index, action in enumerate(actions):
                action_label = f"{label}.actions[{action_index}]"
                if not isinstance(action, dict):
                    errors.append(f"{action_label} must be an object")
                    continue
                kind = action.get("action")
                allowed = {"action", "start_condition", "start_s", "destination_id"}
                if action.keys() - allowed:
                    errors.append(f"{action_label} has unexpected fields")
                if kind not in ("cancel_navigation", "request_new_destination"):
                    errors.append(f"{action_label}.action is unsupported")
                condition = action.get("start_condition")
                if condition is None:
                    if not _number(action.get("start_s")) or action["start_s"] < 0:
                        errors.append(f"{action_label} needs a nonnegative start_s")
                elif condition == {"type": "planner_state", "equals": "EXECUTING"}:
                    if kind != "cancel_navigation":
                        errors.append(f"{action_label} planner_state trigger is only valid for cancel")
                elif (not isinstance(condition, dict)
                      or condition.keys() != {"type", "action", "delay_s"}
                      or condition.get("type") != "after_action"
                      or condition.get("action") not in action_kinds
                      or not _number(condition.get("delay_s"))
                      or condition["delay_s"] < 0):
                    errors.append(f"{action_label}.start_condition is unsupported")
                if kind == "request_new_destination" and not action.get("destination_id"):
                    errors.append(f"{action_label}.destination_id is required")
                if isinstance(kind, str):
                    action_kinds.add(kind)
        assertions = case.get("assertions")
        assertions_valid = (isinstance(assertions, list) and bool(assertions)
                            and all(isinstance(item, str) and item in ASSERTIONS
                                    for item in assertions)
                            and len(assertions) == len(set(assertions)))
        if not assertions_valid:
            errors.append(f"{label}.assertions contains an unsupported or missing assertion")
        triggers = case.get("state_triggers", [])
        if not isinstance(triggers, list) or triggers:
            errors.append(f"{label}.state_triggers must be an array")
    return errors


def _validate_destination_references(manifest: dict, manifest_path: Path) -> list[str]:
    catalog_value = manifest.get("destination_catalog")
    if not isinstance(catalog_value, str):
        return ["destination_catalog path is missing"]
    catalog_path = (REPO / catalog_value).resolve()
    if not catalog_path.is_file():
        return [f"destination catalog file is missing: {catalog_path}"]
    try:
        catalog = json.loads(catalog_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return [f"destination catalog cannot be parsed: {type(error).__name__}: {error}"]
    identifiers = set()
    for rows in catalog.values() if isinstance(catalog, dict) else ():
        if isinstance(rows, list):
            identifiers.update(item.get("id") for item in rows if isinstance(item, dict))
    errors = []
    for case in manifest.get("cases", []):
        for action in case.get("actions", []):
            destination = action.get("destination_id")
            if destination and destination not in identifiers:
                errors.append(f"{case.get('scenario_id')}: destination_id is not in catalog: {destination}")
    return errors


def _select_edge(graph: dict, selector: dict) -> tuple[dict, dict, dict]:
    records = [record for record in graph.get("lane_boundaries", ())
               if record.get("road_id") == selector.get("road_id")
               and record.get("direction") == selector.get("direction")
               and record.get("from_side") == selector.get("side")]
    allowed_graph, _ = graph_with_safe_lane_changes(graph)
    allowed = [edge for edge in allowed_graph.get("edges", ())
               if edge.get("type") == f"change_{selector.get('side')}"
               and edge.get("from_lane_id")
               and edge.get("to_lane_id")]
    candidates = []
    for record in records:
        ranges = directed_permission_ranges(record, selector.get("direction"))
        if ranges is None:
            continue
        start_range, _ = ranges
        for edge in allowed:
            if (edge.get("from_lane_id") != record.get("from_lane_id")
                    or edge.get("to_lane_id") != record.get("to_lane_id")
                    or edge.get("crossing_side") != selector.get("side")):
                continue
            source = graph.get("waypoints", {}).get(edge.get("from"), {})
            station = source.get("road_s_m")
            if (not isinstance(station, (int, float))
                    or not start_range[0] <= float(station) <= start_range[1]):
                continue
            if (selector.get("from_lane_index") is not None
                    and graph.get("lanes", {}).get(edge.get("from_lane_id"), {}).get(
                        "lane_index") != selector.get("from_lane_index")):
                continue
            candidates.append((record, edge, float(station), start_range))
    if not candidates:
        raise ValueError(f"no map-approved edge matches selector {selector}")
    hint = selector.get("station_hint_m")
    if hint == "upper_start_boundary":
        target_station = max(item[2] for item in candidates)
    elif hint == "lower_start_boundary":
        target_station = min(item[2] for item in candidates)
    elif isinstance(hint, (int, float)):
        target_station = float(hint)
    else:
        target_station = sum(candidates[0][0]["longitudinal_range_m"]) / 2.0
    record, edge, station, start_range = min(candidates, key=lambda item: abs(item[2] - target_station))
    candidate_min = min(item[2] for item in candidates)
    candidate_max = max(item[2] for item in candidates)
    theoretical_boundary = (start_range[1] if hint == "upper_start_boundary"
                            else start_range[0] if hint == "lower_start_boundary" else None)
    selection = {
        "requested_hint": hint,
        "selected_station": station,
        "selected_from_waypoint_id": edge["from"],
        "selected_to_waypoint_id": edge["to"],
        "selected_edge_type": edge["type"],
        "candidate_min": candidate_min,
        "candidate_max": candidate_max,
        "candidate_start_interval_m": list(start_range),
        "theoretical_boundary_station": theoretical_boundary,
        "distance_to_theoretical_boundary_m": (
            abs(station - theoretical_boundary) if theoretical_boundary is not None else None
        ),
    }
    return record, edge, selection


def _select_start(graph: dict, first_edge: dict, preferred_offset_m: float) -> dict:
    source = graph["waypoints"][first_edge["from"]]
    direction = source["direction"]
    sign = 1.0 if direction == "F" else -1.0
    source_s = float(source["road_s_m"])
    options = []
    for waypoint_id, waypoint in graph.get("waypoints", {}).items():
        if (waypoint.get("lane_id") != first_edge.get("from_lane_id")
                or waypoint.get("road_id") != source.get("road_id")
                or waypoint.get("direction") != direction):
            continue
        offset = sign * (source_s - float(waypoint.get("road_s_m", source_s)))
        if 32.0 <= offset <= 48.0:
            options.append((abs(offset - preferred_offset_m), waypoint_id, waypoint, offset))
    if not options:
        raise ValueError(f"no upstream start waypoint 32–48 m before edge {first_edge['from']}")
    _, waypoint_id, waypoint, offset = min(options)
    return {"waypoint_id": waypoint_id, "offset_m": offset,
            "position_xy_m": [waypoint["x"], waypoint["y"]],
            "heading_rad": waypoint["heading_rad"], "road_s_m": waypoint["road_s_m"]}


def _select_goal(graph: dict, last_edge: dict, offset_m: float) -> dict:
    source = graph["waypoints"][last_edge["from"]]
    target = graph["waypoints"][last_edge["to"]]
    direction = source["direction"]
    sign = 1.0 if direction == "F" else -1.0
    target_s = float(target["road_s_m"])
    options = []
    for waypoint_id, waypoint in graph.get("waypoints", {}).items():
        if (waypoint.get("lane_id") != last_edge.get("to_lane_id")
                or waypoint.get("road_id") != source.get("road_id")
                or waypoint.get("direction") != direction):
            continue
        offset = sign * (float(waypoint.get("road_s_m", target_s)) - target_s)
        if offset >= offset_m:
            options.append((offset, waypoint_id, waypoint))
    if not options:
        raise ValueError(f"no goal waypoint at least {offset_m:g} m after {last_edge['to']}")
    offset, waypoint_id, waypoint = min(options)
    return {"waypoint_id": waypoint_id, "offset_m": offset,
            "position_xy_m": [waypoint["x"], waypoint["y"]]}


def _build_route(graph: dict, selectors: list[dict], ego: dict,
                 goal_offset_m: float, start_selector: str | None = None
                 ) -> tuple[dict, dict]:
    records_edges = [_select_edge(graph, selector) for selector in selectors]
    records = [item[0] for item in records_edges]
    required_edges = [item[1] for item in records_edges]
    edge_selections = [item[2] for item in records_edges]
    for previous, current in pairwise(required_edges):
        previous_source = graph["waypoints"][previous["from"]]
        current_source = graph["waypoints"][current["from"]]
        if (previous.get("to_lane_id") != current.get("from_lane_id")
                or previous_source.get("road_id") != current_source.get("road_id")
                or previous_source.get("direction") != current_source.get("direction")):
            raise ValueError("ordered change selectors do not form a continuous same-road lane chain")
        sign = 1.0 if current_source.get("direction") == "F" else -1.0
        previous_s = float(previous_source["road_s_m"])
        current_s = float(current_source["road_s_m"])
        if sign * (current_s - previous_s) <= 25.0:
            raise ValueError("consecutive change edges need more than 25 m of directed separation")

    goal = _select_goal(graph, required_edges[-1], float(goal_offset_m))
    no_change_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=False)
    prefix_override = None
    if start_selector == "upstream_connected_road":
        turn_candidates = []
        for turn_edge in no_change_graph.get("edges", ()):
            if turn_edge.get("type") not in ("left", "right"):
                continue
            turn_source = graph.get("waypoints", {}).get(turn_edge.get("from"), {})
            turn_target = graph.get("waypoints", {}).get(turn_edge.get("to"), {})
            if turn_source.get("road_id") == turn_target.get("road_id"):
                continue
            try:
                ids_before, edges_before, seconds_before = astar(
                    no_change_graph, turn_edge["from"], required_edges[0]["from"]
                )
            except ValueError:
                continue
            if (edges_before and edges_before[0].get("from") == turn_edge.get("from")
                    and edges_before[0].get("to") == turn_edge.get("to")
                    and any(edge.get("type") in ("left", "right")
                            for edge in edges_before)):
                turn_candidates.append((seconds_before, turn_source, ids_before,
                                        edges_before))
        if not turn_candidates:
            raise ValueError("no connected-road start A* path places a turn before the change edge")
        seconds_before, start_waypoint, ids_before, edges_before = min(
            turn_candidates, key=lambda item: item[0]
        )
        start = {"waypoint_id": start_waypoint["id"], "offset_m": None,
                 "position_xy_m": [start_waypoint["x"], start_waypoint["y"]],
                 "heading_rad": start_waypoint["heading_rad"],
                 "road_s_m": start_waypoint.get("road_s_m")}
        prefix_override = (ids_before, edges_before, seconds_before)
    else:
        start = _select_start(graph, required_edges[0], float(ego["start_offset_m"]))
    ids = [start["waypoint_id"]]
    edges: list[dict] = []
    total_seconds = 0.0
    cursor = start["waypoint_id"]
    path_parts = []
    for edge_index, required in enumerate(required_edges):
        if edge_index == 0 and prefix_override is not None:
            part_ids, part_edges, seconds = prefix_override
        else:
            part_ids, part_edges, seconds = astar(no_change_graph, cursor, required["from"])
        path_parts.append((part_ids, part_edges))
        total_seconds += seconds
        cursor = required["to"]
    part_ids, part_edges, seconds = astar(no_change_graph, cursor, goal["waypoint_id"])
    path_parts.append((part_ids, part_edges))
    total_seconds += seconds
    for (part_ids, part_edges), required in zip(path_parts, [*required_edges, None]):
        if ids[-1] != part_ids[0]:
            raise ValueError("A* path segments do not join at the requested change edge")
        ids.extend(part_ids[1:])
        edges.extend(part_edges)
        if required is not None:
            ids.append(required["to"])
            edges.append(required)
    if len(edges) != len(ids) - 1:
        raise ValueError("generated A* route has inconsistent node and edge counts")
    route = {
        "destination_id": f"ISSUE21:{goal['waypoint_id']}",
        "start_id": start["waypoint_id"], "goal_id": goal["waypoint_id"],
        "waypoints": [graph["waypoints"][waypoint_id] for waypoint_id in ids],
        "edges": edges, "estimated_travel_time_s": total_seconds,
        "lane_change_map_valid": graph.get("lane_change_map", {}).get("valid") is True,
        "route_uses_lane_change_edge": any(edge["type"].startswith("change_")
                                            for edge in edges),
    }
    expected = [{
        "from_waypoint_id": edge["from"], "to_waypoint_id": edge["to"],
        "edge_type": edge["type"], "direction": edge.get("direction"),
        "side": edge.get("crossing_side"),
        "boundary_permission_key": records[index].get("id"),
        "source_road_s_m": graph["waypoints"][edge["from"]].get("road_s_m"),
    } for index, edge in enumerate(required_edges)]
    for item, edge in zip(expected, required_edges):
        item["direction"] = graph["waypoints"][edge["from"]].get("direction")
    found = [(edge.get("from"), edge.get("to"), edge.get("type")) for edge in edges]
    if any((edge["from_waypoint_id"], edge["to_waypoint_id"], edge["edge_type"])
           not in found for edge in expected):
        raise ValueError("A* route did not contain every expected change edge")
    first_change = next(i for i, edge in enumerate(edges)
                        if edge.get("type", "").startswith("change_"))
    turn_before_change = any(edge.get("type") in ("left", "right")
                             for edge in edges[:first_change])
    return route, {"start": start, "goal": goal, "expected_change_edges": expected,
                   "edge_selections": edge_selections,
                   "turn_before_change": turn_before_change}


def _run_case(graph: dict, case: dict) -> tuple[dict, dict | None]:
    selection = case.get("route_selection", {})
    mode = selection.get("mode")
    if mode == "a_star_without_permission":
        selector = selection.get("edge", {})
        _, edge, edge_selection = _select_edge(graph, selector)
        no_change_graph, _ = graph_with_safe_lane_changes(graph, allow_changes=False)
        excluded = not any(item.get("from") == edge.get("from")
                           and item.get("to") == edge.get("to")
                           and item.get("type") == edge.get("type")
                           for item in no_change_graph.get("edges", ()))
        if not excluded:
            raise ValueError("lane-change edge unexpectedly appears in the no-change A* graph")
        return ({"scenario_id": case["scenario_id"], "status": "PASS_STATIC_NO_CHANGE_GRAPH",
                 "expected_change_edge": {"from_waypoint_id": edge["from"],
                                          "to_waypoint_id": edge["to"],
                                          "edge_type": edge["type"]},
                 "edge_selection": edge_selection,
                 "runtime_assertions": _assertion_dispositions(
                     case, details={"status": "PASS_STATIC_NO_CHANGE_GRAPH"}
                 ),
                 "runtime_status": "NOT_APPLICABLE_STATIC_ONLY"}, None)
    if mode != "a_star_required_edges":
        raise ValueError(f"unsupported route-selection mode: {mode}")
    route, details = _build_route(
        graph, selection.get("edges", []), case.get("ego", {}),
        float(selection.get("goal_offset_m", 35.0)), selection.get("start_selector"),
    )
    assertions = case.get("assertions", [])
    if "turn_precedes_change_edge" in assertions and not details["turn_before_change"]:
        raise ValueError("route does not contain a turn before its expected lane-change edge")
    assertion_dispositions = _assertion_dispositions(case, route=route, details=details)
    runtime_status = ("UNSUPPORTED" if any(item["status"] == "UNSUPPORTED"
                                            for item in assertion_dispositions)
                      else "SUPPORTED_PENDING_RUNTIME")
    return ({"scenario_id": case["scenario_id"], "status": "PASS_A_STAR_ROUTE_VERIFIED",
             "runtime_status": runtime_status, **details,
             "runtime_assertions": assertion_dispositions,
             "route_edge_count": len(route["edges"]),
             "route_uses_lane_change_edge": route["route_uses_lane_change_edge"]}, route)


def _assertion_dispositions(case: dict, *, route: dict | None = None,
                            details: dict | None = None) -> list[dict]:
    actual = [(edge.get("from"), edge.get("to"), edge.get("type"))
              for edge in route.get("edges", []) if isinstance(edge, dict)] if route else []
    resolved_edges = (details or {}).get("expected_change_edges", [])
    expected = [(item.get("from_waypoint_id"), item.get("to_waypoint_id"),
                 item.get("edge_type")) for item in resolved_edges]
    positions = [actual.index(edge) for edge in expected if edge in actual]
    dispositions = []
    for assertion in case.get("assertions", ()):
        checker = f"trace:{assertion}"
        status = "PENDING_RUNTIME"
        if assertion == "no_change_path_is_not_misreported_as_change_success":
            checker = "preflight:permission_filtered_graph_route"
            status = ("PASS_STATIC" if details and details.get("status")
                      == "PASS_STATIC_NO_CHANGE_GRAPH" else "FAIL_STATIC")
        elif assertion == "both_edges_in_ordered_a_star_route":
            checker = "preflight:ordered_required_edge_sequence"
            status = ("PASS_STATIC" if len(positions) == len(expected)
                      and positions == sorted(positions) else "FAIL_STATIC")
        elif assertion == "second_edge_not_skipped_or_crossed_while_waiting":
            checker = "trace:ordered_second_edge_wait_execution_completion"
        dispositions.append({"assertion": assertion, "checker": checker, "status": status})
    return dispositions


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--case", default="all", help="scenario id or all")
    parser.add_argument("--output", required=True, type=Path,
                        help="new directory for route JSON and preflight report")
    args = parser.parse_args()
    manifest_path = args.manifest if args.manifest.is_absolute() else REPO / args.manifest
    output = args.output if args.output.is_absolute() else REPO / args.output
    output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    validation_issues = [*_validate_manifest(manifest),
                         *_validate_destination_references(manifest, manifest_path)]
    if validation_issues:
        report = {"issue": 21, "manifest": str(manifest_path),
                  "status": "FAIL_MANIFEST_SCHEMA", "validation_issues": validation_issues,
                  "summary": {"pass": 0, "fail": 1, "runtime_status": "NOT_RUN"}}
        (output / "preflight_report.json").write_text(json.dumps(report, indent=2) + "\n",
                                                      encoding="utf-8")
        print(json.dumps({"output": str(output), "status": report["status"],
                          "validation_issue_count": len(validation_issues)}, indent=2))
        return 1
    graph_path = (REPO / manifest["route_graph"]).resolve()
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    cases = manifest.get("cases", [])
    if args.case != "all":
        cases = [case for case in cases if case.get("scenario_id") == args.case]
        if not cases:
            raise SystemExit(f"unknown scenario id: {args.case}")
    reports = []
    failed = False
    for case in cases:
        try:
            report, route = _run_case(graph, case)
            if route is not None:
                report["route_json"] = f"routes/{case['scenario_id']}.json"
                route_path = output / report["route_json"]
                route_path.parent.mkdir(parents=True, exist_ok=True)
                route_path.write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
        except (KeyError, TypeError, ValueError, OSError) as error:
            failed = True
            report = {"scenario_id": case.get("scenario_id"), "status": "FAIL_PREFLIGHT",
                      "runtime_status": "NOT_RUN", "reason": f"{type(error).__name__}: {error}"}
        reports.append(report)
    report = {
        "issue": 21, "manifest": str(manifest_path), "route_graph": str(graph_path),
        "created_at_run_id": uuid.uuid4().hex, "cases": reports,
        "summary": {"pass": sum(row["status"].startswith("PASS") for row in reports),
                    "fail": sum(row["status"].startswith("FAIL") for row in reports),
                    "runtime_status": "PENDING_WEBOTS"},
    }
    (output / "preflight_report.json").write_text(json.dumps(report, indent=2) + "\n",
                                                  encoding="utf-8")
    print(json.dumps({"output": str(output), "summary": report["summary"]}, indent=2))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
