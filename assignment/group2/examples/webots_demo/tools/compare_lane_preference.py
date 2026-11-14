#!/usr/bin/env python3
"""Plan D1-D11 twice on the B4 graph: without and with the straight-lane preference.

This is a planning-only comparison. It loads the same derived graph the normal
demo entry loads (base graph + the released exit-selection configuration), snaps
the same declared start profile, and plans the same eleven destinations. It never
starts Webots.

The "before" leg is the search optimum the router produced before issue #54: the
preference only ever runs after that search, so calling the same entry with the
preference switched off reproduces it exactly.

Usage:
    python examples/webots_demo/tools/compare_lane_preference.py --out <dir>
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import vision_road_route

#: The declared B4 start profile pose (start_profiles.vision_default).
START_POSE = (-1.75, -300.0, math.pi / 2)


def lane_record(graph: dict[str, Any], lane_id: Any) -> dict[str, Any]:
    lane = graph["lanes"].get(lane_id)
    if lane is None:
        return {"lane_id": lane_id, "road_id": None, "lane_index": None,
                "lane_count": None}
    road = graph["roads"][lane["road_id"]]
    if lane["direction"] == "F":
        count = int(road["number_of_forward_lanes"])
    else:
        count = int(road["number_of_lanes"]) - int(road["number_of_forward_lanes"])
    return {"lane_id": lane_id, "road_id": lane["road_id"],
            "direction": lane["direction"], "lane_index": int(lane["lane_index"]),
            "lane_count": count}


def lane_sequence(graph: dict[str, Any], waypoints: list[dict[str, Any]]) -> list[str]:
    sequence: list[str] = []
    for waypoint in waypoints:
        lane_id = waypoint.get("lane_id")
        if lane_id and (not sequence or sequence[-1] != lane_id):
            sequence.append(lane_id)
    return sequence


def route_record(graph: dict[str, Any], route: dict[str, Any],
                 goal_waypoint_id: str) -> dict[str, Any]:
    chain = vision_road_route.connector_chain_of_edges(route["edges"])
    judged = vision_road_route.lane_preference_records(graph, chain)
    runs = vision_road_route.straight_run_lane_sequences(graph, chain)
    waypoints = route["waypoints"]
    length = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                 for a, b in itertools.pairwise(waypoints))
    return {
        "goal_waypoint_id": goal_waypoint_id,
        "route_length_m": round(length, 1),
        "estimated_travel_time_s": route["estimated_travel_time_s"],
        "connector_ids": [item["connector_id"] for item in chain],
        "junctions": [item["junction_id"] for item in chain],
        "maneuvers": [item["maneuver"] for item in chain],
        "entry_lanes": [lane_record(graph, item["from_lane_id"]) for item in chain],
        "exit_lanes": [lane_record(graph, item["to_lane_id"]) for item in chain],
        "lane_sequence": lane_sequence(graph, waypoints),
        "judged_through_lanes": judged,
        "judged_score": vision_road_route.lane_preference_score(judged),
        "lateral_reversals": [run["reversals"] for run in runs],
        "lane_change_edges": sum(1 for edge in route["edges"]
                                 if str(edge.get("type", "")).startswith("change_")),
        "policy_id": route["policy_id"],
        "lane_preference": route.get("lane_preference"),
        "connector_records": [
            vision_road_route.connector_applicability(graph, edge, [])
            for edge in route["edges"]
            if edge.get("type") in vision_road_route.CONNECTOR_TYPES
        ],
    }


def plan(graph: dict[str, Any], goal: str, *, lane_preference: bool) -> dict[str, Any]:
    route = vision_road_route.create_vision_road_route(
        graph, START_POSE, goal,
        connector_filter=vision_road_route.junction_exit_connector,
        lane_preference=lane_preference)
    return route_record(graph, route, goal)


def compare(rows: list[dict[str, Any]]) -> dict[str, Any]:
    changed = [row for row in rows if row["after"]["connector_ids"] != row["before"]["connector_ids"]]
    unapproved = [row["destination"] for row in rows
                  if not all(record["accepted"]
                             for record in row["after"]["connector_records"])]
    corridor_changed = [row["destination"] for row in rows
                        if row["after"]["junctions"] != row["before"]["junctions"]
                        or row["after"]["maneuvers"] != row["before"]["maneuvers"]]
    lane_change_added = [row["destination"] for row in rows
                         if row["after"]["lane_change_edges"] > row["before"]["lane_change_edges"]]
    reversal_added = [row["destination"] for row in rows
                      if any(
                          isinstance(before, int) and isinstance(after, int) and after > before
                          for before, after in zip(row["before"]["lateral_reversals"],
                                                   row["after"]["lateral_reversals"]))]
    return {
        "destinations": len(rows),
        "changed": [row["destination"] for row in changed],
        "corridor_or_maneuver_changed": corridor_changed,
        "unapproved_connectors": unapproved,
        "lane_change_edges_added": lane_change_added,
        "lateral_reversals_added": reversal_added,
        "max_eta_increase_s": round(max(
            (row["after"]["estimated_travel_time_s"]
             - row["before"]["estimated_travel_time_s"]) for row in rows), 2),
        "max_eta_decrease_s": round(min(
            (row["after"]["estimated_travel_time_s"]
             - row["before"]["estimated_travel_time_s"]) for row in rows), 2),
    }


def render_markdown(report: dict[str, Any]) -> str:
    lines = [
        "# D1-D11: B4 planning before and after the straight-lane preference",
        "",
        f'Graph: {report["graph"]["source"]}',
        f'Graph sha256: {report["graph"]["sha256"]}',
        (f'Exit-selection config sha256: {report["graph"]["config_sha256"]} '
         f'({report["graph"]["connectors"]} released connectors)'),
        (f'Cost model: {report["cost_model"]["model_id"]} '
         f'(road {report["cost_model"]["road_speed_mps"]} m/s)'),
        f'Start profile: {report["start"]["profile"]} {report["start"]["pose"]}',
        "",
        ("| D | destination | connectors before | connectors after | changed "
         "| length before m | length after m | ETA before s | ETA after s | delta s "
         "| reversals before -> after |"),
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in report["rows"]:
        before = row["before"]
        after = row["after"]
        lines.append(
            f'| D{row["main_index"]} | {row["destination"]} '
            f'| {" ".join(before["connector_ids"])} | {" ".join(after["connector_ids"])} '
            f'| {row["changed"]} | {before["route_length_m"]} | {after["route_length_m"]} '
            f'| {before["estimated_travel_time_s"]} | {after["estimated_travel_time_s"]} '
            f'| {row["eta_delta_s"]:+.2f} '
            f'| {before["lateral_reversals"]} -> {after["lateral_reversals"]} |')
    lines += ["", "## Lane assignments", "",
              ("| D | judged through lane before | preferred before "
               "| judged through lane after | preferred after | lane sequence after "
               "| result |"),
              "| --- | --- | --- | --- | --- | --- | --- |"]
    for row in report["rows"]:
        preference = row["after"]["lane_preference"]

        def judged(leg: dict[str, Any]) -> str:
            return ", ".join(
                f'{lane["lane_id"]} ({lane["lane_index"]}/{lane["lane_count"]}, '
                f'want {lane["preferred_indices"]})'
                for lane in leg["judged_through_lanes"]) or "none"

        lines.append(
            f'| D{row["main_index"]} | {judged(row["before"])} '
            f'| {row["before"]["judged_score"]["preferred"]} '
            f'| {judged(row["after"])} '
            f'| {row["after"]["judged_score"]["preferred"]} '
            f'| {" ".join(row["after"]["lane_sequence"])} '
            f'| {preference["reason"]} |')
    lines += ["", "## Summary", ""]
    summary = report["summary"]
    lines.append(f'- destinations planned: {summary["destinations"]}')
    lines.append(f'- changed: {summary["changed"]}')
    lines.append(f'- corridor or maneuver changed: {summary["corridor_or_maneuver_changed"]}')
    lines.append(f'- unapproved connectors: {summary["unapproved_connectors"]}')
    lines.append(f'- road lane-change edges added: {summary["lane_change_edges_added"]}')
    lines.append(f'- routes that add a lateral reversal: {summary["lateral_reversals_added"]}')
    lines.append(f'- worst ETA increase: {summary["max_eta_increase_s"]} s')
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/issue54-evidence/lane-preference")
    args = parser.parse_args(argv)
    graph, source, sha256 = junction_plan.load_graph(exit_selection=True)
    router = destination_routes.DestinationRouter(graph, graph_source=source, graph_sha256=sha256)
    rows = []
    for record in destination_routes.main_exits():
        goal = record["goal_waypoint_id"]
        before = plan(graph, goal, lane_preference=False)
        after = plan(graph, goal, lane_preference=True)
        if after["goal_waypoint_id"] != before["goal_waypoint_id"]:
            raise SystemExit("goal waypoint changed between the two legs")
        rows.append({
            "main_index": record["main_index"],
            "destination": record["id"],
            "bay": None if record.get("parking_space_id") is None
            else record["parking_space_id"],
            "before": before,
            "after": after,
            "changed": before["connector_ids"] != after["connector_ids"],
            "eta_delta_s": round(after["estimated_travel_time_s"]
                                 - before["estimated_travel_time_s"], 2),
        })
    registry = graph.get("junction_connections") or {}
    report = {
        "schema": "issue54_lane_preference_compare/v1",
        "graph": {
            "source": source,
            "sha256": sha256,
            "base_graph_sha256": registry.get("base_graph_sha256"),
            "config_sha256": registry.get("config_sha256"),
            "connectors": len(registry.get("connectors") or {}),
        },
        "cost_model": router.cost_model.as_record(),
        "start": {"profile": "vision_default", "pose": list(START_POSE),
                  "lane": "G_V_C_1_2:F0"},
        "lane_preference": {
            "rule_version": vision_road_route.LANE_PREFERENCE_RULE_VERSION,
            "eta_tolerance_s": vision_road_route.LANE_PREFERENCE_ETA_TOLERANCE_S,
        },
        "rows": rows,
        "summary": compare(rows),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "lane_preference_compare.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (args.out / "lane_preference_compare.md").write_text(
        render_markdown(report), encoding="utf-8")
    print(json.dumps(report["summary"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
