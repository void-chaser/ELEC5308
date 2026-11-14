#!/usr/bin/env python3
"""Plan D1-D11 twice: on the previous exit-selection config and on the new one.

This is the planning-only before/after record for the D3 late-lane-positioning
change.  Both legs use the same base graph, the same declared B4 start profile
and the same normal planning entry (`DestinationRouter.plan`, which requests
the soft straight-lane preference), so the only input that differs is the
released exit-selection configuration.

For every destination it records the connector chain, the junction and maneuver
sequence, the final (goal) lane, the route length, the travel time, the judged
through lanes, the lateral reversals of every straight run and whether the
route uses any lane-change edge.  It then flags any destination whose corridor,
maneuver sequence or final lane changed, any connector the accepted policy has
not approved, any added lane-change edge and any added lateral reversal.

Usage:
    python docs/issue54-evidence/20261107-d3-late-lane/compare_configs.py
        --before-config <old junction_exit_selection_v2.json>
        --after-config examples/webots_demo/config/junction_exit_selection_v2.json
        --out docs/issue54-evidence/20261107-d3-late-lane
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER_DIR = ROOT / "examples/webots_demo/controllers/group2_demo"
TOOLS_DIR = ROOT / "examples/webots_demo/tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import vision_road_route

START_POSE = (-1.75, -300.0, math.pi / 2)


def load_derived(config_path: Path):
    """Base graph + one exit-selection configuration, with both identities."""

    import junction_exit_graph

    base, base_source, base_sha = junction_plan.load_graph()
    raw = Path(config_path).read_bytes()
    config = json.loads(raw.decode("utf-8"))
    graph, meta = junction_exit_graph.apply_exit_selection(
        base, config, hashlib.sha256(raw).hexdigest(), base_graph_sha256=base_sha)
    return graph, meta["derived_graph_sha256"], base_source, base_sha


def route_record(graph: dict[str, Any], plan) -> dict[str, Any]:
    route = plan.route
    chain = vision_road_route.connector_chain_of_edges(route["edges"])
    judged = vision_road_route.lane_preference_records(graph, chain)
    runs = vision_road_route.straight_run_lane_sequences(graph, chain)
    waypoints = route["waypoints"]
    length = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                 for a, b in itertools.pairwise(waypoints))
    records = [vision_road_route.connector_applicability(graph, edge, [])
               for edge in route["edges"]
               if edge.get("type") in vision_road_route.CONNECTOR_TYPES]
    return {
        "goal_lane": plan.plan.goal_lane_id,
        "goal_waypoint": plan.plan.goal_waypoint_id,
        "route_length_m": round(length, 1),
        "estimated_travel_time_s": route["estimated_travel_time_s"],
        "connectors": [item["connector_id"] for item in chain],
        "junctions": [item["junction_id"] for item in chain],
        "maneuvers": [item["maneuver"] for item in chain],
        "lanes": [[item["from_lane_id"], item["to_lane_id"]] for item in chain],
        "judged_through_lanes": [
            {"lane_id": item["lane_id"], "lane_index": item["lane_index"],
             "lane_count": item["lane_count"], "preferred": item["preferred"]}
            for item in judged],
        "preferred_count": sum(1 for item in judged if item["preferred"]),
        "straight_runs": [{"lane_ids": run["lane_ids"],
                           "normalised_lateral": run["normalised_lateral"],
                           "reversals": run["reversals"]} for run in runs],
        "lane_change_edges": sum(1 for edge in route["edges"]
                                 if str(edge.get("type", "")).startswith("change_")),
        "parking_bay_id": None if plan.parking is None else plan.parking.destination_id,
        "parking_approach_lane": None if plan.parking is None
        else plan.parking.approach_lane_id,
        "unapproved_connectors": [record["connector_id"] for record in records
                                  if not record["accepted"]],
        "lane_preference": {
            "applied": route["lane_preference"]["applied"],
            "reason": route["lane_preference"]["reason"],
        },
    }


def plan_all(graph: dict[str, Any], source: str, sha: str) -> dict[str, Any]:
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    planned = {}
    for record in destination_routes.main_exits():
        plan = router.plan(START_POSE, record["id"], 1)
        planned[record["id"]] = route_record(graph, plan)
    return planned


def compare(before: dict[str, Any], after: dict[str, Any]) -> dict[str, Any]:
    ids = list(before)
    changed = [item for item in ids
               if before[item]["connectors"] != after[item]["connectors"]]
    corridor = [item for item in ids
                if before[item]["junctions"] != after[item]["junctions"]
                or before[item]["maneuvers"] != after[item]["maneuvers"]]
    goal = [item for item in ids
            if before[item]["goal_lane"] != after[item]["goal_lane"]
            or before[item]["parking_bay_id"] != after[item]["parking_bay_id"]]
    unapproved = [item for item in ids if after[item]["unapproved_connectors"]]
    change_edges = [item for item in ids
                    if after[item]["lane_change_edges"]
                    > before[item]["lane_change_edges"]]
    reversals = []
    for item in ids:
        pairs = zip(before[item]["straight_runs"], after[item]["straight_runs"])
        if any(isinstance(a["reversals"], int) and isinstance(b["reversals"], int)
               and b["reversals"] > a["reversals"] for a, b in pairs):
            reversals.append(item)
    deltas = {item: round(after[item]["estimated_travel_time_s"]
                          - before[item]["estimated_travel_time_s"], 2) for item in ids}
    return {
        "destinations": len(ids),
        "changed": changed,
        "corridor_or_maneuver_changed": corridor,
        "goal_lane_changed": goal,
        "unapproved_connectors": unapproved,
        "lane_change_edges_added": change_edges,
        "lateral_reversals_added": reversals,
        "eta_delta_s": deltas,
        "max_eta_increase_s": max(deltas.values()),
        "max_eta_decrease_s": min(deltas.values()),
        "route_length_delta_m": {item: round(after[item]["route_length_m"]
                                             - before[item]["route_length_m"], 1)
                                 for item in ids},
    }


def markdown(result: dict[str, Any]) -> str:
    lines = [
        "# D1-D11 planning: previous config vs new config",
        "",
        f"- base graph: `{result['base_graph']}`",
        f"- previous config sha256: `{result['before_config_sha256']}`",
        f"  (derived graph `{result['before_graph_sha256']}`)",
        f"- new config sha256: `{result['after_config_sha256']}`",
        f"  (derived graph `{result['after_graph_sha256']}`)",
        f"- start profile: `vision_default` `{list(START_POSE)}`",
        "- planning entry: `DestinationRouter.plan` (soft straight-lane preference on)",
        "",
        "| D | destination | connectors before | connectors after | changed | length before m | length after m | ETA before s | ETA after s | delta s |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for index, item in enumerate(result["destinations_detail"], start=1):
        before, after = item["before"], item["after"]
        lines.append(
            f"| D{index} | {item['destination']} | {' '.join(before['connectors'])} | "
            f"{' '.join(after['connectors'])} | {item['changed']} | "
            f"{before['route_length_m']} | {after['route_length_m']} | "
            f"{before['estimated_travel_time_s']} | {after['estimated_travel_time_s']} | "
            f"{item['eta_delta_s']:+.2f} |")
    lines.extend([
        "",
        "## Lane assignment",
        "",
        "| D | destination | judged lanes after | preferred | straight run after | reversals |",
        "| --- | --- | --- | --- | --- | --- |",
    ])
    for index, item in enumerate(result["destinations_detail"], start=1):
        after = item["after"]
        lanes = ", ".join(
            f"{lane['lane_id']} ({lane['lane_index']}/{lane['lane_count']}"
            f"{', preferred' if lane['preferred'] else ''})"
            for lane in after["judged_through_lanes"]) or "-"
        runs = "; ".join(" ".join(run["lane_ids"]) for run in after["straight_runs"])
        rev = ",".join(str(run["reversals"]) for run in after["straight_runs"])
        lines.append(f"| D{index} | {item['destination']} | {lanes} | "
                     f"{after['preferred_count']} | {runs} | {rev} |")
    summary = result["summary"]
    lines.extend([
        "",
        "## Summary",
        "",
        f"- destinations planned: {summary['destinations']}",
        f"- changed connector chain: {summary['changed']}",
        f"- corridor or maneuver changed: {summary['corridor_or_maneuver_changed']}",
        f"- goal lane or parking bay changed: {summary['goal_lane_changed']}",
        f"- unapproved connectors: {summary['unapproved_connectors']}",
        f"- lane-change edges added: {summary['lane_change_edges_added']}",
        f"- lateral reversals added: {summary['lateral_reversals_added']}",
        f"- largest ETA increase: {summary['max_eta_increase_s']:+.2f} s",
        f"- largest ETA decrease: {summary['max_eta_decrease_s']:+.2f} s",
    ])
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--before-config", type=Path, required=True)
    parser.add_argument("--after-config", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)

    before_graph, before_sha, base_source, base_sha = load_derived(args.before_config)
    after_graph, after_sha, _source, _sha = load_derived(args.after_config)
    before = plan_all(before_graph, "before", before_sha)
    after = plan_all(after_graph, "after", after_sha)
    summary = compare(before, after)
    result = {
        "base_graph": base_source,
        "base_graph_sha256": base_sha,
        "before_config_sha256": hashlib.sha256(args.before_config.read_bytes()).hexdigest(),
        "after_config_sha256": hashlib.sha256(args.after_config.read_bytes()).hexdigest(),
        "before_graph_sha256": before_sha,
        "after_graph_sha256": after_sha,
        "summary": summary,
        "destinations_detail": [
            {"destination": item, "changed": item in summary["changed"],
             "eta_delta_s": summary["eta_delta_s"][item],
             "before": before[item], "after": after[item]}
            for item in before],
    }
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "config_compare.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8")
    (args.out / "config_compare.md").write_text(markdown(result) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
