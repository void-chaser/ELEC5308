#!/usr/bin/env python3
"""Generate the versioned junction exit-selection configuration.

Inputs (never modified):

* examples/webots_demo/waypoints/group2_city_navigation_waypoints.json
* examples/webots_demo/config/junction_exit_selection_release.json

Output:

* examples/webots_demo/config/junction_exit_selection_v2.json
* the full candidate matrix and a human-readable summary under docs/.

The generator does not branch on a destination name.  It enumerates every
entry/exit pair on the real nine junctions, applies the shared rule module,
and marks a statically accepted connector route_enabled only when the release
manifest declares planned driving evidence for it.  A connector without that
evidence stays candidate_unverified and is not inserted into the routing graph.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parent
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_connection_rules as rules
import junction_plan

CONFIG_RELATIVE = "examples/webots_demo/config/junction_exit_selection_v2.json"
RELEASE_RELATIVE = "examples/webots_demo/config/junction_exit_selection_release.json"
DEFAULT_MATRIX = ROOT / "docs/issue49-evidence/20261106-junction-exit/connection_matrix.json"
DEFAULT_SUMMARY = ROOT / "docs/issue49-evidence/20261106-junction-exit/connection_matrix.md"


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def stable_connector_id(candidate: dict[str, Any]) -> str:
    """Identity bound to the rule and the lane pair, not to enumeration order."""
    key = "|".join((rules.RULE_VERSION, candidate["junction"], candidate["entry_lane"],
                    candidate["exit_lane"], candidate["maneuver"]))
    # Decimal digits keep the connector identity inside the same X<digits>
    # grammar the accepted C<digits> identity uses, while still being derived
    # from the rule and the lane pair rather than from enumeration order.
    number = int(sha256(key.encode("utf-8"))[:16], 16) % 10_000_000
    return candidate["junction"] + ":X" + f"{number:08d}"


def geometry_record(candidate: dict[str, Any], nodes: list[dict[str, Any]]) -> dict[str, Any]:
    payload = {
        "rule_version": rules.RULE_VERSION,
        "junction_id": candidate["junction"],
        "entry_lane_id": candidate["entry_lane"],
        "exit_lane_id": candidate["exit_lane"],
        "maneuver": candidate["maneuver"],
        "nodes": [[round(float(node["x"]), 6), round(float(node["y"]), 6),
                   round(float(node["heading_rad"]), 9)] for node in nodes],
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return {"payload": payload, "sha256": sha256(encoded)}


def lane_pose_at(graph: dict[str, Any], lane_id: str, offset_before_end_m: float) -> dict[str, Any]:
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    points = [graph["waypoints"][wid] for wid in ids]
    distance = 0.0
    chosen = points[0]
    for index in range(len(points) - 1, 0, -1):
        a, b = points[index - 1], points[index]
        distance += ((float(b["x"]) - float(a["x"])) ** 2
                     + (float(b["y"]) - float(a["y"])) ** 2) ** 0.5
        if distance >= offset_before_end_m:
            chosen = a
            break
    return {"pose": [float(chosen["x"]), float(chosen["y"]), float(chosen["heading_rad"])],
            "waypoint_id": chosen["id"], "lane_id": lane_id}


def lane_goal_after_start(graph: dict[str, Any], lane_id: str, offset_m: float) -> dict[str, Any]:
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    points = [graph["waypoints"][wid] for wid in ids]
    distance = 0.0
    chosen = points[-1]
    for index in range(len(points) - 1):
        a, b = points[index], points[index + 1]
        distance += ((float(b["x"]) - float(a["x"])) ** 2
                     + (float(b["y"]) - float(a["y"])) ** 2) ** 0.5
        if distance >= offset_m:
            chosen = b
            break
    return {"waypoint_id": chosen["id"], "lane_id": lane_id}


def load_release(path: Path) -> dict[str, Any]:
    release = json.loads(path.read_text(encoding="utf-8"))
    if release.get("schema") != "junction_exit_selection_release/v1":
        raise ValueError("unexpected release schema")
    if release.get("rule_version") != rules.RULE_VERSION:
        raise ValueError("release rule_version does not match the generator")
    return release


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", type=Path, default=None)
    parser.add_argument("--release", type=Path, default=ROOT / RELEASE_RELATIVE)
    parser.add_argument("--out", type=Path, default=ROOT / CONFIG_RELATIVE)
    parser.add_argument("--matrix", type=Path, default=DEFAULT_MATRIX)
    parser.add_argument("--summary", type=Path, default=DEFAULT_SUMMARY)
    args = parser.parse_args(argv)

    if args.graph is None:
        graph, source, base_sha = junction_plan.load_graph()
        base_raw = (ROOT / source).read_bytes()
    else:
        base_raw = Path(args.graph).read_bytes()
        graph = json.loads(base_raw.decode("utf-8"))
        source = str(Path(args.graph))
        base_sha = sha256(base_raw)
    release = load_release(Path(args.release))
    release_sha = sha256(Path(args.release).read_bytes())

    present = rules.present_records(graph)
    present_keys = {(item["junction"], item["entry_lane"], item["exit_lane"],
                     item["maneuver"]) for item in present}
    candidates = rules.enumerate_candidates(graph, present_keys)
    allowed_middle = {(record["junction"], record["entry_lane"], record["exit_lane"])
                      for record in release["released"] if record.get("middle_exit")}
    decisions = [rules.classify_candidate(graph, item, present,
                                          allowed_middle_exits=allowed_middle)
                 for item in candidates]

    accepted = [item for item in decisions if item["status"] == "statically_accepted"]
    by_key = {}
    for item in accepted:
        candidate = item["candidate"]
        key = (candidate["junction"], candidate["entry_lane"], candidate["exit_lane"])
        if key in by_key:
            raise ValueError("duplicate accepted candidate " + str(key))
        by_key[key] = item

    released = {}
    for record in release["released"]:
        key = (record["junction"], record["entry_lane"], record["exit_lane"])
        if key in released:
            raise ValueError("duplicate release " + str(key))
        if key not in by_key:
            raise ValueError("released connector is not statically accepted: " + str(key))
        released[key] = record

    connector_records = []
    probe_records = []
    used_connector_ids: set[str] = set()
    release_by_id = {record["id"]: record for record in release["released"]}
    for item in accepted:
        candidate = item["candidate"]
        key = (candidate["junction"], candidate["entry_lane"], candidate["exit_lane"])
        connector_id = stable_connector_id(candidate)
        if connector_id in used_connector_ids:
            raise ValueError("connector id collision: " + connector_id)
        used_connector_ids.add(connector_id)
        nodes = rules.cubic_nodes(
            (candidate["entry_x"], candidate["entry_y"], 0.0),
            (candidate["exit_x"], candidate["exit_y"], 0.0),
            candidate["entry_heading_rad"], candidate["exit_heading_rad"])
        middle = nodes[1:-1]
        geometry = geometry_record(candidate, middle)
        status = "route_enabled" if key in released else "candidate_unverified"
        connector_records.append({
            "id": connector_id,
            "junction_id": candidate["junction"],
            "entry_lane_id": candidate["entry_lane"],
            "exit_lane_id": candidate["exit_lane"],
            "maneuver": candidate["maneuver"],
            "rule_version": rules.RULE_VERSION,
            "geometry_sha256": geometry["sha256"],
            "nodes": geometry["payload"]["nodes"],
            "conditions": item["conditions"],
            "status": status,
            "evidence": released.get(key, {}).get("evidence"),
            "release_id": released.get(key, {}).get("id"),
            "reason": released.get(key, {}).get("reason"),
            "geometry": item["geometry"],
            "lane_change_evidence": {
                "crossed_lanes": [hit["lane"] for hit in candidate["adjacent_crossings"]],
                "crossing_from_exit_m": [hit["from_exit_m"] for hit in candidate["adjacent_crossings"]],
                "lane_index_delta": candidate["exit_index"] - candidate["entry_index"],
            },
        })

    enabled_by_key = {(item["junction_id"], item["entry_lane_id"], item["exit_lane_id"]): item
                      for item in connector_records if item["status"] == "route_enabled"}
    for probe in release.get("probes", []):
        release_id = probe["release_id"]
        if release_id not in release_by_id:
            raise ValueError("probe references an unknown release id: " + release_id)
        record = release_by_id[release_id]
        key = (record["junction"], record["entry_lane"], record["exit_lane"])
        connector = enabled_by_key.get(key)
        if connector is None:
            raise ValueError("probe connector is not route_enabled: " + str(key))
        start = lane_pose_at(graph, record["entry_lane"],
                             float(probe["start_offset_before_lane_end_m"]))
        goal = lane_goal_after_start(graph, record["exit_lane"],
                                     float(probe["goal_offset_after_lane_start_m"]))
        probe_records.append({
            "id": probe["id"],
            "junction_id": record["junction"],
            "connector_id": connector["id"],
            "release_id": release_id,
            "start_pose": start["pose"],
            "start_waypoint_id": start["waypoint_id"],
            "start_lane_id": record["entry_lane"],
            "start_road_id": graph["lanes"][record["entry_lane"]]["road_id"],
            "goal_waypoint_id": goal["waypoint_id"],
            "goal_lane_id": record["exit_lane"],
            "start_offset_before_lane_end_m": probe["start_offset_before_lane_end_m"],
            "goal_offset_after_lane_start_m": probe["goal_offset_after_lane_start_m"],
        })

    statistics = {
        "present_connectors": len(present),
        "candidates": len(decisions),
        "statically_accepted": len(accepted),
        "rejected": len(decisions) - len(accepted),
        "route_enabled": sum(1 for item in connector_records if item["status"] == "route_enabled"),
        "candidate_unverified": sum(1 for item in connector_records
                                    if item["status"] == "candidate_unverified"),
        "per_junction_enabled": dict(Counter(item["junction_id"] for item in connector_records
                                             if item["status"] == "route_enabled")),
    }
    config = {
        "schema": "junction_exit_selection_config/v1",
        "rule_version": rules.RULE_VERSION,
        "generator": "generate_junction_exit_selection.py",
        "generator_version": rules.GENERATOR_VERSION,
        "base_graph": source,
        "base_graph_sha256": base_sha,
        "release_manifest": RELEASE_RELATIVE,
        "release_manifest_sha256": release_sha,
        "statistics": statistics,
        "connectors": sorted(connector_records, key=lambda item: item["id"]),
        "probes": sorted(probe_records, key=lambda item: item["id"]),
    }
    config_bytes = (json.dumps(config, indent=2, sort_keys=True) + "\n").encode("utf-8")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(config_bytes)
    config_sha = sha256(config_bytes)

    matrix = {
        "schema": "junction_exit_connection_matrix/v1",
        "rule_version": rules.RULE_VERSION,
        "base_graph": source,
        "base_graph_sha256": base_sha,
        "release_manifest_sha256": release_sha,
        "config": CONFIG_RELATIVE,
        "config_sha256": config_sha,
        "statistics": statistics,
        "connectors": [
            {
                "connector_id": item["id"],
                "junction": item["junction_id"],
                "entry_lane": item["entry_lane_id"],
                "exit_lane": item["exit_lane_id"],
                "maneuver": item["maneuver"],
                "status": item["status"],
                "conditions": item["conditions"],
                "geometry": item["geometry"],
                "lane_change_evidence": item["lane_change_evidence"],
                "evidence": item["evidence"],
            }
            for item in config["connectors"]
        ],
        "rejected_candidates": [
            {
                "junction": item["candidate"]["junction"],
                "entry_lane": item["candidate"]["entry_lane"],
                "exit_lane": item["candidate"]["exit_lane"],
                "maneuver": item["candidate"]["maneuver"],
                "reasons": item["reasons"],
                "geometry_passed": item["geometry"]["passed"],
                "min_radius_m": item["geometry"]["min_radius_m"],
            }
            for item in decisions if item["status"] != "statically_accepted"
        ],
        "probes": probe_records,
    }
    args.matrix.parent.mkdir(parents=True, exist_ok=True)
    args.matrix.write_text(json.dumps(matrix, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    lines = [
        "# Nine-junction exit-selection candidate matrix",
        "",
        f"- base graph sha256: `{base_sha}`",
        f"- rule: `{rules.RULE_VERSION}` (generator {rules.GENERATOR_VERSION})",
        f"- config sha256: `{config_sha}`",
        f"- present connectors: {statistics['present_connectors']}",
        f"- absent candidates: {statistics['candidates']}",
        f"- statically accepted: {statistics['statically_accepted']}",
        f"- rejected: {statistics['rejected']}",
        f"- route enabled (planned evidence): {statistics['route_enabled']}",
        f"- candidate unverified (not routed): {statistics['candidate_unverified']}",
        "",
        "## Released connectors",
        "",
        "| id | junction | entry | exit | lanes | geometry R m | merge yield | evidence |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for item in config["connectors"]:
        if item["status"] != "route_enabled":
            continue
        entry = item["entry_lane_id"].split(":")
        exit_lane = item["exit_lane_id"].split(":")
        lines.append(
            f"| `{item['id']}` | {item['junction_id']} | {item['entry_lane_id']} | "
            f"{item['exit_lane_id']} | {entry[-1]}->{exit_lane[-1]} | "
            f"{item['geometry']['min_radius_m']} | {item['conditions']['merge_yield']} | "
            f"{item['evidence']} |")
    lines.extend(["", "## Rejected candidate reasons", ""])
    for reason, count in sorted(Counter(
            reason.split(":")[0] for item in decisions for reason in item["reasons"]).items()):
        lines.append(f"- `{reason}`: {count}")
    args.summary.parent.mkdir(parents=True, exist_ok=True)
    args.summary.write_text("\n".join(lines) + "\n", encoding="utf-8")

    print(json.dumps({"config": str(args.out.relative_to(ROOT)), "config_sha256": config_sha,
                      "matrix": str(args.matrix.relative_to(ROOT)), "statistics": statistics},
                     indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
