#!/usr/bin/env python3
"""Summarise a native City Demo D2 frame trace.

The input is the controller's own per-cycle record (GROUP2_FRAME_TRACE), not a
navigation request written by a test harness.  The output is the connector-level
route, the visual-handover recovery after every junction, the C3 merge-gate
observations and the final parking result.

Usage:
    python analyze_native_d2.py --frames <frames.jsonl> --out <route.json>
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

DEFAULT_DESTINATION = "EXIT_G_V_B_4_5"
DEFAULT_BAY = "PARK_G_V_B_4_5_L_04"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def heading_delta_deg(start: float, end: float) -> float:
    return math.degrees(math.atan2(math.sin(end - start), math.cos(end - start)))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=Path, required=True)
    parser.add_argument("--config", type=Path,
                        default=Path("examples/webots_demo/config/"
                                     "junction_exit_selection_v2.json"))
    parser.add_argument("--base-graph", type=Path,
                        default=Path("examples/webots_demo/waypoints/"
                                     "group2_city_navigation_waypoints.json"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--destination", default=DEFAULT_DESTINATION)
    parser.add_argument("--bay", default=DEFAULT_BAY)
    args = parser.parse_args(argv)

    config_bytes = args.config.read_bytes()
    config = json.loads(config_bytes.decode("utf-8"))
    connectors = {item["id"]: item for item in config["connectors"]
                  if item.get("status") == "route_enabled"}
    base_graph = json.loads(args.base_graph.read_text(encoding="utf-8"))
    base_connectors = {}
    for edge in base_graph["edges"]:
        identity = None
        for node in (edge.get("from"), edge.get("to")):
            if not isinstance(node, str):
                continue
            parts = node.split(":")
            if len(parts) >= 3 and parts[1][0] in "CX" and parts[1][1:].isdigit():
                identity = parts[0] + ":" + parts[1]
                break
        if identity is not None:
            base_connectors.setdefault(identity, {
                "maneuver": edge.get("type"),
                "entry_lane_id": edge.get("from_lane_id"),
                "exit_lane_id": edge.get("to_lane_id"),
            })

    rows = []
    with args.frames.open(encoding="utf-8") as handle:
        for line in handle:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            state = row.get("vision_navigation") or {}
            if state.get("destination_id") != args.destination:
                continue
            rows.append(row)
    if not rows:
        raise SystemExit("no frame belongs to " + args.destination)

    go = rows[0]
    last = rows[-1]
    traversals = []
    current = None
    for row in rows:
        if row.get("driving_phase") != "JUNCTION_TRAVERSE":
            continue
        key = (row.get("junction_id"), row.get("connector_id"))
        if current is None or current["key"] != key:
            if current is not None:
                traversals.append(current)
            current = {
                "key": key, "first_t": row["t"], "last_t": row["t"],
                "first_x": row["x"], "first_y": row["y"],
                "last_x": row["x"], "last_y": row["y"],
                "first_heading_rad": row["heading_rad"],
                "last_heading_rad": row["heading_rad"],
                "exit_lane_id": row.get("exit_lane_id"),
                "path_sources": [], "frames": 0,
            }
        current["last_t"] = row["t"]
        current["last_x"] = row["x"]
        current["last_y"] = row["y"]
        current["last_heading_rad"] = row["heading_rad"]
        current["exit_lane_id"] = row.get("exit_lane_id")
        current["frames"] += 1
        source = row.get("path_source")
        if source not in current["path_sources"]:
            current["path_sources"].append(source)
    if current is not None:
        traversals.append(current)

    route = []
    for item in traversals:
        junction, connector_id = item["key"]
        record = dict(base_connectors.get(connector_id) or {})
        record.update({key: value for key, value in
                       (connectors.get(connector_id) or {}).items()
                       if value is not None})
        route.append({
            "junction": junction,
            "connector": connector_id,
            "action": record.get("maneuver"),
            "entry_lane": record.get("entry_lane_id"),
            "exit_lane": record.get("exit_lane_id") or item["exit_lane_id"],
            "first_t": item["first_t"],
            "last_t": item["last_t"],
            "frames": item["frames"],
            "heading_start_deg": round(math.degrees(item["first_heading_rad"]), 2),
            "heading_end_deg": round(math.degrees(item["last_heading_rad"]), 2),
            "heading_change_deg": round(heading_delta_deg(
                item["first_heading_rad"], item["last_heading_rad"]), 2),
            "start_xy_m": [round(item["first_x"], 3), round(item["first_y"], 3)],
            "end_xy_m": [round(item["last_x"], 3), round(item["last_y"], 3)],
            "merge_yield": bool((record.get("conditions") or {}).get("merge_yield")),
            "yield_connectors": list(
                (record.get("conditions") or {}).get("yield_connectors") or []),
        })

    # Visual handover after every traverse: one entry per continuous
    # LANE_REACQUIRE run, ending at the first ROAD_LANE_KEEP frame whose path
    # came from the camera again.
    handovers = []
    previous_phase = None
    for index, row in enumerate(rows):
        phase = row.get("driving_phase")
        if phase == "LANE_REACQUIRE" and previous_phase != "LANE_REACQUIRE":
            after = None
            for later in rows[index + 1:]:
                if (later.get("driving_phase") == "ROAD_LANE_KEEP"
                        and later.get("path_source") == "ego_corridor"):
                    after = later
                    break
                if later.get("driving_phase") in (
                        "JUNCTION_APPROACH", "JUNCTION_TRAVERSE",
                        "PARK_APPROACH"):
                    break
            if after is not None:
                handovers.append({
                    "junction": row.get("junction_id"),
                    "connector": row.get("connector_id"),
                    "reacquire_start_t": row["t"],
                    "reacquire_end_t": after["t"],
                    "reacquire_s": round(after["t"] - row["t"], 3),
                    "station_at_start_m": row.get("route_station_m"),
                    "station_at_handover_m": after.get("route_station_m"),
                    "distance_since_reacquire_start_m": round(
                        float(after.get("route_station_m") or 0.0)
                        - float(row.get("route_station_m") or 0.0), 3),
                    "lane_confidence": after.get("lane_confidence"),
                    "path_source": after.get("path_source"),
                })
        previous_phase = phase

    c3 = next((item for item in traversals
               if item["key"][0] == "G_C3"
               and item["key"][1] == "G_C3:X03760562"), None)
    merge_states = Counter()
    merge_coverage = set()
    merge_unknown_max = 0.0
    merge_conflict_max = 0.0
    if c3 is not None:
        for row in rows:
            if not (c3["first_t"] <= row["t"] <= c3["last_t"]):
                continue
            if row.get("connector_id") != "G_C3:X03760562":
                continue
            state = (row.get("vision_navigation") or {}).get("merge_state") or {}
            merge_states[str(state.get("state"))] += 1
            for item in state.get("coverage") or ():
                if item.get("lane_id") == "merge:G_C3:C00107":
                    merge_coverage.add(item.get("fraction"))
            merge_unknown_max = max(
                merge_unknown_max,
                float((row.get("vision_navigation") or {}).get(
                    "merge_unknown_wait_s") or 0.0))
            merge_conflict_max = max(
                merge_conflict_max,
                float((row.get("vision_navigation") or {}).get(
                    "merge_conflict_wait_s") or 0.0))

    # Driven road distance: from GO to the first parking-approach frame.  The
    # parking manoeuvre itself is a separate bounded phase and is not counted in
    # the planned road route.
    go_index = rows.index(go)
    road_rows = []
    for row in rows[go_index:]:
        if row.get("driving_phase") == "PARK_APPROACH":
            break
        road_rows.append(row)
    road_length = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                      for a, b in zip(road_rows, road_rows[1:]))
    total_length = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                       for a, b in zip(rows, rows[1:]))

    junctions = [item["junction"] for item in route]
    final_state = last.get("vision_navigation") or {}
    parking_rows = [row for row in rows
                    if row.get("driving_phase") == "PARK_APPROACH"]
    parking_start_station = (float(((parking_rows[0].get("vision_navigation") or {})
                                    .get("station_m")) or 0.0)
                             if parking_rows else None)
    parking_goal_station = float(final_state.get("goal_station_m") or 0.0)
    enabled = sorted((item for item in config["connectors"]
                      if item.get("status") == "route_enabled"),
                     key=lambda item: item["id"])
    derived_payload = {
        "schema": "junction_exit_graph/v1",
        "rule_version": config["rule_version"],
        "base_graph_sha256": config["base_graph_sha256"],
        "config_sha256": hashlib.sha256(config_bytes).hexdigest(),
        "connectors": [{
            "id": item["id"],
            "junction_id": item["junction_id"],
            "entry_lane_id": item["entry_lane_id"],
            "exit_lane_id": item["exit_lane_id"],
            "maneuver": item["maneuver"],
            "geometry_sha256": item["geometry_sha256"],
        } for item in enabled],
    }
    derived_graph_sha = hashlib.sha256(json.dumps(
        derived_payload, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()
    result = {
        "schema": "native_city_demo_route/v1",
        "destination_id": args.destination,
        "parking_bay_id": args.bay,
        "frames_file": str(args.frames),
        "frames_sha256": sha256(args.frames),
        "frames_bytes": args.frames.stat().st_size,
        "frames_rows": len(rows),
        "config_path": str(args.config).replace("\\", "/"),
        "config_sha256": hashlib.sha256(config_bytes).hexdigest(),
        "graph_sha256": derived_graph_sha,
        "go_t": go["t"],
        "last_t": last["t"],
        "plan_goal_station_m": (go.get("vision_navigation") or {}).get(
            "goal_station_m"),
        "route": route,
        "junctions": junctions,
        "no_east_detour": not ({"G_D2", "G_D3"} & set(junctions)),
        "handovers": handovers,
        "merge_gate": {
            "connector": "G_C3:X03760562",
            "yield_connector": "G_C3:C00107",
            "states": dict(merge_states),
            "coverage_fraction": sorted(merge_coverage),
            "max_conflict_wait_s": round(merge_conflict_max, 3),
            "max_unknown_wait_s": round(merge_unknown_max, 3),
            "bounded_wait_s": 8.0,
        } if c3 is not None else None,
        "road_station_at_takeover_m": round(
            float(road_rows[-1].get("route_station_m") or 0.0), 3),
        "parking_phase_distance_m": (None if parking_start_station is None else
                                      round(parking_goal_station - parking_start_station, 3)),
        "driven_road_length_m": round(road_length, 2),
        "driven_total_length_m": round(total_length, 2),
        "final": {
            "state": final_state.get("state"),
            "parked": bool(final_state.get("parked")),
            "parking_phase": final_state.get("parking_phase"),
            "parking_bay_id": final_state.get("parking_bay_id"),
            "reason": final_state.get("reason"),
            "x": round(last["x"], 3),
            "y": round(last["y"], 3),
            "heading_rad": round(last["heading_rad"], 6),
            "heading_deg": round(math.degrees(last["heading_rad"]), 3),
            "speed_mps": last.get("speed_mps"),
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "route": [(item["junction"], item["connector"], item["action"],
                   item["exit_lane"]) for item in route],
        "no_east_detour": result["no_east_detour"],
        "road_length_m": result["driven_road_length_m"],
        "final": result["final"],
        "merge_states": result["merge_gate"]["states"] if c3 is not None else None,
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())