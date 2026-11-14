#!/usr/bin/env python3
"""Carry destination connector nodes onto a freshly generated city road graph.

Destination connectors are reusable only while every road/lane waypoint keeps
its identity and geometry. Any road geometry/topology change is rejected so a
stale parking/exit connector cannot be attached to a new map silently.
"""
from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any


def merge_navigation_destinations(core_graph: dict[str, Any],
                                  destination_graph: dict[str, Any]) -> dict[str, Any]:
    """Merge the old destination-only nodes/edges into a fresh generated map."""
    def same_json_value(left: Any, right: Any) -> bool:
        # Generator geometry is represented with tuples in memory and JSON
        # arrays on disk; compare their serialized schema forms.
        return json.dumps(left, sort_keys=True) == json.dumps(right, sort_keys=True)

    if core_graph.get("traffic_side") != destination_graph.get("traffic_side"):
        raise ValueError("Destination graph traffic side does not match the generated road graph")
    if not same_json_value(core_graph.get("roads"), destination_graph.get("roads")):
        raise ValueError("Road geometry changed; regenerate destination connectors before merging")
    if not same_json_value(core_graph.get("junctions"), destination_graph.get("junctions")):
        raise ValueError("Junction topology changed; regenerate destination connectors before merging")
    if not same_json_value(core_graph.get("lanes"), destination_graph.get("lanes")):
        raise ValueError("Lane topology changed; regenerate destination connectors before merging")

    core_nodes = core_graph.get("waypoints", {})
    prior_nodes = destination_graph.get("waypoints", {})
    for waypoint_id in core_nodes.keys() & prior_nodes.keys():
        current, previous = core_nodes[waypoint_id], prior_nodes[waypoint_id]
        for key in ("x", "y", "z", "heading_rad", "road_id", "lane_id", "direction"):
            if current.get(key) != previous.get(key):
                raise ValueError(
                    f"Road waypoint geometry changed at {waypoint_id}; "
                    "regenerate destination connectors before merging"
                )

    extra_nodes = {waypoint_id: node for waypoint_id, node in prior_nodes.items()
                   if waypoint_id not in core_nodes}
    graph = dict(core_graph)
    graph["waypoints"] = dict(core_nodes)
    graph["waypoints"].update(extra_nodes)
    core_edges = list(core_graph.get("edges", ()))
    destination_edges = [edge for edge in destination_graph.get("edges", ())
                         if edge.get("from") in extra_nodes or edge.get("to") in extra_nodes]
    all_ids = set(graph["waypoints"])
    if any(edge.get("from") not in all_ids or edge.get("to") not in all_ids
           for edge in destination_edges):
        raise ValueError("Destination connector edge refers to an absent road/destination waypoint")
    edges = core_edges + destination_edges
    graph["edges"] = edges

    for node in graph["waypoints"].values():
        node["next"] = []
        node["previous"] = []
    for edge in edges:
        graph["waypoints"][edge["from"]]["next"].append(edge["to"])
        graph["waypoints"][edge["to"]]["previous"].append(edge["from"])

    summary = dict(core_graph.get("summary", {}))
    summary.update(
        roads=len(graph.get("roads", {})),
        junctions=len(graph.get("junctions", {})),
        lane_tracks=len(graph.get("lanes", {})),
        waypoints=len(graph["waypoints"]),
        edges=len(edges),
        edge_types=dict(Counter(edge.get("type", "unknown") for edge in edges)),
        waypoint_kinds=dict(Counter(node.get("kind", "unknown")
                                    for node in graph["waypoints"].values())),
        waypoints_with_destinations=len(graph["waypoints"]),
    )
    old_summary = destination_graph.get("summary", {})
    for key in ("destination_exits", "perimeter_exit_stop_type", "parking_destinations"):
        if key in old_summary:
            summary[key] = old_summary[key]
    graph["summary"] = summary
    return graph


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("core_graph", type=Path, help="freshly generated road waypoint graph")
    parser.add_argument("destination_graph", type=Path,
                        help="previous navigation graph containing destination connectors")
    parser.add_argument("-o", "--output", type=Path, required=True,
                        help="navigation graph to write; may equal destination_graph")
    args = parser.parse_args()
    core = json.loads(args.core_graph.read_text(encoding="utf-8"))
    destination = json.loads(args.destination_graph.read_text(encoding="utf-8"))
    graph = merge_navigation_destinations(core, destination)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(graph, indent=2, ensure_ascii=False) + "\n",
                           encoding="utf-8")
    print(json.dumps(graph["summary"], indent=2, ensure_ascii=False))
    print("Written:", args.output)


if __name__ == "__main__":
    main()
