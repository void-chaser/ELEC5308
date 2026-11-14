#!/usr/bin/env python3
"""Independent Dijkstra check of the selected-graph main routes.

The search is implemented here (heap Dijkstra), not by calling the production
A*.  It uses the same pre-search legality/executability filters and the same
edge-time model, then compares the optimal cost with the planner route.
"""
from __future__ import annotations

import argparse
import heapq
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
for _path in (ROOT / "examples/webots_demo/tools",
              ROOT / "examples/webots_demo/controllers/group2_demo"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import vision_road_route
from route_cost_model import RouteCostModel

START = (-1.75, -300.0, math.pi / 2)


def filtered_edges(graph, model):
    kept = []
    for edge in graph["edges"]:
        kind = edge.get("type")
        if kind in vision_road_route.CHANGE_TYPES:
            continue
        if kind in vision_road_route.CONNECTOR_TYPES:
            if not vision_road_route.connector_applicability(graph, edge, [])["accepted"]:
                continue
            if not vision_road_route.junction_exit_connector(graph, edge):
                continue
            if not model.connector_executable(edge):
                continue
        kept.append(edge)
    return kept


def dijkstra(graph, edges, start, goal, model):
    adjacency = {}
    for edge in edges:
        adjacency.setdefault(edge["from"], []).append(edge)
    points = graph["waypoints"]
    best = {start: 0.0}
    queue = [(0.0, start)]
    while queue:
        cost, node = heapq.heappop(queue)
        if cost > best.get(node, math.inf) + 1e-9:
            continue
        if node == goal:
            return cost
        a = points[node]
        for edge in adjacency.get(node, ()):
            b = points[edge["to"]]
            step = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            candidate = cost + model.edge_time_s(edge, step)
            if candidate < best.get(edge["to"], math.inf) - 1e-12:
                best[edge["to"]] = candidate
                heapq.heappush(queue, (candidate, edge["to"]))
    return None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/issue49-evidence/20261106-junction-exit/independent_search.json")
    args = parser.parse_args(argv)
    graph, source, sha = junction_plan.load_graph(exit_selection=True)
    model = RouteCostModel.from_graph(graph)
    edges = filtered_edges(graph, model)
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    start_lane = destination_routes.lane_identity(graph, START)
    start = start_lane["start_waypoint_id"]
    rows = []
    for record in destination_routes.main_exits():
        plan = router.plan(START, record["id"], 1)
        goal = plan.plan.goal_waypoint_id
        independent = dijkstra(graph, edges, start, goal, model)
        planner = plan.route.get("estimated_travel_time_s")
        rows.append({
            "destination_id": record["id"],
            "start_waypoint_id": start,
            "goal_waypoint_id": goal,
            "planner_cost_s": planner,
            "independent_cost_s": (None if independent is None
                                   else round(independent, 2)),
            "cost_delta_s": (None if independent is None
                             else round(float(planner) - independent, 3)),
            "planner_connectors": [segment.connector_id for segment in plan.plan.segments],
        })
    result = {
        "schema": "issue49_independent_search/v1",
        "graph_sha256": sha,
        "start_pose": list(START),
        "start_waypoint_id": start,
        "start_lane_id": start_lane["lane_id"],
        "edges_after_filter": len(edges),
        "destinations": rows,
    }
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "destinations": len(rows),
                      "edges": len(edges)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
