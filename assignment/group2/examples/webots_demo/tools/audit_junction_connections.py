#!/usr/bin/env python3
"""Audit every junction connection the 11 main routes could use.

The audit answers one question with numbers instead of adjectives: for each
entry lane and each manoeuvre the road actually paints an arrow for, is the
lane-rule exit already in the graph, and if not, why is the alternative not
adopted?

Design rules this version fixes (v1 conflated them):

* present connectors and absent candidates are measured by the same functions
  and classified by the same relation vocabulary;
* the minimum centreline distance is not a body clearance, and it is never a
  rejection reason on its own.  Two connectors that merge into one exit lane
  necessarily touch at the lane mouth (the graph's own G_C4:C00128/C00129 lane
  drop is exactly that), so the metric is reported and the relation decides;
* a lane change inside the junction is evidenced by the candidate crossing an
  adjacent lane's centreline before the lane mouth, not by comparing lane
  indices.  The index delta is kept as a label only;
* project-rule exclusion, geometry failure, potential conflict and undetermined
  evidence are four separate outputs;
* what the audit cannot decide (real-world legality) stays undetermined.

This tool is offline and read-only: it writes its report, never the graph.
"""
from __future__ import annotations

import argparse
import heapq
import itertools
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
TOOLS = Path(__file__).resolve().parent
for _path in (CONTROLLER, TOOLS):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import connector_geometry
import destination_routes
import junction_config
import junction_plan
import vision_road_route
from generate_webots_waypoints import cubic_curve
from plan_waypoint_route import nearest_waypoint
from route_cost_model import RouteCostModel

SCHEMA = "issue49_junction_connection_audit/v2"
START_POSE = (-1.75, -300.0, math.pi / 2)
STRAIGHT_LIMIT_RAD = math.radians(35.0)
U_TURN_LIMIT_RAD = math.radians(150.0)
VEHICLE_WIDTH_M = junction_config.GEOMETRY_VEHICLE_WIDTH_M
LANE_WIDTH_M = 3.5
SHARED_ENDPOINT_M = 1.0
ADJACENT_CROSSING_MIN_FROM_EXIT_M = 2.0
SAVING_EPS_M = 0.5

VERDICT_ORDER = ("geometry_failure", "potential_conflict", "policy_excluded",
                 "undetermined", "no_objection")


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def lane_count(graph: dict[str, Any], lane: dict[str, Any]) -> int:
    road = graph["roads"][lane["road_id"]]
    if lane["direction"] == "F":
        return int(road["number_of_forward_lanes"])
    return int(road["number_of_lanes"]) - int(road["number_of_forward_lanes"])


def permitted_maneuvers(lane_index: int, count: int) -> list[str]:
    if count <= 1:
        return ["straight", "left", "right"]
    permitted = ["straight"]
    if lane_index == 0:
        permitted.append("right")
    if lane_index == count - 1:
        permitted.append("left")
    return permitted


def maneuver_for(entry_heading: float, exit_heading: float) -> str:
    delta = wrap(exit_heading - entry_heading)
    if abs(delta) < STRAIGHT_LIMIT_RAD:
        return "straight"
    return "right" if delta < 0 else "left"


def generator_exit_index(src_index: int, src_count: int, dst_count: int) -> int:
    expected = (src_index + 0.5) * dst_count / max(1, src_count) - 0.5
    return max(0, min(dst_count - 1, round(expected)))


def node_id(graph: dict[str, Any], lane_id: str, last: bool) -> str:
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    return ids[-1] if last else ids[0]


def cubic_nodes(start, end, heading_start, heading_end, spacing=2.0):
    points = cubic_curve((start[0], start[1], start[2]), heading_start,
                         (end[0], end[1], end[2]), heading_end, spacing)
    nodes = []
    for index, point in enumerate(points):
        if index == 0:
            a, b = points[0], points[1]
        elif index == len(points) - 1:
            a, b = points[-2], points[-1]
        else:
            a, b = points[index - 1], points[index + 1]
        nodes.append({
            "x": float(point[0]), "y": float(point[1]), "z": float(point[2]),
            "heading_rad": math.atan2(b[1] - a[1], b[0] - a[0]),
        })
    return nodes


def lateral_at_exit(entry_node: dict[str, Any], exit_node: dict[str, Any]) -> float:
    heading = float(entry_node["heading_rad"])
    dx = float(exit_node["x"]) - float(entry_node["x"])
    dy = float(exit_node["y"]) - float(entry_node["y"])
    return -(dx) * math.sin(heading) + dy * math.cos(heading)


def heading_change_deg(entry_node: dict[str, Any], exit_node: dict[str, Any]) -> float:
    return math.degrees(wrap(float(exit_node["heading_rad"])
                             - float(entry_node["heading_rad"])))


def segment_intersection(p1, p2, p3, p4):
    d1 = (p2[0] - p1[0], p2[1] - p1[1])
    d2 = (p4[0] - p3[0], p4[1] - p3[1])
    denom = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(denom) < 1e-12:
        return None
    t = ((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / denom
    u = ((p3[0] - p1[0]) * d1[1] - (p3[1] - p1[1]) * d1[0]) / denom
    if -1e-9 <= t <= 1 + 1e-9 and -1e-9 <= u <= 1 + 1e-9:
        return (p1[0] + t * d1[0], p1[1] + t * d1[1])
    return None


def crossing_points(a, b):
    found = []
    for p1, p2 in itertools.pairwise(a):
        for p3, p4 in itertools.pairwise(b):
            point = segment_intersection(p1, p2, p3, p4)
            if point is not None:
                found.append(point)
    return found


def point_to_polyline(point, polyline) -> float:
    return connector_geometry.point_to_polyline_distance(point, tuple(polyline))


def min_centerline_distance(a, b) -> float:
    return min(min(point_to_polyline(point, b) for point in a[::2]),
               min(point_to_polyline(point, a) for point in b[::2]))


def trim_tail(points, keep_m):
    trimmed = list(points)
    total = 0.0
    while len(trimmed) > 2 and total < keep_m:
        total += math.hypot(trimmed[-1][0] - trimmed[-2][0],
                            trimmed[-1][1] - trimmed[-2][1])
        trimmed.pop()
    return trimmed


def lane_extension(graph, lane_id, length_m=60.0):
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    last = graph["waypoints"][ids[-1]]
    heading = float(last["heading_rad"])
    return [(float(last["x"]), float(last["y"])),
            (float(last["x"]) + length_m * math.cos(heading),
             float(last["y"]) + length_m * math.sin(heading))]


def adjacent_lane_crossings(graph, entry_lane_id, maneuver, chain):
    """Which sibling lanes of the same approach does this straight path cross early?"""
    if maneuver != "straight":
        return []
    entry = graph["lanes"][entry_lane_id]
    road = entry["road_id"]
    direction = entry["direction"]
    points = [(node["x"], node["y"]) for node in chain]
    exit_point = points[-1]
    hits = []
    for lane_id, lane in graph["lanes"].items():
        if lane["road_id"] != road or lane["direction"] != direction:
            continue
        if lane_id == entry_lane_id:
            continue
        extension = lane_extension(graph, lane_id)
        for point in crossing_points(points, extension):
            distance_to_exit = math.hypot(point[0] - exit_point[0],
                                          point[1] - exit_point[1])
            if distance_to_exit > ADJACENT_CROSSING_MIN_FROM_EXIT_M:
                hits.append({
                    "lane": lane_id,
                    "at": [round(point[0], 2), round(point[1], 2)],
                    "from_exit_m": round(distance_to_exit, 2),
                })
    return hits


def _away_from_endpoints(point, a, b):
    for polyline in (a, b):
        if math.hypot(point[0] - polyline[0][0], point[1] - polyline[0][1]) < SHARED_ENDPOINT_M:
            return False
        if math.hypot(point[0] - polyline[-1][0], point[1] - polyline[-1][1]) < SHARED_ENDPOINT_M:
            return False
    return True


def relation(candidate, other, graph):
    """Classify the geometric relation between two connectors.

    The same function is applied to a pair of present connectors and to a
    candidate/present pair, so the two can never be explained differently.
    """
    shared_entry = candidate["entry_lane"] == other["entry_lane"]
    shared_exit = candidate["exit_lane"] == other["exit_lane"]
    same_approach = (candidate["entry_road"] == other["entry_road"]
                     and candidate["entry_direction"] == other["entry_direction"])
    crossings = crossing_points(candidate["points"], other["points"])
    meaningful = [point for point in crossings
                  if _away_from_endpoints(point, candidate["points"], other["points"])]
    close = trim_tail(candidate["points"], 8.0) if len(candidate["points"]) > 6 \
        else candidate["points"]
    other_close = trim_tail(other["points"], 8.0) if len(other["points"]) > 6 \
        else other["points"]
    distance = min_centerline_distance(close, other_close)
    crossed_lanes = {hit["lane"] for hit in candidate.get("adjacent_crossings", [])}
    if shared_entry:
        severity = "mutually_exclusive"
    elif (same_approach and other["entry_lane"] in crossed_lanes
          and other["maneuver"] == "straight"):
        # The candidate sweeps across this lane while that lane's own through
        # movement owns it.  This is the lane-change-inside-the-junction case.
        severity = "conflict"
    elif same_approach and meaningful:
        severity = "conflict"
    elif meaningful and not shared_exit:
        severity = "controlled_crossing"
    elif shared_exit:
        severity = "merge"
    else:
        # Proximity alone is never a verdict: the graph's own lane drop
        # (G_C4:C00128/C00129) touches at the mouth and must stay allowed.
        severity = "none"
    return {
        "with_connector": other["connector"],
        "with_entry_lane": other["entry_lane"],
        "with_exit_lane": other["exit_lane"],
        "with_maneuver": other["maneuver"],
        "shared_entry": shared_entry,
        "shared_exit": shared_exit,
        "same_approach": same_approach,
        "path_crossings": len(crossings),
        "meaningful_crossings": len(meaningful),
        "min_centerline_distance_m": round(distance, 3),
        "severity": severity,
    }


def build_records(graph, junctions=None):
    lanes = graph["lanes"]
    present = {}
    for edge in graph["edges"]:
        if edge.get("type") not in vision_road_route.CONNECTOR_TYPES:
            continue
        junction = edge.get("junction_id")
        entry = edge.get("from_lane_id")
        exit_lane = edge.get("to_lane_id")
        if not junction or not entry or not exit_lane:
            continue
        if junctions is not None and junction not in junctions:
            continue
        present[(junction, entry, exit_lane, edge["type"])] = (
            vision_road_route.connector_id_of(edge) or "")
    records = []
    for (junction, entry_lane, exit_lane, maneuver), connector in sorted(present.items()):
        chain = connector_geometry.connector_node_chain(
            graph, connector, entry_lane, exit_lane)
        entry = lanes[entry_lane]
        records.append({
            "connector": connector,
            "junction": junction,
            "maneuver": maneuver,
            "entry_lane": entry_lane,
            "exit_lane": exit_lane,
            "entry_road": entry["road_id"],
            "entry_direction": entry["direction"],
            "entry_index": int(entry["lane_index"]),
            "entry_count": lane_count(graph, entry),
            "exit_index": int(lanes[exit_lane]["lane_index"]),
            "exit_count": lane_count(graph, lanes[exit_lane]),
            "index_delta": int(lanes[exit_lane]["lane_index"]) - int(entry["lane_index"]),
            "lateral_offset_m": round(lateral_at_exit(chain[0], chain[-1]), 3),
            "heading_change_deg": round(heading_change_deg(chain[0], chain[-1]), 3),
            "points": [(node["x"], node["y"]) for node in chain],
            "adjacent_crossings": adjacent_lane_crossings(
                graph, entry_lane, maneuver, chain),
        })
    return records


def classify_present(graph, records):
    by_junction = {}
    for record in records:
        by_junction.setdefault(record["junction"], []).append(record)
    severity_counts = Counter()
    rows = []
    pair_examples = []
    for record in records:
        interactions = []
        for other in by_junction[record["junction"]]:
            if other["connector"] == record["connector"]:
                continue
            value = relation(record, other, graph)
            severity_counts[value["severity"]] += 1
            if value["severity"] != "none":
                interactions.append(value)
                if value["severity"] in ("merge", "conflict", "controlled_crossing"):
                    pair_examples.append({
                        "a": record["connector"], "b": other["connector"],
                        "severity": value["severity"],
                        "shared_exit": value["shared_exit"],
                        "same_approach": value["same_approach"],
                        "min_centerline_distance_m": value["min_centerline_distance_m"],
                    })
        rows.append({
            "connector": record["connector"],
            "junction": record["junction"],
            "maneuver": record["maneuver"],
            "entry_lane": record["entry_lane"],
            "exit_lane": record["exit_lane"],
            "index_delta": record["index_delta"],
            "lateral_offset_m": record["lateral_offset_m"],
            "adjacent_lane_crossings": record["adjacent_crossings"],
            "interactions": interactions,
        })
    return {"severity_counts": dict(severity_counts), "rows": rows,
            "pair_examples": pair_examples}


def verdict_for(graph, candidate, present):
    policy_reasons = []
    entry_index = candidate["entry_index"]
    entry_count = candidate["entry_count"]
    exit_index = candidate["exit_index"]
    exit_count = candidate["exit_count"]
    if candidate["maneuver"] == "straight":
        mapped = generator_exit_index(entry_index, entry_count, exit_count)
        candidate["straight_mapped_exit_index"] = mapped
        if exit_index != mapped:
            policy_reasons.append("exit_not_the_generator_straight_mapping")
    elif candidate["maneuver"] == "left":
        if exit_index != exit_count - 1:
            policy_reasons.append("left_exit_not_the_leftmost_lane")
    elif candidate["maneuver"] == "right" and entry_index != 0:
        policy_reasons.append("right_entry_is_not_the_rightmost_lane")

    chain = cubic_nodes(
        (candidate["entry_x"], candidate["entry_y"], 0.0),
        (candidate["exit_x"], candidate["exit_y"], 0.0),
        candidate["entry_heading_rad"], candidate["exit_heading_rad"])
    full_chain = [graph["waypoints"][candidate["entry_node"]],
                  *chain[1:-1],
                  graph["waypoints"][candidate["exit_node"]]]
    destination = graph["junctions"][candidate["junction"]]
    geometry = connector_geometry.check_chain(
        graph, (float(destination["x"]), float(destination["y"])),
        candidate["entry_lane"], candidate["exit_lane"], full_chain)
    candidate["geometry"] = {
        "passed": geometry["passed"],
        "reasons": geometry["reasons"],
        "min_radius_m": geometry["min_radius_m"],
        "steering_needed_rad": geometry["steering_needed_rad"],
        "steering_within_limit": geometry["steering_within_limit"],
        "endpoint_continuity": geometry["endpoints"]["passed"],
        "swept_body_off_tarmac_points": geometry["swept_body_outside_points"],
        "connector_length_m": geometry["connector_length_m"],
        "note": "geometry failure is independent of the project lane rule",
    }
    geometry_reasons = list(geometry["reasons"])
    candidate["points"] = [(node["x"], node["y"]) for node in full_chain]
    candidate["adjacent_crossings"] = adjacent_lane_crossings(
        graph, candidate["entry_lane"], candidate["maneuver"], full_chain)
    candidate["lane_geometry"] = {
        "entry_index": entry_index,
        "exit_index": exit_index,
        "index_delta": exit_index - entry_index,
        "lateral_offset_at_exit_m": round(
            lateral_at_exit(full_chain[0], full_chain[-1]), 3),
        "heading_change_deg": round(
            heading_change_deg(full_chain[0], full_chain[-1]), 3),
        "crosses_adjacent_lane_centrelines": [
            hit["lane"] for hit in candidate["adjacent_crossings"]],
        "lane_change_evidence": bool(candidate["adjacent_crossings"]),
        "note": ("the index delta is a label; lane_change_evidence is measured "
                 "from the path crossing an adjacent lane's centreline before "
                 "the lane mouth"),
    }
    interaction_records = []
    for other in present:
        if other["junction"] != candidate["junction"]:
            continue
        value = relation(candidate, other, graph)
        if value["severity"] != "none":
            interaction_records.append(value)
    conflicts = [item for item in interaction_records if item["severity"] == "conflict"]
    candidate["interactions"] = interaction_records
    candidate["classification"] = {
        "policy_excluded": bool(policy_reasons),
        "policy_reasons": policy_reasons,
        "geometry_failed": bool(geometry_reasons),
        "geometry_reasons": geometry_reasons,
        "potential_conflict": bool(conflicts),
        "conflict_count": len(conflicts),
        "real_world_legality": "undetermined",
    }
    if geometry_reasons:
        verdict = "geometry_failure"
    elif conflicts:
        verdict = "potential_conflict"
    elif policy_reasons:
        verdict = "policy_excluded"
    else:
        verdict = "no_objection"
    candidate["reasons"] = policy_reasons + geometry_reasons
    candidate["verdict"] = verdict
    candidate["in_current_graph"] = False
    return candidate


def build_candidates(graph, present_keys, junctions=None):
    lanes = graph["lanes"]
    points = graph["waypoints"]
    candidates = []
    selected = sorted(graph["junctions"] if junctions is None else junctions)
    for junction in selected:
        incoming = [(lane_id, lane) for lane_id, lane in lanes.items()
                    if lane["to_junction"] == junction]
        outgoing = [(lane_id, lane) for lane_id, lane in lanes.items()
                    if lane["from_junction"] == junction]
        for entry_id, entry in incoming:
            entry_count = lane_count(graph, entry)
            permitted = permitted_maneuvers(entry["lane_index"], entry_count)
            entry_end = points[node_id(graph, entry_id, True)]
            for exit_id, exit_lane in outgoing:
                if exit_lane["road_id"] == entry["road_id"]:
                    continue
                exit_start = points[node_id(graph, exit_id, False)]
                maneuver = maneuver_for(float(entry_end["heading_rad"]),
                                        float(exit_start["heading_rad"]))
                if abs(wrap(float(exit_start["heading_rad"])
                            - float(entry_end["heading_rad"]))) > U_TURN_LIMIT_RAD:
                    continue
                if maneuver not in permitted:
                    continue
                if (junction, entry_id, exit_id, maneuver) in present_keys:
                    continue
                candidates.append({
                    "junction": junction,
                    "entry_lane": entry_id,
                    "entry_index": int(entry["lane_index"]),
                    "entry_count": entry_count,
                    "entry_road": entry["road_id"],
                    "entry_direction": entry["direction"],
                    "exit_lane": exit_id,
                    "exit_index": int(exit_lane["lane_index"]),
                    "exit_count": lane_count(graph, exit_lane),
                    "maneuver": maneuver,
                    "entry_node": node_id(graph, entry_id, True),
                    "exit_node": node_id(graph, exit_id, False),
                    "entry_x": float(entry_end["x"]),
                    "entry_y": float(entry_end["y"]),
                    "entry_heading_rad": float(entry_end["heading_rad"]),
                    "exit_x": float(exit_start["x"]),
                    "exit_y": float(exit_start["y"]),
                    "exit_heading_rad": float(exit_start["heading_rad"]),
                })
    return candidates


def dijkstra(edges, points, start, model):
    adjacency = {}
    for edge in edges:
        adjacency.setdefault(edge["from"], []).append(edge)
    length = {start: 0.0}
    time = {start: 0.0}
    queue = [(0.0, start)]
    while queue:
        cost, node = heapq.heappop(queue)
        if cost > time[node] + 1e-9:
            continue
        a = points[node]
        for edge in adjacency.get(node, ()):
            target = edge["to"]
            b = points[target]
            step = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            candidate = cost + model.edge_time_s(edge, step)
            if candidate < time.get(target, math.inf) - 1e-12:
                time[target] = candidate
                length[target] = length[node] + step
                heapq.heappush(queue, (candidate, target))
    return length, time


def route_potential(graph, base_edges, start_id, goals, candidates):
    model = RouteCostModel.from_graph(graph)
    base_length, _base_time = dijkstra(base_edges, graph["waypoints"], start_id, model)
    for index, candidate in enumerate(candidates):
        extra_nodes = {}
        chain = cubic_nodes(
            (candidate["entry_x"], candidate["entry_y"], 0.0),
            (candidate["exit_x"], candidate["exit_y"], 0.0),
            candidate["entry_heading_rad"], candidate["exit_heading_rad"])
        prefix = f"CAND{index:05d}"
        ids = []
        for position, node in enumerate(chain[1:-1]):
            value = f"{prefix}:{position:04d}"
            extra_nodes[value] = {
                "id": value, "x": node["x"], "y": node["y"],
                "heading_rad": node["heading_rad"], "speed_mps": 5.0,
            }
            ids.append(value)
        edges = list(base_edges)
        previous = candidate["entry_node"]
        for value in ids:
            edges.append({"from": previous, "to": value,
                          "type": candidate["maneuver"], "speed_mps": 5.0,
                          "junction_id": candidate["junction"],
                          "from_lane_id": candidate["entry_lane"],
                          "to_lane_id": candidate["exit_lane"]})
            previous = value
        edges.append({"from": previous, "to": candidate["exit_node"],
                      "type": candidate["maneuver"], "speed_mps": 5.0,
                      "junction_id": candidate["junction"],
                      "from_lane_id": candidate["entry_lane"],
                      "to_lane_id": candidate["exit_lane"]})
        points = {**graph["waypoints"], **extra_nodes}
        length, _time = dijkstra(edges, points, start_id, model)
        savings = {}
        for destination, goal in goals.items():
            if goal not in length or goal not in base_length:
                continue
            delta = base_length[goal] - length[goal]
            if delta > SAVING_EPS_M:
                savings[destination] = round(delta, 1)
        candidate["saving_m"] = savings
        candidate["best_saving_m"] = max(savings.values()) if savings else 0.0


def _entry_matches(graph, edge):
    lane = graph["lanes"].get(edge.get("from_lane_id"))
    if lane is None:
        return True
    return edge["type"] in permitted_maneuvers(int(lane["lane_index"]),
                                               lane_count(graph, lane))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/issue49-evidence/20261106-route-audit/connection_audit.json")
    parser.add_argument("--out-md", type=Path, default=None)
    parser.add_argument("--skip-savings", action="store_true")
    args = parser.parse_args(argv)

    graph, source, sha = junction_plan.load_graph()
    model = RouteCostModel.from_graph(graph)
    present = build_records(graph)
    present_keys = {(row["junction"], row["entry_lane"], row["exit_lane"],
                     row["maneuver"]) for row in present}
    present_classification = classify_present(graph, present)
    candidates = build_candidates(graph, present_keys)
    candidates = [verdict_for(graph, candidate, present) for candidate in candidates]

    start = nearest_waypoint(graph, START_POSE[0], START_POSE[1],
                            math.degrees(START_POSE[2]), max_snap=40.0)
    router = destination_routes.DestinationRouter(graph, graph_source=source, graph_sha256=sha)
    goals = {}
    routes = {}
    for record in destination_routes.main_exits():
        plan = router.plan(START_POSE, record["id"], 1)
        goals[record["id"]] = plan.plan.goal_waypoint_id
        waypoints = plan.route["waypoints"]
        length = sum(math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                     for a, b in itertools.pairwise(waypoints))
        routes[record["id"]] = {
            "destination": record["id"],
            "bay": None if plan.parking is None else plan.parking.destination_id,
            "approach_lane": None if plan.parking is None else plan.parking.approach_lane_id,
            "route_length_m": round(length, 1),
            "estimated_travel_time_s": plan.route["estimated_travel_time_s"],
            "connectors": [
                {"junction": segment.junction_id, "connector": segment.connector_id,
                 "action": segment.action, "entry_lane": segment.entry_lane_id,
                 "exit_lane": segment.exit_lane_id,
                 "entry_index": int(graph["lanes"][segment.entry_lane_id]["lane_index"]),
                 "exit_index": int(graph["lanes"][segment.exit_lane_id]["lane_index"])}
                for segment in plan.plan.segments],
            "class": "shortest_on_current_graph",
        }

    if not args.skip_savings:
        base_edges = vision_road_route.usable_edges(
            graph, connector_filter=vision_road_route.junction_exit_connector)
        route_potential(graph, base_edges, start, goals, candidates)

    by_destination = {key: [] for key in routes}
    for candidate in candidates:
        for destination, saving in (candidate.get("saving_m") or {}).items():
            by_destination.setdefault(destination, []).append({
                "junction": candidate["junction"],
                "maneuver": candidate["maneuver"],
                "entry_lane": candidate["entry_lane"],
                "exit_lane": candidate["exit_lane"],
                "saving_m": saving,
                "verdict": candidate["verdict"],
                "policy_reasons": candidate["classification"]["policy_reasons"],
                "conflict_count": candidate["classification"]["conflict_count"],
            })
    for destination, entries in by_destination.items():
        entries.sort(key=lambda item: -item["saving_m"])
        route = routes.get(destination)
        if route is None:
            continue
        route["rejected_shortcuts"] = entries
        route["class"] = ("shorter_candidate_not_adopted" if entries
                          else "no_shorter_candidate")

    verdict_counts = Counter(candidate["verdict"] for candidate in candidates)
    reason_counts = Counter()
    for candidate in candidates:
        for reason in candidate["reasons"]:
            reason_counts[reason] += 1
    policy_only = [candidate for candidate in candidates
                   if candidate["verdict"] == "policy_excluded"]
    summary = {
        "present_connectors": len(present),
        "candidates_evaluated": len(candidates),
        "candidates_by_verdict": {key: verdict_counts.get(key, 0)
                                  for key in VERDICT_ORDER},
        "candidates_geometry_failed": verdict_counts.get("geometry_failure", 0),
        "candidates_potential_conflict": verdict_counts.get("potential_conflict", 0),
        "candidates_policy_excluded_only": len(policy_only),
        "candidates_undetermined": verdict_counts.get("undetermined", 0),
        "candidates_no_objection": verdict_counts.get("no_objection", 0),
        "candidates_that_would_shorten_a_route": sum(
            1 for candidate in candidates if candidate.get("best_saving_m", 0.0) > 0),
        "reason_counts": dict(reason_counts),
        "policy_only_without_conflict_evidence": sum(
            1 for candidate in policy_only
            if candidate["classification"]["conflict_count"] == 0),
        "present_pair_severity": present_classification["severity_counts"],
    }
    policy_removed = sum(
        1 for edge in graph["edges"]
        if edge.get("type") in vision_road_route.CONNECTOR_TYPES
        and not vision_road_route.connector_applicability(graph, edge)["accepted"])
    geometry_removed = sum(
        1 for edge in graph["edges"]
        if edge.get("type") in vision_road_route.CONNECTOR_TYPES
        and not model.connector_executable(edge))
    report = {
        "schema": SCHEMA,
        "graph": {"path": source, "sha256": sha},
        "cost_model": model.as_record(),
        "policy": {
            "route_policy": vision_road_route.POLICY_ID,
            "junction_exit_policy": vision_road_route.JUNCTION_EXIT_POLICY_ID,
            "lane_changes": "forbidden",
            "connectors_removed_by_policy": policy_removed,
            "connectors_removed_by_geometry": geometry_removed,
        },
        "entry_rule": {
            "source": "examples/webots_demo/tools/generate_grid_roads.py:road_markings",
            "rule": ["lane 0: straight + right", "last lane: straight + left",
                     "middle lanes: straight only", "single-lane road: all three"],
            "generated_connector_entry_violations": sum(
                1 for edge in graph["edges"]
                if edge.get("type") in vision_road_route.CONNECTOR_TYPES
                and not _entry_matches(graph, edge)),
        },
        "metric_notes": {
            "min_centerline_distance_m": (
                "centreline-to-centreline indicator, not a body clearance; "
                "1.73 m vehicles overlap at 1.73 m centreline distance"),
            "shared_exit_merge": (
                "two connectors ending on the same exit lane; they necessarily "
                "touch at the lane mouth, so the distance is not a conflict"),
            "controlled_crossing": (
                "paths from different approaches cross inside the signalised "
                "junction; the signals, not this audit, control that"),
            "lane_change_evidence": (
                "measured as the path crossing an adjacent lane's centreline "
                "before the lane mouth; the lane-index delta is only a label"),
            "real_world_legality": (
                "not decided by this audit; project rules are simulation "
                "simplifications, not road-authority permissions"),
        },
        "summary": summary,
        "routes": routes,
        "candidates": candidates,
        "present_connectors_in_graph": present_classification["rows"],
        "present_interaction_examples": present_classification["pair_examples"],
        "focus": [item for item in candidates
                  if item.get("best_saving_m", 0.0) > 0],
        "undetermined": [
            {
                "kind": "real_world_legality",
                "candidates": len(candidates),
                "statement": ("whether a rejected candidate is permitted on a real "
                              "road is not determined here"),
            }
        ],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    md = ["# Junction connection audit", "",
          f"Graph: {source} (sha256 {sha})", "",
          "## Scope and vocabulary", "",
          "Present connectors and absent candidates are measured by the same",
          "functions. The minimum centreline distance is an indicator, not a body",
          "clearance, and it is never a verdict on its own: the graph itself keeps",
          "G_C4:C00128/C00129, which merge into one exit lane and touch at the mouth.",
          "",
          f"* generated connectors: **{len(present)}**",
          f"* removed by the route policy: **{policy_removed}**",
          f"* removed by the vehicle geometry: **{geometry_removed}**",
          ("* entry-rule violations among generated connectors: "
           f"**{report['entry_rule']['generated_connector_entry_violations']}**"),
          f"* non-present entry/exit candidates evaluated: **{len(candidates)}**",
          "",
          "## Candidate verdicts", "",
          "| verdict | count |", "| --- | --- |"]
    for key in VERDICT_ORDER:
        md.append(f"| {key} | {summary['candidates_by_verdict'].get(key, 0)} |")
    md += ["",
           "Policy-only exclusions (project rule, no geometry failure and no measured",
           f"conflict): **{summary['policy_only_without_conflict_evidence']}**.",
           "",
           "Rejection reasons (a candidate can carry more than one):", ""]
    for reason, count in sorted(summary["reason_counts"].items()):
        md.append(f"* {reason}: {count}")
    md += ["", "## Present connectors under the same classification", "",
           "| severity | pairs |", "| --- | --- |"]
    for severity, count in sorted(present_classification["severity_counts"].items()):
        md.append(f"| {severity} | {count} |")
    md += ["", "The lane-drop pair at G_C4 is the calibration case:", ""]
    for example in present_classification["pair_examples"]:
        if example["a"] in ("G_C4:C00128", "G_C4:C00129") and \
                example["b"] in ("G_C4:C00128", "G_C4:C00129"):
            md.append(f"* {example['a']} / {example['b']}: {example['severity']}, "
                      f"shared exit {example['shared_exit']}, "
                      f"centreline distance {example['min_centerline_distance_m']} m")
    md += ["", "## Per-route result", "",
           "| target | route m | est. s | class | shortest non-adopted candidate |",
           "| --- | --- | --- | --- | --- |"]
    for destination, route in routes.items():
        best = route["rejected_shortcuts"][0] if route["rejected_shortcuts"] else None
        text = ("none" if best is None else
                f"{best['junction']} {best['maneuver']} "
                f"{best['entry_lane']}->{best['exit_lane']} -{best['saving_m']} m "
                f"({best['verdict']})")
        md.append(f"| {destination} | {route['route_length_m']} | "
                  f"{route['estimated_travel_time_s']} | {route['class']} | {text} |")
    md += ["", "## What this audit does not decide", "",
           "* Whether a rejected candidate is legal on a real road: undetermined.",
           "* Whether two permitted movements could occupy the junction at the same",
           "  time: that is the signal controller's job, not this geometry audit.",
           "",
           "No connector was added, removed or re-routed by this tool."]
    if args.out_md is not None:
        args.out_md.write_text("\n".join(md) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "summary": summary,
                      "routes": {k: v["class"] for k, v in routes.items()}},
                     indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
