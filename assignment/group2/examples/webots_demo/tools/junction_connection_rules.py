"""Shared rules for junction exit-lane selection (Issue #49, next stage).

This module is the single home of the *generation* rules for the straight
exit-lane connectors that let a vehicle choose, inside a junction, an exit lane
that the next junction needs.  It is imported by:

* the connection auditor (offline evidence), and
* the connector generator (which writes the runtime configuration).

The router and the plan builder do not re-derive a candidate: they consume the
generated connector identity, geometry and conditions, and re-run the fixed
vehicle-geometry checks on the stored geometry.  Keeping generation here means
the auditor and the generator cannot drift into two different definitions of a
candidate, a conflict or a merge.

Rule in one paragraph.  Ordinary-road lane changes stay forbidden.  At a
junction, the maneuver still restricts the entry lane (rightmost for a right
turn, leftmost for a left turn, any lane for straight).  A straight movement
may additionally choose an exit lane that is a *turn-ready* lane (the leftmost
or rightmost lane of the exit direction), because only those lanes can satisfy
a later turn entry restriction.  The candidate must pass the fixed
curvature/endpoint/swept-body checks.  It must not cross the centreline of a
sibling approach lane whose own through movement leaves through a different
exit -- that would cut across a lane that already owns the space.  Any pair of
paths that share an exit is a merge, not a free lane: such a connector carries
a mandatory yield condition and may only be released with that condition.

The module plans geometry only.  It does not drive, select a speed, read a
traffic light or decide that a connector is legal in the real world.
"""
from __future__ import annotations

import itertools
import math
import sys
from pathlib import Path
from typing import Any

_TOOLS = Path(__file__).resolve().parent
_CONTROLLER = _TOOLS.parent / "controllers" / "group2_demo"
for _path in (_TOOLS, _CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import connector_geometry
import junction_config

try:
    from generate_webots_waypoints import cubic_curve
except ImportError:  # pragma: no cover - direct test path
    cubic_curve = None

RULE_VERSION = "junction_exit_select_v2"
GENERATOR_VERSION = "1.0.0"
STRAIGHT_LIMIT_RAD = math.radians(35.0)
U_TURN_LIMIT_RAD = math.radians(150.0)
LANE_WIDTH_M = 3.5
#: A pair of paths that share an exit necessarily touches at the lane mouth.
#: Distance is only an indicator; the relation decides.  This value is used to
#: require a yield condition when two same-approach paths converge early.
MERGE_YIELD_DISTANCE_M = 4.0
#: Body-clearance rule for a same-approach pair that does not share an exit.
BODY_CLEARANCE_M = junction_config.GEOMETRY_VEHICLE_WIDTH_M + 0.15


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def lane_count(graph: dict[str, Any], lane: dict[str, Any]) -> int:
    road = graph["roads"][lane["road_id"]]
    if lane["direction"] == "F":
        return int(road["number_of_forward_lanes"])
    return int(road["number_of_lanes"]) - int(road["number_of_forward_lanes"])


def permitted_maneuvers(lane_index: int, count: int) -> list[str]:
    """The painted-arrow movements available from one lane."""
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
    """The base generator relative-lane mapping for a straight movement."""
    expected = (src_index + 0.5) * dst_count / max(1, src_count) - 0.5
    return max(0, min(dst_count - 1, round(expected)))


def is_turn_ready_exit(exit_index: int, exit_count: int) -> bool:
    """Only an extreme lane can satisfy a later left/right entry restriction."""
    return exit_index in (0, exit_count - 1)


def node_id(graph: dict[str, Any], lane_id: str, last: bool) -> str:
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    return ids[-1] if last else ids[0]


def cubic_nodes(start, end, heading_start, heading_end, spacing: float = 2.0):
    """Densify the same cubic the base waypoint generator uses."""
    if cubic_curve is None:  # pragma: no cover - import guard
        raise RuntimeError("the waypoint generator is not importable")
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
    return -dx * math.sin(heading) + dy * math.cos(heading)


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


def lane_extension(graph: dict[str, Any], lane_id: str, length_m: float = 60.0):
    ids = graph["lanes"][lane_id]["waypoint_ids"]
    last = graph["waypoints"][ids[-1]]
    heading = float(last["heading_rad"])
    return [(float(last["x"]), float(last["y"])),
            (float(last["x"]) + length_m * math.cos(heading),
             float(last["y"]) + length_m * math.sin(heading))]


def adjacent_lane_crossings(graph: dict[str, Any], entry_lane_id: str,
                            maneuver: str, chain) -> list[dict[str, Any]]:
    """Sibling approach lanes whose centreline the candidate crosses early."""
    if maneuver != "straight":
        return []
    entry = graph["lanes"][entry_lane_id]
    points = [(node["x"], node["y"]) for node in chain]
    exit_point = points[-1]
    hits = []
    for lane_id, lane in graph["lanes"].items():
        if lane["road_id"] != entry["road_id"] or lane["direction"] != entry["direction"]:
            continue
        if lane_id == entry_lane_id:
            continue
        extension = lane_extension(graph, lane_id)
        for point in crossing_points(points, extension):
            distance_to_exit = math.hypot(point[0] - exit_point[0],
                                          point[1] - exit_point[1])
            if distance_to_exit > 2.0:
                hits.append({
                    "lane": lane_id,
                    "at": [round(point[0], 2), round(point[1], 2)],
                    "from_exit_m": round(distance_to_exit, 2),
                })
    return hits


def present_records(graph: dict[str, Any]) -> list[dict[str, Any]]:
    """Every connector in the base graph, with entry/exit identity and points."""
    lanes = graph["lanes"]
    present = {}
    for edge in graph["edges"]:
        kind = edge.get("type")
        if kind not in ("straight", "left", "right"):
            continue
        junction = edge.get("junction_id")
        entry = edge.get("from_lane_id")
        exit_lane = edge.get("to_lane_id")
        if not junction or not entry or not exit_lane:
            continue
        identity = _connector_id(edge)
        if identity is None:
            continue
        present[(junction, entry, exit_lane, kind)] = identity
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
        })
    return records


def _connector_id(edge: dict[str, Any]) -> str | None:
    junction = edge.get("junction_id")
    for node in (edge.get("from"), edge.get("to")):
        if not isinstance(node, str):
            continue
        parts = node.split(":")
        if len(parts) >= 3 and len(parts[1]) >= 2 and parts[1][0] in "CX" \
                and parts[1][1:].isdigit():
            if junction is not None and parts[0] != junction:
                return None
            return parts[0] + ":" + parts[1]
    return None


def _away_from_endpoints(point, a, b) -> bool:
    for polyline in (a, b):
        if math.hypot(point[0] - polyline[0][0], point[1] - polyline[0][1]) < 1.0:
            return False
        if math.hypot(point[0] - polyline[-1][0], point[1] - polyline[-1][1]) < 1.0:
            return False
    return True


def _trim_tail(points, keep_m: float = 8.0):
    trimmed = list(points)
    total = 0.0
    while len(trimmed) > 2 and total < keep_m:
        total += math.hypot(trimmed[-1][0] - trimmed[-2][0],
                            trimmed[-1][1] - trimmed[-2][1])
        trimmed.pop()
    return trimmed


def relation(candidate: dict[str, Any], other: dict[str, Any]) -> dict[str, Any]:
    """Classify the geometric relation between two connector paths.

    The same function is applied to two present connectors and to a
    candidate/present pair, so the audit and the generator cannot explain the
    same pair differently.
    """
    shared_entry = candidate["entry_lane"] == other["entry_lane"]
    shared_exit = candidate["exit_lane"] == other["exit_lane"]
    same_approach = (candidate["entry_road"] == other["entry_road"]
                     and candidate["entry_direction"] == other["entry_direction"])
    crossings = crossing_points(candidate["points"], other["points"])
    meaningful = [point for point in crossings
                  if _away_from_endpoints(point, candidate["points"], other["points"])]
    distance = min_centerline_distance(
        _trim_tail(candidate["points"]), _trim_tail(other["points"]))
    crossed_lanes = {hit["lane"] for hit in candidate.get("adjacent_crossings", [])}
    if shared_entry:
        severity = "mutually_exclusive"
    elif (same_approach
          and ((other["entry_lane"] in crossed_lanes
                and other["maneuver"] == "straight")
               or meaningful)):
        severity = "conflict"
    elif meaningful and not shared_exit:
        severity = "controlled_crossing"
    elif shared_exit:
        severity = "merge"
    elif same_approach and distance < BODY_CLEARANCE_M:
        severity = "conflict"
    else:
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


def enumerate_candidates(graph: dict[str, Any],
                         present_keys: set[tuple[str, str, str, str]] | None = None
                         ) -> list[dict[str, Any]]:
    """Every absent entry/exit pair the painted-arrow rules permit."""
    lanes = graph["lanes"]
    points = graph["waypoints"]
    present_keys = present_keys or set()
    candidates = []
    for junction in sorted(graph["junctions"]):
        incoming = [(lane_id, lane) for lane_id, lane in lanes.items()
                    if lane["to_junction"] == junction]
        outgoing = [(lane_id, lane) for lane_id, lane in lanes.items()
                    if lane["from_junction"] == junction]
        for entry_id, entry in incoming:
            count = lane_count(graph, entry)
            permitted = permitted_maneuvers(int(entry["lane_index"]), count)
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
                    "entry_count": count,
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


def classify_candidate(graph: dict[str, Any], candidate: dict[str, Any],
                       present: list[dict[str, Any]],
                       allowed_middle_exits: set[tuple[str, str, str]] | None = None
                       ) -> dict[str, Any]:
    """Apply the v2 generation rule and return one auditable decision record."""
    junction = graph["junctions"][candidate["junction"]]
    chain = cubic_nodes(
        (candidate["entry_x"], candidate["entry_y"], 0.0),
        (candidate["exit_x"], candidate["exit_y"], 0.0),
        candidate["entry_heading_rad"], candidate["exit_heading_rad"])
    full_chain = [graph["waypoints"][candidate["entry_node"]],
                  *chain[1:-1],
                  graph["waypoints"][candidate["exit_node"]]]
    geometry = connector_geometry.check_chain(
        graph, (float(junction["x"]), float(junction["y"])),
        candidate["entry_lane"], candidate["exit_lane"], full_chain)
    candidate = dict(candidate)
    candidate["points"] = [(node["x"], node["y"]) for node in full_chain]
    candidate["adjacent_crossings"] = adjacent_lane_crossings(
        graph, candidate["entry_lane"], candidate["maneuver"], full_chain)
    candidate["geometry"] = geometry

    reasons: list[str] = []
    if candidate["maneuver"] not in ("straight", "left"):
        reasons.append("not_v2_scope:maneuver_" + str(candidate["maneuver"]))
    if not geometry["passed"]:
        reasons.extend("geometry:" + reason for reason in geometry["reasons"])
    allowed_middle = allowed_middle_exits or set()
    key = (candidate["junction"], candidate["entry_lane"], candidate["exit_lane"])
    if (not is_turn_ready_exit(candidate["exit_index"], candidate["exit_count"])
            and key not in allowed_middle):
        reasons.append("exit_not_turn_ready")

    # A crossed sibling lane is only acceptable when that lane own through
    # movement leaves through the same exit lane (a merge, not a cut-across).
    straight_exit: dict[str, str] = {}
    for record in present:
        if record["junction"] == candidate["junction"] and record["maneuver"] == "straight":
            straight_exit[record["entry_lane"]] = record["exit_lane"]
    crossed = {hit["lane"] for hit in candidate["adjacent_crossings"]}
    for lane in sorted(crossed):
        if straight_exit.get(lane) != candidate["exit_lane"]:
            reasons.append("crosses_owned_lane:" + lane)

    merge_with: list[dict[str, Any]] = []
    conflicts: list[dict[str, Any]] = []
    for other in present:
        if other["junction"] != candidate["junction"]:
            continue
        value = relation(candidate, other)
        if value["severity"] == "conflict":
            if (value["with_entry_lane"] in crossed
                    and value["with_exit_lane"] == candidate["exit_lane"]):
                merge_with.append(value)
            else:
                conflicts.append(value)
                reasons.append("conflict_with:" + value["with_connector"])
        elif value["severity"] == "merge":
            merge_with.append(value)

    reasons = list(dict.fromkeys(reasons))
    same_approach_merge = [item for item in merge_with if item["same_approach"]]
    cross_approach_merge = [item for item in merge_with if not item["same_approach"]]
    conditions: dict[str, Any] = {"merge_yield": False}
    if merge_with:
        conditions = {
            # Only a same-approach merge (or a crossed sibling lane) can occur
            # in the same signal phase.  A different approach sharing the exit
            # is signal-separated and is recorded, not yielded to.
            "merge_yield": bool(same_approach_merge or crossed),
            "shared_exit_connectors": sorted({item["with_connector"] for item in merge_with}),
            "shared_exit_entry_lanes": sorted({item["with_entry_lane"] for item in merge_with}),
            "same_approach_merge_connectors": sorted(
                {item["with_connector"] for item in same_approach_merge}),
            "same_approach_merge_entry_lanes": sorted(
                {item["with_entry_lane"] for item in same_approach_merge}),
            "signal_separated_merge_connectors": sorted(
                {item["with_connector"] for item in cross_approach_merge}),
            "crossed_lanes": sorted(crossed),
            "merge_zone_distance_m": round(
                min(item["min_centerline_distance_m"] for item in same_approach_merge), 3)
            if same_approach_merge else None,
            "yield_connectors": sorted({
                item["with_connector"] for item in same_approach_merge}),
        }
        if (candidate["maneuver"] == "left"
                and candidate["exit_index"] != candidate["exit_count"] - 1):
            # A left turn into a non-leftmost exit lane is an exit-selection
            # decision, not a lane change after the junction.  It shares the
            # chosen exit with every connector that already ends there.  Only
            # the connectors on the same road axis share this approach's signal
            # phase; the cross-axis ones are signal-separated and are recorded,
            # not yielded to.  This is the same principle as the straight rule.
            def axis(road_id: str) -> str:
                parts = road_id.split("_")
                return parts[1] if len(parts) > 1 else road_id

            same_axis = [
                item for item in merge_with
                if axis(str(item["with_entry_lane"]).split(":")[0])
                == axis(candidate["entry_road"])]
            conditions["merge_yield"] = bool(same_axis)
            conditions["yield_connectors"] = sorted(
                {item["with_connector"] for item in same_axis})
            conditions["same_axis_merge_connectors"] = sorted(
                {item["with_connector"] for item in same_axis})
            conditions["signal_separated_merge_connectors"] = sorted(
                {item["with_connector"] for item in cross_approach_merge
                 if item not in same_axis})
            conditions["left_exit_selection"] = True
    return {
        "status": "statically_accepted" if not reasons else "rejected",
        "reasons": reasons,
        "candidate": candidate,
        "geometry": {
            "passed": geometry["passed"],
            "reasons": list(geometry["reasons"]),
            "min_radius_m": geometry["min_radius_m"],
            "steering_needed_rad": geometry["steering_needed_rad"],
            "steering_within_limit": geometry["steering_within_limit"],
            "endpoint_continuity": geometry["endpoints"]["passed"],
            "swept_body_off_tarmac_points": geometry["swept_body_outside_points"],
            "connector_length_m": geometry["connector_length_m"],
            "speed_cap_mps": geometry["speed_cap_mps"],
        },
        "conditions": conditions,
        "relations": [relation(candidate, other) for other in present
                      if other["junction"] == candidate["junction"]],
    }
