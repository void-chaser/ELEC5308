"""Pure geometry checks for one junction connector.

This module is the single home of the vehicle-geometry rules that decide whether
a generated junction connector is executable:

* steering from the connector's real curvature (3 m wheelbase, 0.5 rad limit);
* entry/exit endpoint lateral, longitudinal and heading continuity;
* the whole BmwX5 body swept along the connector, with every sampled corner on
  tarmac (the 23 m junction disc united with the entry and exit lane bands).

It plans geometry only.  It does not drive, select a speed, read a traffic light
or decide that a connector is legally permitted: the lane rule lives in
vision_road_route and the generator's lane filters.

Keeping the checks here lets the route search reject a non-executable connector
*before* it searches (vision_road_route), and lets junction_plan verify the
connector it finally executes.  Both use the same arithmetic.
"""
from __future__ import annotations

import itertools
import math
from typing import Any

try:
    from . import junction_config
except ImportError:  # pragma: no cover - direct-import test path
    import junction_config


def cumulative_stations(points: tuple[tuple[float, float], ...]) -> tuple[float, ...]:
    stations = [0.0]
    for a, b in itertools.pairwise(points):
        stations.append(stations[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return tuple(stations)


def circumradius(a: dict[str, Any], b: dict[str, Any], c: dict[str, Any]) -> float | None:
    """Circumradius of three route nodes, or None for a straight or degenerate triple."""
    v1 = (b["x"] - a["x"], b["y"] - a["y"])
    v2 = (c["x"] - b["x"], c["y"] - b["y"])
    n1 = math.hypot(*v1)
    n2 = math.hypot(*v2)
    ac = math.hypot(c["x"] - a["x"], c["y"] - a["y"])
    cross = abs(v1[0] * v2[1] - v1[1] * v2[0])
    if n1 < 1e-9 or n2 < 1e-9 or cross < 1e-9 or ac < 1e-9:
        return None
    return n1 * n2 * ac / (2.0 * cross)


def min_radius(nodes: list[dict[str, Any]]) -> float | None:
    radii = [circumradius(a, b, c) for a, b, c in zip(nodes, nodes[1:], nodes[2:])]
    radii = [radius for radius in radii if radius is not None and math.isfinite(radius)]
    return min(radii) if radii else None


def wrap_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def interpolate_nodes(points: list[dict[str, Any]],
                      step_m: float) -> list[tuple[float, float, float]]:
    """Densify a node chain to (x, y, heading_rad) samples about step_m apart."""
    sampled: list[tuple[float, float, float]] = []
    for a, b in itertools.pairwise(points):
        length = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        count = max(1, math.ceil(length / step_m))
        for index in range(count):
            fraction = index / count
            sampled.append((
                a["x"] + fraction * (b["x"] - a["x"]),
                a["y"] + fraction * (b["y"] - a["y"]),
                float(b["heading_rad"]),
            ))
    last = points[-1]
    sampled.append((last["x"], last["y"], float(last["heading_rad"])))
    return sampled


def point_to_polyline_distance(point: tuple[float, float],
                               polyline: tuple[tuple[float, float], ...]) -> float:
    best = math.inf
    x, y = point
    for (ax, ay), (bx, by) in itertools.pairwise(polyline):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            distance = math.hypot(x - ax, y - ay)
        else:
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
            distance = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
        best = min(best, distance)
    return best


def lane_world_points(graph: dict[str, Any], lane_id: str) -> tuple[tuple[float, float], ...]:
    lane = graph["lanes"][lane_id]
    return tuple((graph["waypoints"][node]["x"], graph["waypoints"][node]["y"])
                 for node in lane["waypoint_ids"])


def connector_node_chain(graph: dict[str, Any], connector_id: str, entry_lane_id: str,
                         exit_lane_id: str) -> list[dict[str, Any]]:
    """Entry lane end node + the connector's own nodes + exit lane start node.

    The connector nodes are named junction:connector:index, where the trailing
    integer is the traversal order.  The chain is what junction_plan samples and
    what the geometry checks below use.
    """
    nodes = graph["waypoints"]
    entry_end = nodes[graph["lanes"][entry_lane_id]["waypoint_ids"][-1]]
    exit_start = nodes[graph["lanes"][exit_lane_id]["waypoint_ids"][0]]
    prefix = connector_id + ":"
    middles = [node_id for node_id in nodes if node_id.startswith(prefix)]
    middles.sort(key=lambda node_id: int(node_id.rsplit(":", 1)[1]))
    return [entry_end, *[nodes[node_id] for node_id in middles], exit_start]


def lane_band(points: tuple[tuple[float, float], ...], half_width_m: float,
              extend_start_m: float = 0.0, extend_end_m: float = 0.0):
    """Rectangular band around a lane polyline, optionally extended into the junction.

    The extension is the same rule the accepted J3 geometry check used: each lane
    band extends by the junction radius towards the junction interior, because the
    connector's body sweep legitimately leaves the 23 m disc by a few centimetres
    at the lane mouth.
    """
    extended = list(points)
    if extend_start_m > 0.0 and len(points) >= 2:
        (ax, ay), (bx, by) = points[0], points[1]
        heading = math.atan2(by - ay, bx - ax)
        extended.insert(0, (ax - extend_start_m * math.cos(heading),
                            ay - extend_start_m * math.sin(heading)))
    if extend_end_m > 0.0 and len(points) >= 2:
        (ax, ay), (bx, by) = points[-2], points[-1]
        heading = math.atan2(by - ay, bx - ax)
        extended.append((bx + extend_end_m * math.cos(heading),
                         by + extend_end_m * math.sin(heading)))
    polyline = tuple(extended)

    def inside(x: float, y: float) -> bool:
        return point_to_polyline_distance((x, y), polyline) <= half_width_m
    return inside


def body_check(connector_nodes: list[dict[str, Any]], entry_lane_id: str, exit_lane_id: str,
               graph: dict[str, Any], junction_xy: tuple[float, float]) -> dict[str, Any]:
    """Sweep the BmwX5 body along the connector; every sampled corner must be on tarmac.

    Allowed area: the junction disc of the measured 23 m radius, united with the
    entry lane band and the exit lane band (lane half band 1.75 m).  The numbers
    are the ones fixed in scenarios/junction_validation_J3.json geometry_acceptance.
    """
    front = junction_config.GEOMETRY_VEHICLE_FRONT_M
    rear = junction_config.GEOMETRY_VEHICLE_REAR_M
    half = junction_config.GEOMETRY_VEHICLE_WIDTH_M / 2.0
    radius = junction_config.GEOMETRY_JUNCTION_RADIUS_M
    entry_band = lane_band(lane_world_points(graph, entry_lane_id),
                           junction_config.GEOMETRY_LANE_HALF_BAND_M,
                           extend_end_m=junction_config.GEOMETRY_JUNCTION_RADIUS_M)
    exit_band = lane_band(lane_world_points(graph, exit_lane_id),
                          junction_config.GEOMETRY_LANE_HALF_BAND_M,
                          extend_start_m=junction_config.GEOMETRY_JUNCTION_RADIUS_M)
    outside = []
    for px, py, heading in interpolate_nodes(connector_nodes, 0.5):
        c, s = math.cos(heading), math.sin(heading)
        for forward in (front, -rear):
            for side in (half, -half):
                wx = px + c * forward - s * side
                wy = py + s * forward + c * side
                if math.hypot(wx - junction_xy[0], wy - junction_xy[1]) <= radius:
                    continue
                if entry_band(wx, wy) or exit_band(wx, wy):
                    continue
                outside.append((round(wx, 3), round(wy, 3)))
    return {"swept_body_outside_points": len(outside),
            "swept_body_outside_sample": outside[:3],
            "passed": not outside}


def endpoint_check(start_node: dict[str, Any], end_node: dict[str, Any],
                   entry_end: dict[str, Any], exit_start: dict[str, Any],
                   step_m: float) -> dict[str, Any]:
    """Compare the connector's two ends with the declared lane ends, split by meaning."""
    he = float(entry_end["heading_rad"])
    ho = float(exit_start["heading_rad"])
    lat_in = -(start_node["x"] - entry_end["x"]) * math.sin(he) \
        + (start_node["y"] - entry_end["y"]) * math.cos(he)
    along_in = (start_node["x"] - entry_end["x"]) * math.cos(he) \
        + (start_node["y"] - entry_end["y"]) * math.sin(he)
    lat_out = -(end_node["x"] - exit_start["x"]) * math.sin(ho) \
        + (end_node["y"] - exit_start["y"]) * math.cos(ho)
    along_out = (end_node["x"] - exit_start["x"]) * math.cos(ho) \
        + (end_node["y"] - exit_start["y"]) * math.sin(ho)
    head_in = abs(wrap_rad(float(start_node["heading_rad"]) - he))
    head_out = abs(wrap_rad(float(end_node["heading_rad"]) - ho))
    along_tol = float(step_m) + 0.05
    lat_tol = junction_config.GEOMETRY_ENDPOINT_LATERAL_M
    head_tol = math.radians(junction_config.GEOMETRY_ENDPOINT_HEADING_DEG)
    checks = {
        "entry_lateral": abs(lat_in) <= lat_tol,
        "entry_along": 0.0 <= along_in <= along_tol,
        "entry_heading": head_in <= head_tol,
        "exit_lateral": abs(lat_out) <= lat_tol,
        "exit_along": -along_tol <= along_out <= 0.0,
        "exit_heading": head_out <= head_tol,
    }
    return {
        "entry_lateral_m": lat_in,
        "entry_along_m": along_in,
        "entry_heading_deg": math.degrees(head_in),
        "exit_lateral_m": lat_out,
        "exit_along_m": along_out,
        "exit_heading_deg": math.degrees(head_out),
        "passed": all(checks.values()),
        "checks": checks,
    }

def check_chain(graph: dict[str, Any], junction_xy: tuple[float, float],
                entry_lane_id: str, exit_lane_id: str,
                nodes: list[dict[str, Any]]) -> dict[str, Any]:
    """Run the fixed vehicle-geometry checks on an explicit node chain.

    Used for a connector that is already in the graph and for a *candidate*
    connection the audit builds itself, so both are judged by the same numbers.
    """
    if len(nodes) < 3:
        raise ValueError("a connector chain needs at least three nodes")
    entry_end = nodes[0]
    exit_start = nodes[-1]
    radius = min_radius(nodes)
    kappas = []
    for a, b, c in zip(nodes, nodes[1:], nodes[2:]):
        value = circumradius(a, b, c)
        if value is not None:
            kappas.append(1.0 / value)
    kappa = max(kappas) if kappas else 0.0
    steer_needed = math.atan(junction_config.GEOMETRY_WHEELBASE_M * kappa)
    first_step = math.hypot(nodes[1]["x"] - nodes[0]["x"],
                            nodes[1]["y"] - nodes[0]["y"])
    record = {
        "min_radius_m": None if radius is None else round(radius, 4),
        "min_radius_raw_m": radius,
        "steering_needed_rad": round(steer_needed, 6),
        "steering_limit_rad": junction_config.GEOMETRY_MAX_STEERING_RAD,
        "steering_within_limit": steer_needed <= junction_config.GEOMETRY_MAX_STEERING_RAD,
        "endpoints": endpoint_check(nodes[0], nodes[-1], entry_end, exit_start, first_step),
    }
    record.update(body_check(nodes, entry_lane_id, exit_lane_id, graph, junction_xy))
    reasons = []
    if not record["steering_within_limit"]:
        reasons.append("steering_limit")
    if not record["endpoints"]["passed"]:
        reasons.append("endpoint_continuity")
    if not record["passed"]:
        reasons.append("swept_body_off_tarmac")
    record["reasons"] = reasons
    record["passed"] = not reasons
    record["connector_length_m"] = round(
        sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            for a, b in itertools.pairwise(nodes)), 4)
    record["speed_cap_mps"] = junction_config.connector_speed_cap_mps(radius)
    return record


def connector_geometry(graph: dict[str, Any], junction_id: str, entry_lane_id: str,
                       exit_lane_id: str, connector_id: str) -> dict[str, Any]:
    """Run every fixed vehicle-geometry check on one connector already in the graph.

    Returns a record with the minimum radius, the steering the real curvature
    needs, the endpoint continuity and the swept-body result.  passed is true
    only when all three pass; reasons names the failures.
    """
    junction = graph["junctions"].get(junction_id)
    if junction is None:
        raise KeyError(f"junction {junction_id} is absent from the graph")
    nodes = connector_node_chain(graph, connector_id, entry_lane_id, exit_lane_id)
    record = check_chain(graph, (float(junction["x"]), float(junction["y"])),
                         entry_lane_id, exit_lane_id, nodes)
    record.update({
        "connector_id": connector_id,
        "junction_id": junction_id,
        "entry_lane_id": entry_lane_id,
        "exit_lane_id": exit_lane_id,
    })
    return record

