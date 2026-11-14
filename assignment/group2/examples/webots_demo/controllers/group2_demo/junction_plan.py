"""Executable junction plan built from the real city graph.

This module turns one frozen RouteSpec into an explicit, auditable plan:

* it searches with the accepted no-lane-change policy (change edges and unaccepted connectors
  removed BEFORE the search, the returned route re-checked afterwards);
* it verifies that the connector chain on the returned route is exactly the declared chain, so
  a junction cannot silently choose a different exit for the same destination;
* it derives, per connector, the connector identity, the entry and exit lanes, the entry/exit
  route stations, the real connector polyline, its minimum radius and the resulting speed cap;
* it runs the fixed vehicle-geometry checks (steering from curvature, endpoint alignment, swept
  body inside the junction disc and the entry/exit lane bands).

It plans geometry only. It does not drive, select a control command or reference traffic lights,
obstacles or lane changes.
"""
from __future__ import annotations

import itertools
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

try:
    from . import connector_geometry, junction_config, vision_road_route
except ImportError:  # pragma: no cover - direct-import test path
    import connector_geometry
    import junction_config
    import vision_road_route

GRAPH_RELATIVE_PATH = "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
REPO_ROOT = Path(__file__).resolve().parents[4]
CHANGE_TYPES = frozenset({"change_left", "change_right"})
CONNECTOR_TYPES = frozenset({"straight", "left", "right"})


class JunctionPlanError(ValueError):
    """Raised when a route or its connector chain cannot be executed as declared."""

    def __init__(self, message: str, connector_id: str | None = None) -> None:
        super().__init__(message)
        self.connector_id = connector_id


@dataclass(frozen=True)
class JunctionSegment:
    """One locked junction crossing, with everything the phase machine and log need."""

    junction_id: str
    connector_id: str
    action: str
    entry_lane_id: str
    exit_lane_id: str
    entry_station_m: float
    exit_station_m: float
    connector_world: tuple[tuple[float, float], ...]
    connector_length_m: float
    min_radius_m: float | None
    entry_heading_rad: float
    exit_heading_rad: float
    speed_cap_mps: float
    geometry: dict[str, Any]
    route_epoch: int
    conditions: dict[str, Any] | None = None

    def as_record(self) -> dict[str, Any]:
        return {
            "junction_id": self.junction_id,
            "connector_id": self.connector_id,
            "action": self.action,
            "entry_lane_id": self.entry_lane_id,
            "exit_lane_id": self.exit_lane_id,
            "entry_station_m": self.entry_station_m,
            "exit_station_m": self.exit_station_m,
            "connector_length_m": self.connector_length_m,
            "min_radius_m": self.min_radius_m,
            "speed_cap_mps": self.speed_cap_mps,
            "geometry": self.geometry,
            "route_epoch": self.route_epoch,
            "conditions": self.conditions,
        }


@dataclass(frozen=True)
class JunctionPlan:
    """A route and its ordered junction segments, fixed for one route epoch."""

    route_id: str
    route_epoch: int
    start_lane_id: str
    start_waypoint_id: str
    goal_waypoint_id: str
    goal_lane_id: str
    goal_station_m: float
    route_world: tuple[tuple[float, float], ...]
    route_stations_m: tuple[float, ...]
    segments: tuple[JunctionSegment, ...]
    graph_source: str
    graph_sha256: str

    def as_record(self) -> dict[str, Any]:
        return {
            "route_id": self.route_id,
            "route_epoch": self.route_epoch,
            "start_lane_id": self.start_lane_id,
            "start_waypoint_id": self.start_waypoint_id,
            "goal_waypoint_id": self.goal_waypoint_id,
            "goal_lane_id": self.goal_lane_id,
            "goal_station_m": self.goal_station_m,
            "route_length_m": self.route_stations_m[-1] if self.route_stations_m else 0.0,
            "segments": [segment.as_record() for segment in self.segments],
            "graph_source": self.graph_source,
            "graph_sha256": self.graph_sha256,
        }


def load_graph(path: str | Path | None = None, *,
               exit_selection: bool = False) -> tuple[dict[str, Any], str, str]:
    """Load the city navigation graph and return (graph, relative path, sha256).

    With exit_selection=True the generated versioned exit-selection
    configuration is applied to the untouched base graph.  The returned
    sha256 is then the derived-graph digest, not the base file digest; the
    source string names both inputs.  The default is the accepted base graph,
    so every existing evidence record keeps its original identity.
    """
    import hashlib

    graph_path = Path(path) if path is not None else REPO_ROOT / GRAPH_RELATIVE_PATH
    raw = graph_path.read_bytes()
    graph = json.loads(raw.decode("utf-8"))
    try:
        relative = str(graph_path.resolve().relative_to(REPO_ROOT)).replace("\\", "/")
    except ValueError:
        relative = str(graph_path)
    base_sha = hashlib.sha256(raw).hexdigest()
    if not exit_selection:
        return graph, relative, base_sha
    try:
        from . import junction_exit_graph
    except ImportError:  # pragma: no cover - direct-import test path
        import junction_exit_graph
    graph, meta = junction_exit_graph.load_selected_graph(graph, base_sha)
    selected_source = f"{relative} + {junction_exit_graph.CONFIG_RELATIVE}"
    return graph, selected_source, meta["derived_graph_sha256"]


def _cumulative_stations(points: tuple[tuple[float, float], ...]) -> tuple[float, ...]:
    return connector_geometry.cumulative_stations(points)


def lane_world_points(graph: dict[str, Any], lane_id: str) -> tuple[tuple[float, float], ...]:
    return connector_geometry.lane_world_points(graph, lane_id)


def merge_path_points(graph: dict[str, Any], connector_id: str
                      ) -> tuple[tuple[float, float], ...]:
    """Continuous sibling path: its approach lane plus the through connector.

    A merge conflict is measured against the path the sibling vehicle actually
    follows, not against the lane centreline that ends at the stop line.  The
    lane covers the approach; the connector covers the junction.  Concatenating
    them gives one polyline through the merge point.
    """
    entry_lane = exit_lane = None
    for edge in graph["edges"]:
        if edge.get("connector_id") == connector_id or \
                vision_road_route.connector_id_of(edge) == connector_id:
            entry_lane = edge.get("from_lane_id")
            exit_lane = edge.get("to_lane_id")
            break
    if entry_lane is None or exit_lane is None:
        return ()
    lane = lane_world_points(graph, entry_lane)
    chain = connector_geometry.connector_node_chain(
        graph, connector_id, entry_lane, exit_lane)
    points: list[tuple[float, float]] = list(lane)
    for node in chain[1:]:
        point = (float(node["x"]), float(node["y"]))
        if points and math.hypot(point[0] - points[-1][0],
                                 point[1] - points[-1][1]) < 1e-6:
            continue
        points.append(point)
    return tuple(points)





def project_onto_route(plan: JunctionPlan, x: float, y: float) -> dict[str, Any]:
    """Project a world position onto the plan polyline.

    Returns the route station, the signed lateral offset (+ left of travel), the distance to the
    polyline and the route segment direction. A position behind the start or beyond the goal is
    clamped in station but reported separately with was_clamped.
    """
    points = plan.route_world
    best: tuple[float, float, float, float] | None = None
    for index, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(points)):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = ((x - ax) * dx + (y - ay) * dy) / length_sq
        t_clamped = max(0.0, min(1.0, t))
        px, py = ax + t_clamped * dx, ay + t_clamped * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            station = plan.route_stations_m[index] + t_clamped * math.sqrt(length_sq)
            lateral = (dx * (y - py) - dy * (x - px)) / math.sqrt(length_sq)
            best = (distance, station, lateral, math.atan2(dy, dx))
    if best is None:
        raise JunctionPlanError("route polyline has no usable segment")
    station = best[1]
    return {
        "station_m": station,
        "lateral_m": best[2],
        "distance_m": best[0],
        "heading_rad": best[3],
        "clamped_to_route": best[0] > 12.0,
        "at_goal": station >= plan.goal_station_m - 1e-6,
    }



def _expected_connector_edge(graph: dict[str, Any], segment: tuple[str, str, str, str, str]
                             ) -> dict[str, Any] | None:
    junction, connector_id, action, entry, exit_lane = segment
    for edge in graph["edges"]:
        if (edge.get("junction_id") == junction
                and edge.get("type") == action
                and edge.get("from_lane_id") == entry
                and edge.get("to_lane_id") == exit_lane
                and vision_road_route.connector_id_of(edge) == connector_id):
            return edge
    return None


def build_plan(graph: dict[str, Any], spec: junction_config.RouteSpec, *, route_epoch: int,
               allowlist: list[dict[str, Any]] | None = None,
               graph_source: str = GRAPH_RELATIVE_PATH,
               graph_sha256: str = "",
               connector_filter: Any = None,
               banned_connectors: list[str] | tuple[str, ...] = (),
               cost_model: Any = None,
               lane_preference: bool = False) -> JunctionPlan:
    """Build and verify the plan for one frozen route.

    Refuses (JunctionPlanError) when any of these fails:
    - the declared start lane is not where the route starts (no adjacent-lane snapping);
    - the search returns a change edge or an unaccepted connector;
    - the returned connector chain is not exactly the declared chain (junction, id, action,
      entry lane, exit lane);
    - the connector endpoints, curvature/steering or swept body fail the fixed checks;
    - the goal is not on the declared goal lane.
    """
    if isinstance(route_epoch, bool) or not isinstance(route_epoch, int) or route_epoch < 1:
        raise JunctionPlanError("route_epoch must be an integer >= 1")
    nodes = graph["waypoints"]
    lanes = graph["lanes"]
    if spec.start_waypoint_id not in nodes or nodes[spec.start_waypoint_id]["lane_id"] != spec.start_lane_id:
        raise JunctionPlanError("declared start waypoint is not on the declared start lane")
    if spec.goal_waypoint_id not in nodes or nodes[spec.goal_waypoint_id]["lane_id"] != spec.goal_lane_id:
        raise JunctionPlanError("declared goal waypoint is not on the declared goal lane")

    start = nodes[spec.start_waypoint_id]
    route = vision_road_route.create_vision_road_route(
        graph,
        (start["x"], start["y"], start["heading_rad"]),
        spec.goal_waypoint_id,
        allowlist or [],
        connector_filter=connector_filter,
        banned_connectors=banned_connectors,
        cost_model=cost_model,
        lane_preference=lane_preference,
    )
    if route["start_id"] != spec.start_waypoint_id:
        raise JunctionPlanError(
            f"route started at {route['start_id']}, not the declared {spec.start_waypoint_id}")
    if route["route_uses_lane_change_edge"]:
        raise JunctionPlanError("route uses a lane-change edge")
    if any(edge.get("type") in CHANGE_TYPES for edge in route["edges"]):
        raise JunctionPlanError("route contains a change edge")

    route_points = tuple((float(item["x"]), float(item["y"])) for item in route["waypoints"])
    route_ids = [item["id"] for item in route["waypoints"]]
    stations = _cumulative_stations(route_points)

    # Connector runs on the returned route, in traversal order.
    runs: list[dict[str, Any]] = []
    for edge in route["edges"]:
        if edge.get("type") not in CONNECTOR_TYPES:
            continue
        connector_id = vision_road_route.connector_id_of(edge)
        record = vision_road_route.connector_applicability(graph, edge, allowlist or [])
        if not record["accepted"]:
            raise JunctionPlanError(
                f"route uses an unaccepted connector: {record['reason']}")
        if runs and runs[-1]["connector_id"] == connector_id and connector_id is not None:
            runs[-1]["edges"] += 1
            continue
        runs.append({
            "connector_id": connector_id,
            "junction_id": edge.get("junction_id"),
            "action": edge.get("type"),
            "entry_lane_id": edge.get("from_lane_id"),
            "exit_lane_id": edge.get("to_lane_id"),
            "edges": 1,
        })

    declared = list(spec.expected_connectors)
    if len(runs) != len(declared):
        raise JunctionPlanError(
            f"route crosses {len(runs)} connectors, expected {len(declared)}")
    for index, (run, expected) in enumerate(zip(runs, declared)):
        actual = (run["junction_id"], run["connector_id"], run["action"],
                  run["entry_lane_id"], run["exit_lane_id"])
        if actual != tuple(expected):
            raise JunctionPlanError(
                f"connector {index} is {actual}, expected {tuple(expected)}")

    segments: list[JunctionSegment] = []
    for run, expected in zip(runs, declared):
        junction_id, connector_id, action, entry_lane_id, exit_lane_id = expected
        entry_waypoints = lanes[entry_lane_id]["waypoint_ids"]
        exit_waypoints = lanes[exit_lane_id]["waypoint_ids"]
        entry_end = nodes[entry_waypoints[-1]]
        exit_start = nodes[exit_waypoints[0]]
        if entry_waypoints[-1] not in route_ids or exit_waypoints[0] not in route_ids:
            raise JunctionPlanError("connector endpoints are not on the returned route")
        entry_index = route_ids.index(entry_waypoints[-1])
        exit_index = route_ids.index(exit_waypoints[0])
        if exit_index <= entry_index:
            raise JunctionPlanError("connector exit precedes its entry on the route")
        connector_nodes = [entry_end]
        for node_id in route_ids[entry_index + 1:exit_index]:
            node = nodes[node_id]
            if node.get("junction_id") != junction_id:
                raise JunctionPlanError(
                    f"node {node_id} between the connector endpoints is not in {junction_id}")
            connector_nodes.append(node)
        connector_nodes.append(exit_start)

        edge = _expected_connector_edge(graph, expected)
        if edge is None:
            raise JunctionPlanError("declared connector edge is absent from the graph")
        junction = graph["junctions"].get(junction_id)
        if junction is None:
            raise JunctionPlanError(f"junction {junction_id} is absent from the graph")

        geometry = connector_geometry.connector_geometry(
            graph, junction_id, entry_lane_id, exit_lane_id, connector_id)
        if not geometry["passed"]:
            raise JunctionPlanError(
                f"connector {connector_id} fails the fixed geometry checks: "
                f"steering={geometry['steering_within_limit']} "
                f"endpoints={geometry['endpoints']['passed']} "
                f"body={geometry['swept_body_outside_points'] == 0}",
                connector_id=connector_id)
        radius = geometry["min_radius_raw_m"]

        connector_world = tuple((float(node["x"]), float(node["y"])) for node in connector_nodes)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in itertools.pairwise(connector_world))
        registry = (graph.get("junction_connections") or {}).get("connectors") or {}
        conditions = (registry.get(connector_id) or {}).get("conditions")
        segments.append(JunctionSegment(
            junction_id=junction_id,
            connector_id=connector_id,
            action=action,
            entry_lane_id=entry_lane_id,
            exit_lane_id=exit_lane_id,
            entry_station_m=stations[entry_index],
            exit_station_m=stations[exit_index],
            connector_world=connector_world,
            connector_length_m=length,
            min_radius_m=radius,
            entry_heading_rad=float(entry_end["heading_rad"]),
            exit_heading_rad=float(exit_start["heading_rad"]),
            speed_cap_mps=junction_config.connector_speed_cap_mps(radius),
            geometry=geometry,
            route_epoch=route_epoch,
            conditions=conditions,
        ))

    return JunctionPlan(
        route_id=spec.route_id,
        route_epoch=route_epoch,
        start_lane_id=spec.start_lane_id,
        start_waypoint_id=spec.start_waypoint_id,
        goal_waypoint_id=spec.goal_waypoint_id,
        goal_lane_id=spec.goal_lane_id,
        goal_station_m=stations[-1],
        route_world=route_points,
        route_stations_m=stations,
        segments=tuple(segments),
        graph_source=graph_source,
        graph_sha256=graph_sha256,
    )
