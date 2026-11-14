
"""Conservative, planning-only overtaking route candidate selection.

This module does not modify NavigationAdvisor, issue navigation requests,
change route epochs, or actuate the vehicle. A candidate is NOT authorization
for a lane change; the existing navigation and lane-change gates still apply.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class OvertakingRouteCandidate:
    """A map-validated two-change route, not an executable instruction."""

    outbound_edge: dict[str, str]
    return_edge: dict[str, str]
    goal_waypoint_id: str
    route: dict[str, Any]

    @property
    def required_lane_change_edges(self) -> tuple[dict[str, str], dict[str, str]]:
        return self.outbound_edge, self.return_edge


def build_overtaking_route_candidate(
    graph: Mapping[str, Any],
    start_pose: tuple[float, float, float],
    outbound_edge: Mapping[str, str],
    return_edge: Mapping[str, str],
    goal_waypoint_id: str,
    *,
    route_builder: Callable[..., dict[str, Any]] | None = None,
) -> OvertakingRouteCandidate:
    """Build a candidate via the project's existing map-authorized A* helper.

    The caller selects map edge IDs; this function does not infer traffic gaps,
    passing clearance, legality from camera images, or completion feedback.
    Invalid edges and disconnected routes fail closed with ValueError.
    """
    if graph.get("lane_change_map", {}).get("valid") is not True:
        raise ValueError("lane-change map is not validated")
    if not isinstance(goal_waypoint_id, str) or not goal_waypoint_id:
        raise ValueError("goal_waypoint_id must be nonempty")

    def normalize(edge: Mapping[str, str]) -> dict[str, str]:
        if not isinstance(edge, Mapping) or set(edge) != {"from_waypoint_id", "to_waypoint_id"}:
            raise ValueError("each required edge needs exactly two waypoint IDs")
        result = dict(edge)
        if any(not isinstance(v, str) or not v for v in result.values()):
            raise ValueError("waypoint IDs must be nonempty strings")
        return result

    outbound = normalize(outbound_edge)
    returning = normalize(return_edge)
    if outbound == returning:
        raise ValueError("outbound and return edges must be distinct")

    # This import is deliberately delayed: tests can supply a pure route_builder
    # without loading the Webots demonstration or its map files.
    if route_builder is None:
        try:
            from .navigation_route_planner import create_required_edges_route
        except ImportError:
            from navigation_route_planner import create_required_edges_route
        route_builder = create_required_edges_route

    required = [outbound, returning]
    route = route_builder(graph, start_pose, required, goal_waypoint_id)
    if not isinstance(route, dict):
        raise ValueError("route builder did not return a route dictionary")  # noqa: TRY004

    # The existing builder validates map permission, lane/direction, A* route
    # connectivity and edge order. Double-check the actual returned sequence.
    edges = route.get("edges")
    if not isinstance(edges, list):
        raise ValueError("route builder returned no edge list")  # noqa: TRY004

    changes = [edge for edge in edges if edge.get("type") in ("change_left", "change_right")]
    expected = [(edge["from_waypoint_id"], edge["to_waypoint_id"]) for edge in required]
    actual = [(edge.get("from"), edge.get("to")) for edge in changes]
    if actual != expected:
        raise ValueError("route does not contain exactly the two requested changes")

    waypoints = graph.get("waypoints", {})
    try:
        outbound_source = waypoints[outbound["from_waypoint_id"]]
        outbound_target = waypoints[outbound["to_waypoint_id"]]
        return_source = waypoints[returning["from_waypoint_id"]]
        return_target = waypoints[returning["to_waypoint_id"]]
    except (KeyError, TypeError) as exc:
        raise ValueError("required edge waypoint is absent") from exc

    source_lane = outbound_source.get("lane_id")
    passing_lane = outbound_target.get("lane_id")
    if (
        not source_lane
        or not passing_lane
        or source_lane == passing_lane
        or return_source.get("lane_id") != passing_lane
        or return_target.get("lane_id") != source_lane
    ):
        raise ValueError("edges must leave and return to the original lane")

    if outbound_source.get("road_id") != return_target.get("road_id") or outbound_source.get(
        "direction"
    ) != return_target.get("direction"):
        raise ValueError("return edge must reach the original road and direction")

    return OvertakingRouteCandidate(outbound, returning, goal_waypoint_id, route)
