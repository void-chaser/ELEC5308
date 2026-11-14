"""Prepare staged overtaking routes without publishing or authorizing execution.

The caller must supply real OvertakingPlanner decisions and trusted completion
feedback. NavigationAdvisor/Bridge retain final route and safety authority.
"""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from .overtaking import OvertakingDecision
from .overtaking_navigation_request import build_overtaking_navigation_request


@dataclass(frozen=True)
class OvertakingRouteProposal:
    stage: str
    route: dict[str, Any]
    from_waypoint_id: str
    to_waypoint_id: str
    goal_waypoint_id: str


class OvertakingRouteCoordinator:
    """Prepare one outbound proposal and, after acknowledgement, one return.

    This class is not an authorization source and must not write navigation
    requests or publish routes directly. Instantiate per overtaking attempt.
    """

    def __init__(self) -> None:
        self._stage = "READY"

    @property
    def stage(self) -> str:
        return self._stage

    def acknowledge_outbound_completed(self) -> None:
        """Called only by trusted navigation completion feedback."""
        if self._stage != "OUTBOUND_PROPOSED":
            raise ValueError("outbound proposal has not been created")
        self._stage = "AWAITING_RETURN"

    def prepare(
        self,
        decision: OvertakingDecision,
        *,
        graph: Mapping[str, Any],
        start_pose: tuple[float, float, float],
        outbound_edge: dict[str, str],
        return_edge: dict[str, str],
        outbound_goal_waypoint_id: str,
        return_goal_waypoint_id: str,
        route_builder: Callable[..., dict[str, Any]] | None = None,
    ) -> OvertakingRouteProposal | None:
        """Validate a one-change A* proposal for the current planner action."""
        if decision.action not in ("REQUEST_OUTBOUND", "REQUEST_RETURN"):
            return None
        outbound = decision.action == "REQUEST_OUTBOUND"
        required_stage = "READY" if outbound else "AWAITING_RETURN"
        if self._stage != required_stage:
            raise ValueError("overtaking route stage is not ready")
        goal = outbound_goal_waypoint_id if outbound else return_goal_waypoint_id
        intent = build_overtaking_navigation_request(
            decision,
            outbound_edge=outbound_edge,
            return_edge=return_edge,
            goal_waypoint_id=goal,
        )
        if intent is None:
            raise ValueError("planner did not authorize a route request")
        if graph.get("lane_change_map", {}).get("valid") is not True:
            raise ValueError("lane-change map is not validated")
        if route_builder is None:
            from examples.webots_demo.controllers.group2_demo.navigation_route_planner import (
                create_required_edge_route,
            )
            route_builder = create_required_edge_route
        route = route_builder(
            graph,
            start_pose,
            intent.from_waypoint_id,
            intent.to_waypoint_id,
            intent.goal_waypoint_id,
        )
        if not isinstance(route, dict) or not isinstance(route.get("edges"), list):
            raise ValueError("route builder returned invalid route")  # noqa: TRY004
        changes = [
            e for e in route["edges"]
            if isinstance(e, dict) and e.get("type") in ("change_left", "change_right")
        ]
        if len(changes) != 1 or (
            changes[0].get("from"), changes[0].get("to")
        ) != (intent.from_waypoint_id, intent.to_waypoint_id):
            raise ValueError("route must contain exactly the requested lane change")
        if route.get("goal_id") != intent.goal_waypoint_id:
            raise ValueError("route goal does not match request")
        self._stage = "OUTBOUND_PROPOSED" if outbound else "RETURN_PROPOSED"
        return OvertakingRouteProposal(
            stage="outbound" if outbound else "return",
            route=route,
            from_waypoint_id=intent.from_waypoint_id,
            to_waypoint_id=intent.to_waypoint_id,
            goal_waypoint_id=intent.goal_waypoint_id,
        )
