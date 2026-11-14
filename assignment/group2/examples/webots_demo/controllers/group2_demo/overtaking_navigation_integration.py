
"""Trusted, in-process handoff for staged overtaking route proposals.

No file/Robot Window command may create this handoff. The producer is expected
to run OvertakingPlanner + OvertakingRouteCoordinator and verify real feedback.
This is an integration seam, not a perception source or an actuator.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class OvertakingNavigationHandoff:
    stage: str
    route: dict[str, Any]


def validate_overtaking_handoff(
    handoff: OvertakingNavigationHandoff,
    *,
    graph: Mapping[str, Any],
) -> dict[str, Any]:
    """Validate a staged route's identity and map edge before Advisor accepts it."""
    if not isinstance(handoff, OvertakingNavigationHandoff):
        raise ValueError("trusted overtaking handoff required")  # noqa: TRY004

    if handoff.stage not in ("outbound", "return"):
        raise ValueError("unknown overtaking stage")

    if graph.get("lane_change_map", {}).get("valid") is not True:
        raise ValueError("lane-change map is not validated")

    route = handoff.route
    if not isinstance(route, dict) or not isinstance(route.get("edges"), list):
        raise ValueError("invalid overtaking route")  # noqa: TRY004

    # Test-only route builders are diagnostic helpers, not production authority.
    # Never allow a caller to turn such a route into an executing handoff.
    mode = route.get("request_mode", "")
    if (
        not isinstance(mode, str)
        or mode.startswith(("issue22_test", "test_"))
        or route.get("warning")
    ):
        raise ValueError("test-only route cannot be submitted for execution")

    edges = route["edges"]
    changes = [
        edge
        for edge in edges
        if isinstance(edge, dict)
        and edge.get("type") in ("change_left", "change_right")
    ]

    if len(changes) != 1:
        raise ValueError("each overtaking stage requires exactly one change edge")

    edge = changes[0]
    if not isinstance(edge.get("from"), str) or not isinstance(edge.get("to"), str):
        raise ValueError("lane-change waypoint IDs missing")  # noqa: TRY004

    if not isinstance(route.get("goal_id"), str) or not route["goal_id"]:
        raise ValueError("overtaking route goal missing")

    # Require exact edge identity in the map, not only a matching pair of IDs.
    if not any(
        isinstance(candidate, dict)
        and all(
            candidate.get(key) == edge.get(key)
            for key in (
                "from",
                "to",
                "type",
                "from_lane_id",
                "to_lane_id",
                "crossing_side",
            )
        )
        for candidate in graph.get("edges", ())
    ):
        raise ValueError("lane-change edge absent from map")

    return dict(route)
