"""Convert overtaking decisions into navigation intents, without dispatching them."""

from dataclasses import dataclass
from typing import Literal

from .overtaking import OvertakingDecision, OvertakingPhase


@dataclass(frozen=True)
class OvertakingNavigationRequest:
    action: Literal["overtake_outbound", "overtake_return"]
    from_waypoint_id: str
    to_waypoint_id: str
    goal_waypoint_id: str


def build_overtaking_navigation_request(
    decision: OvertakingDecision,
    *,
    outbound_edge: dict[str, str],
    return_edge: dict[str, str],
    goal_waypoint_id: str,
) -> OvertakingNavigationRequest | None:
    """Create an intent only for a phase-consistent overtaking request.

    Does not authorize an edge, dispatch navigation, or assign route epochs.
    """
    actions = {
        "REQUEST_OUTBOUND": (OvertakingPhase.CHANGING_OUT, "overtake_outbound", outbound_edge),
        "REQUEST_RETURN": (OvertakingPhase.RETURNING, "overtake_return", return_edge),
    }
    if decision.action not in actions:
        return None
    expected_phase, action, edge = actions[decision.action]
    if decision.phase != expected_phase:
        raise ValueError("overtaking action does not match planner phase")
    if not isinstance(edge, dict) or set(edge) != {"from_waypoint_id", "to_waypoint_id"}:
        raise ValueError("invalid lane-change edge")
    source = edge["from_waypoint_id"]
    target = edge["to_waypoint_id"]
    if not all(isinstance(v, str) and v for v in (source, target, goal_waypoint_id)):
        raise ValueError("waypoint IDs must be nonempty strings")
    if source == target:
        raise ValueError("lane-change endpoints must differ")
    return OvertakingNavigationRequest(action, source, target, goal_waypoint_id)
