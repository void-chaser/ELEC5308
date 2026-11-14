"""Read-only monitor for overtaking navigation execution.

Only the NavigationAdvisor/bridge may confirm a lane change. This monitor
never generates permission, route requests, or completion feedback.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class OvertakingExecutionStatus:
    stage: str
    route_epoch: int | None
    change_edge_key: str | None
    completion_verified: bool
    active_change: bool
    reason: str


def observe_overtaking_execution(advisor: Any, *, completed_change_edge=None,
                                 active_change_edge=None) -> OvertakingExecutionStatus:
    stage = getattr(advisor, "_overtaking_stage", "READY")
    if stage not in ("READY", "OUTBOUND_ACTIVE", "AWAITING_RETURN", "RETURN_ACTIVE"):
        return OvertakingExecutionStatus(str(stage), None, None, False, False,
                                         "unknown_advisor_stage")
    route = getattr(advisor, "route", None)
    epoch = getattr(advisor, "route_epoch", None)
    if stage in ("READY", "AWAITING_RETURN"):
        return OvertakingExecutionStatus(stage, epoch, None, False, False,
                                         "no_active_overtaking_change")
    if not isinstance(route, dict):
        return OvertakingExecutionStatus(stage, epoch, None, False, False,
                                         "missing_route")
    changes = [e for e in route.get("edges", ()) if isinstance(e, dict)
               and e.get("type") in ("change_left", "change_right")]
    if len(changes) != 1:
        return OvertakingExecutionStatus(stage, epoch, None, False, False,
                                         "invalid_stage_route")
    key = changes[0].get("edge_key")
    if not isinstance(key, str) or not key:
        return OvertakingExecutionStatus(stage, epoch, None, False, False,
                                         "missing_edge_identity")
    active = (isinstance(active_change_edge, dict)
              and active_change_edge.get("route_epoch") == epoch
              and active_change_edge.get("edge_key") == key)
    completed = (isinstance(completed_change_edge, dict)
                 and completed_change_edge.get("route_epoch") == epoch
                 and completed_change_edge.get("edge_key") == key
                 and key in getattr(advisor, "completed_edge_keys", set()))
    return OvertakingExecutionStatus(stage, epoch, key, completed, active,
                                     "verified_bridge_feedback" if completed
                                     else "waiting_for_bridge_feedback")
