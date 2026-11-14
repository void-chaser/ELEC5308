"""Overtaking lifecycle coordinator for the navigation/planning boundary.

This component reconciles *trusted* NavigationAdvisor state with planner state.
It never issues a route, invents a map permission, or overrides Bridge gates.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

ACTIVE_STAGES = frozenset(("OUTBOUND_ACTIVE", "RETURN_ACTIVE"))
VALID_STAGES = frozenset(("READY", "OUTBOUND_ACTIVE", "AWAITING_RETURN", "RETURN_ACTIVE"))

@dataclass(frozen=True)
class OvertakingLifecycle:
    stage: str
    outbound_completed: bool
    return_completed: bool
    executing: bool
    blocked: bool
    reason: str
    route_epoch: int | None

class OvertakingLifecycleCoordinator:
    """Track advisor-authoritative progress; reject stale/foreign feedback."""
    def __init__(self):
        self._last_stage = "READY"
        self._outbound_completed = False
        self._return_completed = False
        self._active_identity = None
        self._last_epoch = None

    def update(self, advisor: Any, bridge: Any, *, completed_change_edge=None) -> OvertakingLifecycle:
        stage = getattr(advisor, "_overtaking_stage", None)
        epoch = getattr(advisor, "route_epoch", None)
        route = getattr(advisor, "route", None)
        if stage not in VALID_STAGES:
            return OvertakingLifecycle(str(stage), False, False, False, True,
                                       "invalid_advisor_stage", None)
        if not isinstance(epoch, int) or isinstance(epoch, bool) or epoch < 0:
            return OvertakingLifecycle(stage, False, False, False, True,
                                       "invalid_route_epoch", None)
        if stage == "READY":
            if self._last_stage == "RETURN_ACTIVE":
                self._return_completed = self._completion_matches(
                    completed_change_edge, self._active_identity, advisor)
            else:
                self._return_completed = False
            self._outbound_completed = False
            self._active_identity = None
        elif stage == "AWAITING_RETURN":
            if self._last_stage == "OUTBOUND_ACTIVE":
                self._outbound_completed = self._completion_matches(
                    completed_change_edge, self._active_identity, advisor)
            if not self._outbound_completed:
                return OvertakingLifecycle(stage, False, False, False, True,
                                           "outbound_feedback_not_verified", epoch)
            self._active_identity = None
        else:
            if not isinstance(route, dict):
                return OvertakingLifecycle(stage, self._outbound_completed,
                                           False, False, True, "active_route_missing", epoch)
            changes = [e for e in route.get("edges", ()) if isinstance(e, dict)
                       and e.get("type") in ("change_left", "change_right")]
            if len(changes) != 1 or not isinstance(changes[0].get("edge_key"), str):
                return OvertakingLifecycle(stage, self._outbound_completed,
                                           False, False, True, "active_edge_invalid", epoch)
            if stage == "RETURN_ACTIVE" and not self._outbound_completed:
                return OvertakingLifecycle(stage, False, False, False, True,
                                           "return_without_verified_outbound", epoch)
            self._active_identity = (epoch, changes[0]["edge_key"])
        self._last_stage = stage
        self._last_epoch = epoch
        active = getattr(bridge, "active_change_request", None)
        executing = (stage in ACTIVE_STAGES and isinstance(active, dict)
                     and self._active_identity == (active.get("route_epoch"),
                                                   active.get("edge_key")))
        return OvertakingLifecycle(stage, self._outbound_completed,
                                   self._return_completed, executing, False,
                                   "advisor_stage_confirmed", epoch)

    @staticmethod
    def _completion_matches(feedback, identity, advisor):
        return (identity is not None and isinstance(feedback, dict)
                and (feedback.get("route_epoch"), feedback.get("edge_key")) == identity
                and identity[1] in getattr(advisor, "completed_edge_keys", set()))
