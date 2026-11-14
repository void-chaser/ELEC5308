"""Fail-closed readiness audit for Webots overtaking execution.

Read-only: no route is published, no permission is created, and no lane
change is commanded. A positive result is diagnostic, not authorization.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class OvertakingReadiness:
    ready: bool
    blockers: tuple[str, ...]
    navigation_stage: str
    tracked_lead_id: str | None


def audit_overtaking_readiness(*, advisor: Any, lead: Any,
                               target_observation: Any = None,
                               route_candidate: Any = None,
                               passing_clearance_verified: bool = False,
                               now_s: float | None = None) -> OvertakingReadiness:
    """Report missing evidence; never infer authority from a diagnostic lead.

    A candidate route is not a navigation handoff. Even a ready audit must
    still pass trusted decision, map, Advisor, and live Bridge gates.
    """
    blockers = []
    stage = str(getattr(advisor, '_overtaking_stage', 'UNAVAILABLE'))
    graph = getattr(advisor, 'graph', None)
    if not isinstance(graph, dict) or graph.get('lane_change_map', {}).get('valid') is not True:
        blockers.append('validated_lane_change_map_missing')
    if stage not in ('READY', 'AWAITING_RETURN'):
        blockers.append('navigation_stage_not_ready')
    lead_id = getattr(lead, 'lead_id', None)
    distance = getattr(lead, 'distance_m', None)
    speed = getattr(lead, 'speed_mps', None)
    if not isinstance(lead_id, str) or not lead_id:
        blockers.append('tracked_lead_missing')
    if not isinstance(distance, (int, float)) or not math.isfinite(distance) or distance <= 0:
        blockers.append('lead_distance_unverified')
    if not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed < 0:
        blockers.append('lead_speed_unverified')
    if route_candidate is None:
        blockers.append('production_route_candidate_missing')
    if target_observation is None:
        blockers.append('target_lane_observation_missing')
    if stage == 'AWAITING_RETURN' and not passing_clearance_verified:
        blockers.append('passing_clearance_unverified')
    if now_s is None or not isinstance(now_s, (int, float)) or not math.isfinite(now_s):
        blockers.append('planning_clock_unavailable')
    return OvertakingReadiness(not blockers, tuple(blockers), stage,
                               lead_id if isinstance(lead_id, str) else None)
