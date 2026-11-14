
"""Conservative overtaking intent; does not bypass navigation route authorization."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .lane_change import LaneChangePlanner, TargetLaneObservation


class OvertakingPhase(str, Enum):
    FOLLOWING = "FOLLOWING"
    WAITING = "WAITING"
    CHANGING_OUT = "CHANGING_OUT"
    PASSING = "PASSING"
    RETURNING = "RETURNING"
    COOLDOWN = "COOLDOWN"


@dataclass(frozen=True)
class OvertakingConfig:
    trigger_distance_m: float = 20.0
    min_speed_difference_mps: float = 2.0
    trigger_duration_s: float = 2.0
    timeout_s: float = 20.0
    cooldown_s: float = 5.0
    max_observation_age_s: float = 0.15

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in vars(self).values()):
            raise ValueError("Overtaking configuration must be positive and finite")


@dataclass(frozen=True)
class OvertakingInput:
    time_s: float
    ego_speed_mps: float
    lead_distance_m: float | None
    lead_speed_mps: float | None
    lead_id: str | None = None
    perception_valid: bool = False
    outbound_route_authorized: bool = False
    return_route_authorized: bool = False
    outbound_observation: TargetLaneObservation | None = None
    return_observation: TargetLaneObservation | None = None
    outbound_change_completed: bool = False
    return_change_completed: bool = False
    lead_passed_with_clearance: bool = False


@dataclass(frozen=True)
class OvertakingDecision:
    phase: OvertakingPhase
    action: str
    reason: str


class OvertakingPlanner:
    """Decision-only state machine; REQUEST actions require bridge authorization."""

    def __init__(self, config=None, lane_change_planner=None):
        self.config = config or OvertakingConfig()
        self.lane_change_planner = lane_change_planner or LaneChangePlanner()
        self.phase = OvertakingPhase.FOLLOWING
        self._trigger_start = None
        self._started = None
        self._cooldown_start = None
        self._lead_id = None
        self._last_time = None

    def _decision(self, action, reason):
        return OvertakingDecision(self.phase, action, reason)

    def _qualified_lead(self, data: OvertakingInput) -> bool:
        """Check whether the lead satisfies the configured overtaking trigger."""
        return (
            data.perception_valid
            and isinstance(data.lead_id, str)
            and bool(data.lead_id)
            and data.lead_distance_m is not None
            and data.lead_speed_mps is not None
            and math.isfinite(data.lead_distance_m)
            and math.isfinite(data.lead_speed_mps)
            and 0 <= data.lead_distance_m <= self.config.trigger_distance_m
            and 0 <= data.lead_speed_mps
            and data.ego_speed_mps - data.lead_speed_mps
            >= self.config.min_speed_difference_mps
        )

    def _safe(self, observation, now):
        return observation is not None and self.lane_change_planner.is_safe(
            observation,
            current_time_s=now,
            max_age_s=self.config.max_observation_age_s,
        )

    def update(self, data: OvertakingInput) -> OvertakingDecision:
        now = data.time_s

        if (
            not math.isfinite(now)
            or not math.isfinite(data.ego_speed_mps)
            or data.ego_speed_mps < 0
            or (self._last_time is not None and now < self._last_time)
        ):
            return self._decision("HOLD", "invalid_time_or_speed")

        self._last_time = now

        if self.phase == OvertakingPhase.COOLDOWN:
            if now - self._cooldown_start >= self.config.cooldown_s:
                self.phase = OvertakingPhase.FOLLOWING
                self._trigger_start = None
                self._lead_id = None
            return self._decision("KEEP_LANE", "cooldown")

        if self.phase == OvertakingPhase.FOLLOWING:
            lead_ok = self._qualified_lead(data)

            if not lead_ok:
                self._trigger_start = None
                self._lead_id = None
                return self._decision("KEEP_LANE", "no_qualified_lead")

            if data.lead_id != self._lead_id:
                self._lead_id = data.lead_id
                self._trigger_start = now

            if now - self._trigger_start < self.config.trigger_duration_s:
                return self._decision("KEEP_LANE", "confirming_lead")

            self.phase = OvertakingPhase.WAITING

        if self.phase == OvertakingPhase.WAITING:
            if not data.perception_valid or data.lead_id != self._lead_id:
                self.phase = OvertakingPhase.FOLLOWING
                self._trigger_start = None
                self._lead_id = None
                return self._decision("KEEP_LANE", "lead_lost")

            if not self._qualified_lead(data):
                self.phase = OvertakingPhase.FOLLOWING
                self._trigger_start = None
                self._lead_id = None
                return self._decision("KEEP_LANE", "trigger_no_longer_valid")

            if not data.outbound_route_authorized:
                return self._decision("HOLD", "outbound_route_not_authorized")

            if not self._safe(data.outbound_observation, now):
                return self._decision("HOLD", "outbound_gap_not_safe")

            self.phase = OvertakingPhase.CHANGING_OUT
            self._started = now
            return self._decision("REQUEST_OUTBOUND", "authorized_and_safe")

        if now - self._started > self.config.timeout_s:
            # An unsafe forced return is never requested; existing planner owns recovery.
            return self._decision("HOLD", "timeout_requires_supervision")

        if self.phase == OvertakingPhase.CHANGING_OUT:
            if data.outbound_change_completed:
                self.phase = OvertakingPhase.PASSING
            return self._decision("KEEP_LANE", "outbound_progress")

        if self.phase == OvertakingPhase.PASSING:
            if not data.perception_valid or not data.lead_passed_with_clearance:
                return self._decision("KEEP_LANE", "waiting_to_pass")

            if not data.return_route_authorized:
                return self._decision("HOLD", "return_route_not_authorized")

            if not self._safe(data.return_observation, now):
                return self._decision("HOLD", "return_gap_not_safe")

            self.phase = OvertakingPhase.RETURNING
            return self._decision("REQUEST_RETURN", "authorized_return")

        if self.phase == OvertakingPhase.RETURNING:
            if data.return_change_completed:
                self.phase = OvertakingPhase.COOLDOWN
                self._cooldown_start = now
                return self._decision("KEEP_LANE", "overtake_complete")

            return self._decision("KEEP_LANE", "return_progress")

        return self._decision("HOLD", "unexpected_phase")
