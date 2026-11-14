"""Default-off fault injection for the authorised road-only Webots test.

This module is a test instrument, not a driving feature. It is constructed only when the
road-only mode is already authorised; its switch is a second explicit environment variable.
When enabled it does exactly one thing at the perception-consumer boundary: it replaces the
lane result of the current perception result with an explicitly unavailable one, so the
planner's own vision-loss policy produces the stop path and target.

It never writes a speed target, a brake command or a planned path, and it never touches the
perception timestamp: a fresh observation stays fresh, so the run tests "vision unavailable",
not "perception stale".

The default is disabled. The environment factory refuses to enable the injector outside the
authorised road-only mode.
"""
from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core import LaneResult, PerceptionResult

try:  # package import inside Webots, direct import in the offline tests
    from . import road_only_config
except ImportError:  # pragma: no cover - exercised by the direct-import test path
    import road_only_config

ENABLE_ENV = "GROUP2_ROAD_ONLY_VISION_LOSS"
ARM_AFTER_ENV = "GROUP2_ROAD_ONLY_VISION_LOSS_ARM_AFTER_S"
MIN_SPEED_ENV = "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_SPEED_MPS"
MIN_FRONT_ENV = "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_FRONT_M"

DEFAULT_ARM_AFTER_S = 9.0
DEFAULT_MIN_SPEED_MPS = 4.5
DEFAULT_MIN_FRONT_M = 40.0


def _finite(name: str, value: float) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def unavailable_lane_result() -> LaneResult:
    """An explicitly unavailable lane result that keeps its type and timestamp contract.

    An empty centreline with zero confidence is refused by the planner's ordered validity
    check (too few points / low confidence). It is not None, so a record can distinguish
    "the lane was marked unavailable" from "no perception result was ever produced".
    """
    return LaneResult(
        left_boundary=(),
        right_boundary=(),
        centreline=(),
        lateral_offset_m=None,
        heading_error_rad=None,
        confidence=0.0,
    )


class VisionLossInjector:
    """Latch a lane-unavailable fault once the declared preconditions are met.

    The trigger is checked on every cycle but latched at most once. Preconditions are
    deliberately conservative: the vehicle must already be cruising, the test-end boundary
    must be far away, and the observation must be fresh. A cycle that does not meet them is
    left completely untouched.
    """

    def __init__(
        self,
        *,
        enabled: bool = False,
        arm_after_s: float = DEFAULT_ARM_AFTER_S,
        min_speed_mps: float = DEFAULT_MIN_SPEED_MPS,
        min_front_remaining_m: float = DEFAULT_MIN_FRONT_M,
        max_age_s: float = road_only_config.ROAD_ONLY_MAX_AGE_S,
        lane_start_y_m: float = road_only_config.TEST_LANE_START_Y_M,
        lane_length_m: float = road_only_config.TEST_LANE_LENGTH_M,
    ) -> None:
        if not isinstance(enabled, bool):
            raise TypeError("enabled must be a bool")
        self.enabled = enabled
        self.arm_after_s = _finite("arm_after_s", arm_after_s)
        if self.arm_after_s < 0.0:
            raise ValueError("arm_after_s must be non-negative")
        self.min_speed_mps = _finite("min_speed_mps", min_speed_mps)
        self.min_front_remaining_m = _finite("min_front_remaining_m", min_front_remaining_m)
        self.max_age_s = _finite("max_age_s", max_age_s)
        self.lane_start_y_m = _finite("lane_start_y_m", lane_start_y_m)
        self.lane_length_m = _finite("lane_length_m", lane_length_m)

        #: True after the fault has latched; stays True for the rest of the run.
        self.active = False
        self.triggered_at_s: float | None = None
        self.trigger_snapshot: dict | None = None
        #: Why the injector did not (yet) trigger; the last reason is logged each cycle.
        self.held_reason: str | None = None

    @classmethod
    def from_environment(cls, environ, *, road_only: bool, max_age_s: float) -> VisionLossInjector:
        """Build from the environment, refusing to enable outside authorised road-only mode."""
        raw = str(environ.get(ENABLE_ENV, "0")).strip()
        if raw not in ("0", "1"):
            raise ValueError(f"{ENABLE_ENV} must be 0 or 1")
        enabled = raw == "1"
        if enabled and not road_only:
            raise RuntimeError("vision-loss injection requires the authorised road-only mode")
        return cls(
            enabled=enabled,
            arm_after_s=float(environ.get(ARM_AFTER_ENV, DEFAULT_ARM_AFTER_S)),
            min_speed_mps=float(environ.get(MIN_SPEED_ENV, DEFAULT_MIN_SPEED_MPS)),
            min_front_remaining_m=float(environ.get(MIN_FRONT_ENV, DEFAULT_MIN_FRONT_M)),
            max_age_s=max_age_s,
        )

    def apply(self, state, result: PerceptionResult) -> PerceptionResult:
        """Return the perception result the planner consumes.

        Disabled or not-yet-triggered cycles return the original object unchanged. Once the
        fault is active every cycle returns a copy with the lane result replaced and every
        other field (including timestamp and is_fresh) preserved.
        """
        if not self.enabled:
            return result
        if self.active:
            return replace(result, lane_result=unavailable_lane_result())
        if not self._ready(state, result):
            return result
        self.active = True
        self.triggered_at_s = float(state.timestamp)
        reading = road_only_config.distance_reading(
            float(state.position[1]), self.lane_start_y_m, self.lane_length_m)
        age = float(state.timestamp) - float(result.timestamp)
        self.trigger_snapshot = {
            "t": float(state.timestamp),
            "x": float(state.position[0]),
            "y": float(state.position[1]),
            "speed_mps": float(state.speed_mps),
            "heading_rad": float(state.heading_rad),
            "front_remaining_m": float(reading.front_remaining_m),
            "perception_timestamp": float(result.timestamp),
            "perception_age_s": age,
            "lane_confidence_before": (
                float(result.lane_result.confidence)
                if result.lane_result is not None else None
            ),
            "centreline_points_before": (
                len(result.lane_result.centreline)
                if result.lane_result is not None else 0
            ),
            "trigger_rule": (
                f"t >= {self.arm_after_s:.2f} s and speed >= {self.min_speed_mps:.2f} m/s"
                f" and front_remaining >= {self.min_front_remaining_m:.2f} m"
            ),
        }
        return replace(result, lane_result=unavailable_lane_result())

    def _ready(self, state, result: PerceptionResult) -> bool:
        """Evaluate the declared trigger preconditions and record why they did not hold."""
        t = float(state.timestamp)
        if t < self.arm_after_s:
            self.held_reason = "before_arm_time"
            return False
        if float(state.speed_mps) < self.min_speed_mps:
            self.held_reason = "speed_below_minimum"
            return False
        reading = road_only_config.distance_reading(
            float(state.position[1]), self.lane_start_y_m, self.lane_length_m)
        if reading.front_remaining_m < self.min_front_remaining_m:
            self.held_reason = "inside_test_end_braking_zone"
            return False
        age = t - float(result.timestamp)
        if not math.isfinite(age) or age < -0.02 or age > self.max_age_s:
            self.held_reason = "perception_not_fresh"
            return False
        if result.lane_result is None or not result.lane_result.centreline:
            self.held_reason = "no_lane_result_to_invalidate"
            return False
        self.held_reason = "ready"
        return True
