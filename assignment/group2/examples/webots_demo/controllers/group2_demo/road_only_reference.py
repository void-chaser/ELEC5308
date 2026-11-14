"""Diagnostic-only exact map-lane reference for the road-only test.

This module is not a driving feature. It is a controller-isolation instrument: when explicitly
enabled in the authorised road-only mode, it replaces the lane result with a mathematically exact
straight lane at the declared map centre. The real planner and controller then run unchanged, so
the measured lateral response is the controller/vehicle response to an accurate reference.

Default: disabled. The normal road-only mode continues to use the real model's ego corridor.
"""
from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core import LaneResult, PerceptionResult

try:
    from . import road_only_config
except ImportError:  # pragma: no cover - direct-import test path
    import road_only_config

ENV_MODE = "GROUP2_ROAD_ONLY_REFERENCE"
MODE_MAP_STRAIGHT = "map_straight"


class MapReferenceInjector:
    """Replace the lane result with the exact declared map lane in the current vehicle frame."""

    def __init__(self, *, enabled: bool = False, lane_x_m: float = road_only_config.TEST_LANE_X_M,
                 lane_heading_rad: float = road_only_config.TEST_LANE_HEADING_RAD,
                 forward_start_m: float = 1.0, forward_end_m: float = 25.0,
                 step_m: float = 1.0) -> None:
        if not isinstance(enabled, bool):
            raise TypeError("enabled must be a bool")
        self.enabled = enabled
        self.lane_x_m = float(lane_x_m)
        self.lane_heading_rad = float(lane_heading_rad)
        self.forward_start_m = float(forward_start_m)
        self.forward_end_m = float(forward_end_m)
        self.step_m = float(step_m)
        if self.step_m <= 0.0 or self.forward_end_m <= self.forward_start_m:
            raise ValueError("invalid forward sampling")
        self.applied = False

    @classmethod
    def from_environment(cls, environ, *, road_only: bool) -> MapReferenceInjector:
        mode = str(environ.get(ENV_MODE, "off")).strip().lower()
        if mode in ("", "off", "0", "none"):
            return cls(enabled=False)
        if mode != MODE_MAP_STRAIGHT:
            raise ValueError(f"{ENV_MODE} must be 'off' or {MODE_MAP_STRAIGHT!r}")
        if not road_only:
            raise RuntimeError("the synthetic map reference requires the authorised road-only mode")
        return cls(enabled=True)

    def apply(self, state, result: PerceptionResult) -> PerceptionResult:
        if not self.enabled:
            return result
        x0, y0 = float(state.position[0]), float(state.position[1])
        heading = float(state.heading_rad)
        c, s = math.cos(heading), math.sin(heading)
        points = []
        forward = self.forward_start_m
        while forward <= self.forward_end_m + 1e-9:
            # World point on the lane line at the same longitudinal station as the vehicle
            # plus 'forward'. The lane runs in +y; the transform handles the current heading.
            wx = self.lane_x_m
            wy = y0 + forward
            dx, dy = wx - x0, wy - y0
            f = c * dx + s * dy
            lateral = -s * dx + c * dy
            if f > 0.0:
                points.append((f, lateral))
            forward += self.step_m
        if len(points) < 2:
            return result
        first, last = points[0], points[-1]
        lane_heading_in_vehicle = math.atan2(last[1] - first[1], last[0] - first[0])
        lane = LaneResult(
            centreline=tuple(points),
            left_boundary=tuple((f, lateral + 1.75) for f, lateral in points),
            right_boundary=tuple((f, lateral - 1.75) for f, lateral in points),
            lateral_offset_m=min(points, key=lambda point: point[0])[1],
            heading_error_rad=lane_heading_in_vehicle,
            confidence=1.0,
        )
        self.applied = True
        # The synthetic lane is expressed in the current vehicle frame. Stamp it with the
        # current state time so the planner anchors it at the pose it was built from. This is
        # a diagnostic-only reference; it makes no claim about perception freshness.
        return replace(result, timestamp=float(state.timestamp), lane_result=lane)
