"""Associate observed vehicles with an explicitly supplied target lane.

This module does not infer an adjacent lane or assert that a lane marking may
be crossed. Both decisions require lane/road perception outside this module.
An empty detection list is evidence of clearance only when the caller supplies
a verified observable range for that side of the vehicle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

from group2_autonomy.core.types import Detection, Point2D


@dataclass(frozen=True, slots=True)
class TargetLaneCorridor:
    """Target-lane boundaries in ego coordinates: forward x, left-positive y.

    This must describe the selected *adjacent* lane, not the ego-lane result.
    The boundaries must cover the claimed front and/or rear observation range.
    """

    left_boundary: tuple[Point2D, ...]
    right_boundary: tuple[Point2D, ...]
    confidence: float


@dataclass(frozen=True, slots=True)
class RearVehicleObservation:
    """Rear sensor result in ego coordinates after camera extrinsics are applied.

    ``forward_m`` is negative and locates the nearest observed vehicle edge,
    not its centre. ``lateral_bounds_m`` spans the vehicle's visible width.
    """

    forward_m: float
    lateral_bounds_m: tuple[float, float]
    tracking_id: int | None = None

    def __post_init__(self) -> None:
        low, high = self.lateral_bounds_m
        if not (math.isfinite(self.forward_m) and self.forward_m < 0.0):
            raise ValueError("rear vehicle forward_m must be finite and negative")
        if not (math.isfinite(low) and math.isfinite(high) and low <= high):
            raise ValueError("rear vehicle lateral bounds must be finite and ordered")


@dataclass(frozen=True, slots=True)
class TargetLaneGaps:
    """Conservative target-lane clearances in metres, or None if unknown.

    A gap equal to an observation range is a lower bound on free space, not a
    claim that no vehicle exists beyond that range. Both gaps approximate
    clearance from the relevant ego bumper to the nearest observed vehicle
    edge; monocular bounding-box ground contact is only a position proxy.
    """

    nearest_front_gap_m: float | None
    nearest_rear_gap_m: float | None
    nearest_front_tracking_id: int | None = None
    nearest_rear_tracking_id: int | None = None


class TargetLaneGapEstimator:
    """Convert ego-frame target-lane observations to bumper clearances.

    Front ``Detection.distance_m`` and ``lateral_bounds_m``, the target-lane
    corridor, and both certified observation ranges must share the vehicle
    origin. The bumper offsets are measured from that origin, not the camera.
    Camera-relative detections must be transformed before calling ``estimate``.
    """

    def __init__(
        self,
        *,
        min_lane_confidence: float = 0.3,
        lateral_margin_m: float = 0.25,
        front_bumper_offset_m: float = 0.0,
        rear_bumper_offset_m: float = 0.0,
    ) -> None:
        if not 0.0 <= min_lane_confidence <= 1.0:
            raise ValueError("min_lane_confidence must be between zero and one")
        for name, value in (
            ("lateral_margin_m", lateral_margin_m),
            ("front_bumper_offset_m", front_bumper_offset_m),
            ("rear_bumper_offset_m", rear_bumper_offset_m),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        self.min_lane_confidence = min_lane_confidence
        self.lateral_margin_m = lateral_margin_m
        self.front_bumper_offset_m = front_bumper_offset_m
        self.rear_bumper_offset_m = rear_bumper_offset_m

    def estimate(
        self,
        target_lane: TargetLaneCorridor | None,
        front_detections: tuple[Detection, ...],
        *,
        front_observed_to_m: float | None,
        rear_observations: tuple[RearVehicleObservation, ...] = (),
        rear_observed_to_m: float | None = None,
    ) -> TargetLaneGaps:
        """Return nearest clearances for the selected target lane.

        ``front_observed_to_m`` and ``rear_observed_to_m`` certify continuous
        observable target-lane space from the vehicle origin to that
        distance. A camera's nominal range alone is not such a certificate.
        Omit a side's range when the sensor, geometry or freshness is unknown.
        Front detections may come from ``PerceptionResult.detections`` (not its
        ego-lane ``hazard_detections`` subset) only when the producer has
        converted camera measurements to the vehicle frame. The Webots
        ``GroundPlaneDistanceEstimator`` does this with the frame's
        ``camera_forward_offset_m``; do not add that offset again here. Rear
        observations require a separate rear/side sensor and ego-frame
        transformation.
        """

        front_range = self._validated_range(front_observed_to_m)
        rear_range = self._validated_range(rear_observed_to_m)
        if target_lane is None or not self._valid_lane(target_lane):
            return TargetLaneGaps(None, None)

        front_gap, front_id = self._front_gap(target_lane, front_detections, front_range)
        rear_gap, rear_id = self._rear_gap(target_lane, rear_observations, rear_range)
        return TargetLaneGaps(front_gap, rear_gap, front_id, rear_id)

    @staticmethod
    def _validated_range(distance: float | None) -> float | None:
        if distance is None:
            return None
        if not math.isfinite(distance) or distance <= 0.0:
            raise ValueError("observable range must be finite and positive")
        return distance

    def _valid_lane(self, lane: TargetLaneCorridor) -> bool:
        return (
            math.isfinite(lane.confidence)
            and self.min_lane_confidence <= lane.confidence <= 1.0
            and self._valid_boundary(lane.left_boundary)
            and self._valid_boundary(lane.right_boundary)
        )

    @staticmethod
    def _valid_boundary(points: tuple[Point2D, ...]) -> bool:
        return (
            len(points) >= 2
            and all(math.isfinite(x) and math.isfinite(y) for x, y in points)
            and all(next_x > x for (x, _), (next_x, _) in pairwise(points))
        )

    @staticmethod
    def _lateral_at(points: tuple[Point2D, ...], x: float) -> float | None:
        if x < points[0][0] or x > points[-1][0]:
            return None
        for (x0, y0), (x1, y1) in pairwise(points):
            if x0 <= x <= x1:
                return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
        return None

    def _lane_covers(self, lane: TargetLaneCorridor, start: float, end: float) -> bool:
        knots = {start, end}
        knots.update(x for x, _ in lane.left_boundary if start < x < end)
        knots.update(x for x, _ in lane.right_boundary if start < x < end)
        for x in knots:
            left = self._lateral_at(lane.left_boundary, x)
            right = self._lateral_at(lane.right_boundary, x)
            if left is None or right is None or left <= right:
                return False
        return True

    def _overlaps(self, lane: TargetLaneCorridor, x: float, bounds: tuple[float, float]) -> bool:
        left = self._lateral_at(lane.left_boundary, x)
        right = self._lateral_at(lane.right_boundary, x)
        if left is None or right is None or left <= right:
            return False
        low, high = bounds
        return high >= right - self.lateral_margin_m and low <= left + self.lateral_margin_m

    def _front_gap(
        self,
        lane: TargetLaneCorridor,
        detections: tuple[Detection, ...],
        observed_to: float | None,
    ) -> tuple[float | None, int | None]:
        if observed_to is None or not self._lane_covers(lane, 0.0, observed_to):
            return None, None
        nearest = observed_to
        nearest_id = None
        for detection in detections:
            if detection.class_name != "vehicle":
                continue
            x = detection.distance_m
            bounds = detection.lateral_bounds_m
            if x is None or not math.isfinite(x) or bounds is None:
                # An unlocalised vehicle may occupy the target lane.
                return None, None
            if x > observed_to or not self._overlaps(lane, x, bounds):
                continue
            if x < nearest:
                nearest = x
                nearest_id = detection.tracking_id
        return max(0.0, nearest - self.front_bumper_offset_m), nearest_id

    def _rear_gap(
        self,
        lane: TargetLaneCorridor,
        observations: tuple[RearVehicleObservation, ...],
        observed_to: float | None,
    ) -> tuple[float | None, int | None]:
        if observed_to is None or not self._lane_covers(lane, -observed_to, 0.0):
            return None, None
        nearest = observed_to
        nearest_id = None
        for vehicle in observations:
            x = vehicle.forward_m
            if -x > observed_to or not self._overlaps(lane, x, vehicle.lateral_bounds_m):
                continue
            if -x < nearest:
                nearest = -x
                nearest_id = vehicle.tracking_id
        return max(0.0, nearest - self.rear_bumper_offset_m), nearest_id
