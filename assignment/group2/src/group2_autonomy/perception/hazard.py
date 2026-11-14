"""Class-aware control relevance, separate from candidate detection."""

import math
from dataclasses import replace

import numpy as np

from group2_autonomy.core.types import Detection, ImageFrame, LaneResult

from .lane import LaneDetector


class HazardFilter:
    """Use ground-contact geometry; retain conservative fallback without calibration.

    Lane geometry uses metres, forward positive and lateral positive left.
    Pedestrians receive a wider corridor to include potential road entry.
    """

    def __init__(
        self,
        *,
        vehicle_margin_m: float = 0.25,
        pedestrian_margin_m: float = 1.5,
        fallback_half_width_m: float = 1.75,
        min_confidence: float = 0.3,
        min_lane_confidence: float = 0.3,
    ) -> None:
        for value in (vehicle_margin_m, pedestrian_margin_m, fallback_half_width_m):
            if not math.isfinite(value) or value < 0:
                raise ValueError("corridor dimensions must be finite and non-negative")
        for value in (min_confidence, min_lane_confidence):
            if not 0 <= value <= 1:
                raise ValueError("confidence thresholds must be between zero and one")
        self.vehicle_margin_m = vehicle_margin_m
        self.pedestrian_margin_m = pedestrian_margin_m
        self.fallback_half_width_m = fallback_half_width_m
        self.min_confidence = min_confidence
        self.min_lane_confidence = min_lane_confidence

    def filter(
        self, frame: ImageFrame, detections: tuple[Detection, ...], lane: LaneResult | None
    ) -> tuple[Detection, ...]:
        metadata = LaneDetector._get_projection_metadata(frame)
        relevant = []
        for detection in detections:
            if detection.class_name not in {"vehicle", "pedestrian"}:
                continue
            if detection.confidence < self.min_confidence:
                continue
            distance = detection.distance_m
            if distance is None or not math.isfinite(distance) or distance <= 0:
                # Unknown range is not evidence of absence. Keep it without an
                # invented distance; downstream must handle unlocalized hazards.
                relevant.append(replace(detection, distance_m=None))
                continue
            if metadata is None:
                relevant.append(detection)
                continue
            hfov, vfov, height, pitch, forward_offset = metadata
            x1, _, x2, bottom = detection.bounding_box
            point = LaneDetector._pixel_to_local_ground(
                ((x1 + x2) / 2, bottom),
                image_width=frame.image.shape[1],
                image_height=frame.image.shape[0],
                horizontal_fov_rad=hfov,
                vertical_fov_rad=vfov,
                camera_height_m=height,
                camera_pitch_rad=pitch,
                camera_forward_offset_m=forward_offset,
            )
            if point is None:
                # Unknown geometry cannot prove that a road user is irrelevant.
                relevant.append(detection)
                continue
            forward, lateral = point
            centre = 0.0
            half_width = self.fallback_half_width_m
            if lane is not None and lane.confidence >= self.min_lane_confidence:

                def interpolate(points, at=forward):
                    ordered = sorted(points)
                    return float(np.interp(at, [p[0] for p in ordered], [p[1] for p in ordered]))

                if lane.centreline:
                    centre = interpolate(lane.centreline)
                if lane.left_boundary and lane.right_boundary:
                    left = interpolate(lane.left_boundary)
                    right = interpolate(lane.right_boundary)
                    centre = (left + right) / 2
                    half_width = abs(left - right) / 2
            margin = (
                self.pedestrian_margin_m
                if detection.class_name == "pedestrian"
                else self.vehicle_margin_m
            )
            if abs(lateral - centre) <= half_width + margin:
                relevant.append(detection)
        return tuple(relevant)
