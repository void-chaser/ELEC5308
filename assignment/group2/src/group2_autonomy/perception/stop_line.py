"""Calibrated ego-lane transverse white-marking distance baseline."""

import math

import cv2
import numpy as np

from group2_autonomy.core.types import ImageFrame, LaneResult

from .lane import LaneDetector


class StopLineDetector:
    """Estimate a visible marking, never lamp distance or map-derived stop position.

    Requires reliable left/right lane boundaries and perspective calibration.
    White compact horizontal components must span the lane centre and at least
    60% of its width. Nearby repeated stripes are ambiguous (e.g. a crosswalk).
    Distance is forward metres from the camera ground origin, on a flat road.
    This heuristic does not establish signal/junction ownership.
    """

    def __init__(self, *, min_lane_confidence: float = 0.3):
        if not 0 <= min_lane_confidence <= 1:
            raise ValueError("min_lane_confidence must be in [0, 1]")
        self.min_lane_confidence = min_lane_confidence

    def detect(self, frame: ImageFrame, lane: LaneResult | None) -> float | None:
        metadata = LaneDetector._get_projection_metadata(frame)
        if (
            metadata is None
            or lane is None
            or lane.confidence < self.min_lane_confidence
            or not lane.left_boundary
            or not lane.right_boundary
        ):
            return None
        boundaries = (*lane.left_boundary, *lane.right_boundary)
        if not all(math.isfinite(v) for point in boundaries for v in point):
            return None
        if frame.image.dtype != np.uint8 or frame.image.size == 0:
            return None
        hsv = cv2.cvtColor(frame.image, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, np.array([0, 0, 180]), np.array([179, 60, 255]))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        height, width = mask.shape
        hfov, vfov, camera_height, pitch, forward_offset = metadata

        def project(x, y):
            return LaneDetector._pixel_to_local_ground(
                (x, y),
                image_width=width,
                image_height=height,
                horizontal_fov_rad=hfov,
                vertical_fov_rad=vfov,
                camera_height_m=camera_height,
                camera_pitch_rad=pitch,
                camera_forward_offset_m=forward_offset,
            )

        def interpolate(points, forward):
            ordered = sorted(points)
            if not ordered[0][0] <= forward <= ordered[-1][0]:
                return None
            return float(np.interp(forward, [p[0] for p in ordered], [p[1] for p in ordered]))

        distances = []
        stripes = []
        for contour in contours:
            x, y, w, h = cv2.boundingRect(contour)
            # Broad, thin, filled markings only; clipped components are ambiguous.
            if (
                w < max(12, width * 0.15)
                or w / h < 6
                or h > height * 0.08
                or x == 0
                or x + w >= width
                or y + h >= height
                or cv2.contourArea(contour) / (w * h) < 0.5
            ):
                continue
            # Near edge represents the first point the vehicle reaches.
            left_point, right_point = project(x, y + h - 1), project(x + w - 1, y + h - 1)
            if left_point is None or right_point is None:
                continue
            forward = (left_point[0] + right_point[0]) / 2
            left = interpolate(lane.left_boundary, forward)
            right = interpolate(lane.right_boundary, forward)
            if left is None or right is None or left <= right:
                continue
            centre = (left + right) / 2
            low, high = sorted((left_point[1], right_point[1]))
            overlap = max(0, min(high, left) - max(low, right))
            if low <= centre <= high and overlap >= 0.3 * (left - right):
                stripes.append(forward)
                if overlap >= 0.6 * (left - right):
                    distances.append(forward)
        if not distances:
            return None
        distances.sort()
        if any(0.01 < abs(other - distances[0]) < 4 for other in stripes):
            return None
        return distances[0]
