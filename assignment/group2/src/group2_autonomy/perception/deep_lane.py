"""Compose lane segmentation, post-processing, and metric lane geometry."""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np

from group2_autonomy.core.types import ImageFrame, LaneResult

from .lane import LaneDetector
from .lane_offset import lateral_offset
from .lane_postprocessing import PixelLaneBoundaries, PixelPoint

LocalPoint = tuple[float, float]
#: (horizontal_fov_rad, vertical_fov_rad, camera_height_m, camera_pitch_rad,
#: camera_forward_offset_m) from LaneDetector._get_projection_metadata().
ProjectionMetadata = tuple[float, float, float, float, float]


class LaneProbabilityModel(Protocol):
    """Interface required from a lane-segmentation inference model."""

    def predict_probability(self, frame: ImageFrame) -> np.ndarray:
        """Return lane probabilities at the input-frame resolution."""
        ...


class LaneBoundaryPostProcessor(Protocol):
    """Interface required from a lane probability-map post-processor."""

    def extract(self, probability_map: np.ndarray) -> PixelLaneBoundaries:
        """Return left and right ego-lane boundaries in pixel coordinates."""
        ...


class DeepLearningLaneDetector:
    """Convert segmented lane markings into the shared metric ``LaneResult``.

    The neural network remains responsible only for pixel probabilities. Lane
    width, centreline construction, and camera projection stay in this
    simulator-independent geometry layer.
    """

    def __init__(
        self,
        *,
        model: LaneProbabilityModel,
        postprocessor: LaneBoundaryPostProcessor,
        fallback_lane_width_m: float = 3.5,
        max_width_history_age_s: float = 2.0,
        minimum_lane_width_m: float = 0.5,
        maximum_lane_width_m: float = 6.0,
        minimum_width_samples: int = 2,
        minimum_valid_width_ratio: float = 0.5,
    ) -> None:
        numeric_values = {
            "fallback_lane_width_m": fallback_lane_width_m,
            "max_width_history_age_s": max_width_history_age_s,
            "minimum_lane_width_m": minimum_lane_width_m,
            "maximum_lane_width_m": maximum_lane_width_m,
            "minimum_valid_width_ratio": minimum_valid_width_ratio,
        }

        for field_name, value in numeric_values.items():
            if isinstance(value, bool) or not math.isfinite(value):
                raise ValueError(f"{field_name} must be finite")

        if fallback_lane_width_m <= 0.0:
            raise ValueError("fallback_lane_width_m must be greater than zero")
        if max_width_history_age_s < 0.0:
            raise ValueError("max_width_history_age_s must be non-negative")
        if minimum_lane_width_m <= 0.0:
            raise ValueError("minimum_lane_width_m must be greater than zero")
        if maximum_lane_width_m <= minimum_lane_width_m:
            raise ValueError("maximum_lane_width_m must be greater than minimum_lane_width_m")
        if isinstance(minimum_width_samples, bool) or minimum_width_samples < 2:
            raise ValueError("minimum_width_samples must be an integer of at least 2")
        if not 0.0 < minimum_valid_width_ratio <= 1.0:
            raise ValueError("minimum_valid_width_ratio must be greater than zero and at most one")

        self.model = model
        self.postprocessor = postprocessor
        self.fallback_lane_width_m = float(fallback_lane_width_m)
        self.max_width_history_age_s = float(max_width_history_age_s)
        self.minimum_lane_width_m = float(minimum_lane_width_m)
        self.maximum_lane_width_m = float(maximum_lane_width_m)
        self.minimum_width_samples = int(minimum_width_samples)
        self.minimum_valid_width_ratio = float(minimum_valid_width_ratio)

        self._estimated_lane_width_m: float | None = None
        self._lane_width_timestamp: float | None = None
        self._last_frame_timestamp: float | None = None

    @staticmethod
    def _empty_result() -> LaneResult:
        """Return an explicit empty lane result."""
        return LaneResult(
            left_boundary=(),
            right_boundary=(),
            centreline=(),
            lateral_offset_m=None,
            heading_error_rad=None,
            confidence=0.0,
        )

    def _prepare_timestamp(self, timestamp: float) -> float | None:
        """Normalise time and clear width history after a simulator reset."""
        timestamp = float(timestamp)

        if not math.isfinite(timestamp):
            self._estimated_lane_width_m = None
            self._lane_width_timestamp = None
            self._last_frame_timestamp = None
            return None

        if self._last_frame_timestamp is not None and timestamp < self._last_frame_timestamp:
            self._estimated_lane_width_m = None
            self._lane_width_timestamp = None

        self._last_frame_timestamp = timestamp
        return timestamp

    def _project_boundary(
        self,
        points: tuple[PixelPoint, ...],
        *,
        frame: ImageFrame,
        projection_metadata: ProjectionMetadata,
    ) -> tuple[LocalPoint, ...]:
        """Reuse the existing calibrated camera-to-ground projection."""
        (
            horizontal_fov_rad,
            vertical_fov_rad,
            camera_height_m,
            camera_pitch_rad,
            camera_forward_offset_m,
        ) = projection_metadata
        image_height, image_width = frame.image.shape[:2]

        return LaneDetector._project_points_to_local(
            points,
            image_width=image_width,
            image_height=image_height,
            horizontal_fov_rad=horizontal_fov_rad,
            vertical_fov_rad=vertical_fov_rad,
            camera_height_m=camera_height_m,
            camera_pitch_rad=camera_pitch_rad,
            camera_forward_offset_m=camera_forward_offset_m,
        )

    @staticmethod
    def _normalise_boundary(
        boundary: tuple[LocalPoint, ...],
    ) -> tuple[np.ndarray, np.ndarray] | None:
        """Sort a boundary by forward distance and merge duplicate samples."""
        values = np.asarray(boundary, dtype=float)

        if values.ndim != 2 or values.shape[1] != 2 or values.shape[0] < 2:
            return None

        finite = np.all(np.isfinite(values), axis=1)
        values = values[finite]

        if values.shape[0] < 2:
            return None

        values = values[np.argsort(values[:, 0])]
        unique_forward, inverse = np.unique(values[:, 0], return_inverse=True)

        if unique_forward.size < 2:
            return None

        lateral = np.asarray(
            [np.median(values[inverse == index, 1]) for index in range(unique_forward.size)],
            dtype=float,
        )
        return unique_forward, lateral

    def _pair_boundaries(
        self,
        left_boundary: tuple[LocalPoint, ...],
        right_boundary: tuple[LocalPoint, ...],
    ) -> tuple[tuple[LocalPoint, ...], float, float] | None:
        """Build a centreline and robust width over the shared forward range."""
        left = self._normalise_boundary(left_boundary)
        right = self._normalise_boundary(right_boundary)

        if left is None or right is None:
            return None

        left_forward, left_lateral = left
        right_forward, right_lateral = right
        overlap_start = max(float(left_forward[0]), float(right_forward[0]))
        overlap_end = min(float(left_forward[-1]), float(right_forward[-1]))

        if overlap_end <= overlap_start:
            return None

        common_forward = np.unique(
            np.concatenate(
                (
                    left_forward[(left_forward >= overlap_start) & (left_forward <= overlap_end)],
                    right_forward[
                        (right_forward >= overlap_start) & (right_forward <= overlap_end)
                    ],
                    np.asarray((overlap_start, overlap_end), dtype=float),
                )
            )
        )

        if common_forward.size < self.minimum_width_samples:
            return None

        paired_left = np.interp(common_forward, left_forward, left_lateral)
        paired_right = np.interp(common_forward, right_forward, right_lateral)
        widths = paired_left - paired_right
        valid = (
            np.isfinite(widths)
            & (widths >= self.minimum_lane_width_m)
            & (widths <= self.maximum_lane_width_m)
        )

        valid_count = int(valid.sum())
        valid_width_ratio = valid_count / int(common_forward.size)

        if valid_count < self.minimum_width_samples:
            return None
        if valid_width_ratio < self.minimum_valid_width_ratio:
            return None

        common_forward = common_forward[valid]
        paired_left = paired_left[valid]
        paired_right = paired_right[valid]
        widths = widths[valid]
        centre_lateral = (paired_left + paired_right) / 2.0
        centreline = tuple(
            (float(forward_m), float(lateral_m))
            for forward_m, lateral_m in zip(
                common_forward,
                centre_lateral,
                strict=True,
            )
        )
        measured_width_m = float(np.median(widths))
        return centreline, measured_width_m, valid_width_ratio

    def _remember_lane_width(self, width_m: float, timestamp: float | None) -> None:
        """Store only a valid dual-boundary width measurement."""
        if timestamp is None:
            return

        self._estimated_lane_width_m = width_m
        self._lane_width_timestamp = timestamp

    def _resolve_lane_width(self, timestamp: float | None) -> float:
        """Prefer recent measured width and otherwise use configured fallback."""
        if (
            timestamp is not None
            and self._estimated_lane_width_m is not None
            and self._lane_width_timestamp is not None
        ):
            age_s = timestamp - self._lane_width_timestamp

            if 0.0 <= age_s <= self.max_width_history_age_s:
                return self._estimated_lane_width_m

            self._estimated_lane_width_m = None
            self._lane_width_timestamp = None

        return self.fallback_lane_width_m

    def detect(self, frame: ImageFrame) -> LaneResult:
        """Run segmentation and return lane geometry in vehicle-local metres."""
        timestamp = self._prepare_timestamp(frame.timestamp)
        projection_metadata = LaneDetector._get_projection_metadata(frame)

        if projection_metadata is None:
            return self._empty_result()

        probability_map = self.model.predict_probability(frame)
        pixel_boundaries = self.postprocessor.extract(probability_map)
        left_boundary = self._project_boundary(
            pixel_boundaries.left_boundary,
            frame=frame,
            projection_metadata=projection_metadata,
        )
        right_boundary = self._project_boundary(
            pixel_boundaries.right_boundary,
            frame=frame,
            projection_metadata=projection_metadata,
        )

        if len(left_boundary) < 2:
            left_boundary = ()
        if len(right_boundary) < 2:
            right_boundary = ()

        centreline: tuple[LocalPoint, ...] = ()
        geometry_confidence = 1.0

        if left_boundary and right_boundary:
            paired_geometry = self._pair_boundaries(left_boundary, right_boundary)

            if paired_geometry is not None:
                centreline, measured_width_m, valid_width_ratio = paired_geometry
                geometry_confidence = valid_width_ratio
                self._remember_lane_width(measured_width_m, timestamp)

        elif left_boundary:
            half_width_m = self._resolve_lane_width(timestamp) / 2.0
            centreline = tuple(
                (forward_m, lateral_m - half_width_m) for forward_m, lateral_m in left_boundary
            )

        elif right_boundary:
            half_width_m = self._resolve_lane_width(timestamp) / 2.0
            centreline = tuple(
                (forward_m, lateral_m + half_width_m) for forward_m, lateral_m in right_boundary
            )

        detected_sides = int(bool(left_boundary)) + int(bool(right_boundary))
        confidence = min(
            pixel_boundaries.confidence,
            detected_sides / 2.0,
            geometry_confidence,
        )

        if not centreline:
            confidence = 0.0

        return LaneResult(
            left_boundary=left_boundary,
            right_boundary=right_boundary,
            centreline=centreline,
            lateral_offset_m=lateral_offset(centreline) if confidence > 0.0 else None,
            heading_error_rad=None,
            confidence=float(confidence),
        )
