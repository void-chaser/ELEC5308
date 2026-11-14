"""Convert lane-segmentation probabilities into ego-lane pixel boundaries."""

from __future__ import annotations

from dataclasses import dataclass, field
from itertools import product
from math import ceil

import cv2
import numpy as np
from numpy.polynomial import Polynomial

PixelPoint = tuple[float, float]
MINIMUM_PAIRED_SPAN_RATIO = 0.08


@dataclass(frozen=True, slots=True)
class PixelLaneBoundaries:
    """Left and right ego-lane boundaries expressed as image ``(x, y)`` points."""

    left_boundary: tuple[PixelPoint, ...] = field(default_factory=tuple)
    right_boundary: tuple[PixelPoint, ...] = field(default_factory=tuple)
    confidence: float = 0.0

    def __post_init__(self) -> None:
        if not np.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be finite and between 0 and 1")


class LaneMaskPostProcessor:
    """Track the ego-lane markings from the image bottom towards the horizon.

    The vehicle is assumed to begin between the closest lane markings on
    either side of the image centre.  Once initialised, each boundary is
    matched by spatial continuity, so a curved marking may cross the image
    centre without being reclassified as the opposite boundary.
    """

    def __init__(
        self,
        *,
        threshold: float = 0.5,
        roi_top_ratio: float = 0.45,
        sample_count: int = 18,
        band_half_height: int = 2,
        minimum_band_support: int = 2,
        maximum_jump_ratio: float = 0.12,
        minimum_boundary_points: int = 3,
        output_point_count: int = 8,
        vertical_close_kernel: int = 5,
    ) -> None:
        if not np.isfinite(threshold) or not 0.0 <= threshold <= 1.0:
            raise ValueError("threshold must be finite and between 0 and 1")
        if not np.isfinite(roi_top_ratio) or not 0.0 <= roi_top_ratio < 1.0:
            raise ValueError("roi_top_ratio must be finite and within [0, 1)")
        if sample_count < 2:
            raise ValueError("sample_count must be at least 2")
        if band_half_height < 0:
            raise ValueError("band_half_height must be non-negative")
        if minimum_band_support < 1:
            raise ValueError("minimum_band_support must be at least 1")
        if not np.isfinite(maximum_jump_ratio) or maximum_jump_ratio <= 0.0:
            raise ValueError("maximum_jump_ratio must be finite and positive")
        if minimum_boundary_points < 2:
            raise ValueError("minimum_boundary_points must be at least 2")
        if output_point_count < 2:
            raise ValueError("output_point_count must be at least 2")
        if vertical_close_kernel < 1 or vertical_close_kernel % 2 == 0:
            raise ValueError("vertical_close_kernel must be a positive odd integer")

        self.threshold = threshold
        self.roi_top_ratio = roi_top_ratio
        self.sample_count = sample_count
        self.band_half_height = band_half_height
        self.minimum_band_support = minimum_band_support
        self.maximum_jump_ratio = maximum_jump_ratio
        self.minimum_boundary_points = minimum_boundary_points
        self.output_point_count = output_point_count
        self.vertical_close_kernel = vertical_close_kernel

    @staticmethod
    def _validate_probability_map(probability_map: np.ndarray) -> None:
        """Reject malformed probability maps before post-processing."""
        if not isinstance(probability_map, np.ndarray):
            raise TypeError("probability_map must be a numpy array")
        if probability_map.ndim != 2:
            raise ValueError("probability_map must be two-dimensional")
        if probability_map.size == 0:
            raise ValueError("probability_map must not be empty")
        if not np.issubdtype(probability_map.dtype, np.number):
            raise TypeError("probability_map must contain numeric values")
        if not np.all(np.isfinite(probability_map)):
            raise ValueError("probability_map must contain only finite values")
        if np.any(probability_map < 0.0) or np.any(probability_map > 1.0):
            raise ValueError("probability_map values must be between 0 and 1")

    def _prepare_mask(self, probability_map: np.ndarray) -> np.ndarray:
        """Threshold probabilities, limit the ROI, and close small vertical gaps."""
        height = probability_map.shape[0]
        roi_top = round(height * self.roi_top_ratio)

        mask = (probability_map >= self.threshold).astype(np.uint8)
        mask[:roi_top] = 0

        kernel = np.ones((self.vertical_close_kernel, 1), dtype=np.uint8)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    def _candidate_centres(
        self,
        probability_map: np.ndarray,
        mask: np.ndarray,
        y_coordinate: int,
    ) -> tuple[float, ...]:
        """Return probability-weighted centres of active horizontal runs."""
        height, width = mask.shape
        y_start = max(0, y_coordinate - self.band_half_height)
        y_stop = min(height, y_coordinate + self.band_half_height + 1)

        support = mask[y_start:y_stop].sum(axis=0)
        active_indices = np.flatnonzero(support >= self.minimum_band_support)

        if active_indices.size == 0:
            return ()

        split_indices = np.flatnonzero(np.diff(active_indices) > 1) + 1
        runs = np.split(active_indices, split_indices)
        column_scores = probability_map[y_start:y_stop].sum(axis=0)

        centres: list[float] = []

        for run in runs:
            weights = column_scores[run]
            weight_sum = float(weights.sum())

            if weight_sum > 0.0:
                centre = float(np.average(run, weights=weights))
            else:
                centre = float(np.mean(run))

            if 0.0 <= centre < width:
                centres.append(centre)

        return tuple(centres)

    @staticmethod
    def _predict_x(track: list[PixelPoint], y_coordinate: float) -> float:
        """Predict the next horizontal coordinate from recent track motion."""
        if len(track) < 2:
            return track[-1][0]

        previous_x, previous_y = track[-2]
        current_x, current_y = track[-1]
        y_delta = current_y - previous_y

        if abs(y_delta) < 1.0e-6:
            return current_x

        slope = (current_x - previous_x) / y_delta
        return current_x + slope * (y_coordinate - current_y)

    def _candidate_options(
        self,
        track: list[PixelPoint],
        candidates: tuple[float, ...],
        *,
        side: str,
        image_centre_x: float,
        y_coordinate: float,
        row_step: float,
        image_width: int,
    ) -> tuple[tuple[int | None, float], ...]:
        """Return candidate indices and matching costs for one boundary."""
        if not track:
            if side == "left":
                valid = [
                    (index, image_centre_x - candidate)
                    for index, candidate in enumerate(candidates)
                    if candidate < image_centre_x
                ]
            else:
                valid = [
                    (index, candidate - image_centre_x)
                    for index, candidate in enumerate(candidates)
                    if candidate > image_centre_x
                ]

            return ((None, float(image_width)), *valid)

        prediction = self._predict_x(track, y_coordinate)
        vertical_gap = abs(y_coordinate - track[-1][1])
        gap_factor = min(
            2.0,
            max(1.0, vertical_gap / max(row_step, 1.0)),
        )
        maximum_jump = image_width * self.maximum_jump_ratio * gap_factor

        valid = [
            (index, abs(candidate - prediction))
            for index, candidate in enumerate(candidates)
            if abs(candidate - prediction) <= maximum_jump
        ]

        return ((None, maximum_jump + 1.0), *valid)

    def _match_candidates(
        self,
        left_track: list[PixelPoint],
        right_track: list[PixelPoint],
        candidates: tuple[float, ...],
        *,
        y_coordinate: float,
        row_step: float,
        image_width: int,
    ) -> tuple[float | None, float | None]:
        """Select a distinct, correctly ordered candidate for each boundary."""
        image_centre_x = (image_width - 1) / 2.0
        left_options = self._candidate_options(
            left_track,
            candidates,
            side="left",
            image_centre_x=image_centre_x,
            y_coordinate=y_coordinate,
            row_step=row_step,
            image_width=image_width,
        )
        right_options = self._candidate_options(
            right_track,
            candidates,
            side="right",
            image_centre_x=image_centre_x,
            y_coordinate=y_coordinate,
            row_step=row_step,
            image_width=image_width,
        )

        best_match: tuple[int | None, int | None] = (None, None)
        best_cost = float("inf")

        for (left_index, left_cost), (right_index, right_cost) in product(
            left_options,
            right_options,
        ):
            if left_index is not None and left_index == right_index:
                continue
            if (
                left_index is not None
                and right_index is not None
                and candidates[left_index] >= candidates[right_index]
            ):
                continue

            cost = left_cost + right_cost

            if cost < best_cost:
                best_cost = cost
                best_match = (left_index, right_index)

        left_index, right_index = best_match
        left_x = candidates[left_index] if left_index is not None else None
        right_x = candidates[right_index] if right_index is not None else None
        return left_x, right_x

    def _fit_boundary(
        self,
        track: list[PixelPoint],
        *,
        image_width: int,
    ) -> tuple[PixelPoint, ...]:
        """Fit a smooth quadratic boundary over the observed vertical range."""
        if len(track) < self.minimum_boundary_points:
            return ()

        x_values = np.asarray([point[0] for point in track], dtype=float)
        y_values = np.asarray([point[1] for point in track], dtype=float)

        if np.ptp(y_values) <= 1.0:
            return ()

        degree = min(2, len(track) - 1)

        try:
            model = Polynomial.fit(y_values, x_values, deg=degree)
        except (FloatingPointError, np.linalg.LinAlgError, ValueError):
            return ()

        fitted_at_observations = np.asarray(model(y_values), dtype=float)
        residuals = np.abs(x_values - fitted_at_observations)
        median_residual = float(np.median(residuals))
        inlier_limit = max(3.0, median_residual * 3.0)
        inliers = residuals <= inlier_limit

        if int(inliers.sum()) >= self.minimum_boundary_points and not np.all(inliers):
            refined_degree = min(2, int(inliers.sum()) - 1)

            try:
                model = Polynomial.fit(
                    y_values[inliers],
                    x_values[inliers],
                    deg=refined_degree,
                )
            except (FloatingPointError, np.linalg.LinAlgError, ValueError):
                return ()

            y_values = y_values[inliers]

        sample_y = np.linspace(
            float(np.max(y_values)),
            float(np.min(y_values)),
            num=self.output_point_count,
        )
        sample_x = np.asarray(model(sample_y), dtype=float)

        if not np.all(np.isfinite(sample_x)):
            return ()
        if np.any(sample_x < 0.0) or np.any(sample_x >= image_width):
            return ()

        return tuple(
            (float(x_coordinate), float(y_coordinate))
            for x_coordinate, y_coordinate in zip(sample_x, sample_y, strict=True)
        )

    @staticmethod
    def _track_strength(track: list[PixelPoint]) -> tuple[int, float, float]:
        """Rank a track by support, vertical span, then proximity to the vehicle."""
        if not track:
            return (0, 0.0, 0.0)

        y_values = [point[1] for point in track]
        return (
            len(track),
            float(max(y_values) - min(y_values)),
            float(max(y_values)),
        )

    def _drop_weakly_paired_boundary(
        self,
        left_track: list[PixelPoint],
        right_track: list[PixelPoint],
        left_boundary: tuple[PixelPoint, ...],
        right_boundary: tuple[PixelPoint, ...],
        *,
        image_height: int,
    ) -> tuple[tuple[PixelPoint, ...], tuple[PixelPoint, ...]]:
        """Reject one side when two tracks barely overlap in the image vertically."""
        if not left_boundary or not right_boundary:
            return left_boundary, right_boundary

        left_y = [point[1] for point in left_boundary]
        right_y = [point[1] for point in right_boundary]
        paired_span = max(
            0.0,
            min(max(left_y), max(right_y)) - max(min(left_y), min(right_y)),
        )

        if paired_span >= image_height * MINIMUM_PAIRED_SPAN_RATIO:
            return left_boundary, right_boundary

        if self._track_strength(left_track) >= self._track_strength(right_track):
            return left_boundary, ()

        return (), right_boundary

    def extract(self, probability_map: np.ndarray) -> PixelLaneBoundaries:
        """Extract smooth left and right ego-lane boundaries from probabilities."""
        self._validate_probability_map(probability_map)

        height, width = probability_map.shape
        mask = self._prepare_mask(probability_map)
        roi_top = round(height * self.roi_top_ratio)
        sample_rows = (
            np.linspace(
                height - 1,
                roi_top,
                num=self.sample_count,
            )
            .round()
            .astype(int)
        )
        row_step = max(1.0, float(height - 1 - roi_top) / (self.sample_count - 1))

        left_track: list[PixelPoint] = []
        right_track: list[PixelPoint] = []

        for y_coordinate in sample_rows:
            candidates = self._candidate_centres(
                probability_map,
                mask,
                int(y_coordinate),
            )
            left_x, right_x = self._match_candidates(
                left_track,
                right_track,
                candidates,
                y_coordinate=float(y_coordinate),
                row_step=row_step,
                image_width=width,
            )

            if left_x is not None:
                left_track.append((left_x, float(y_coordinate)))
            if right_x is not None:
                right_track.append((right_x, float(y_coordinate)))

        left_boundary = self._fit_boundary(left_track, image_width=width)
        right_boundary = self._fit_boundary(right_track, image_width=width)
        left_boundary, right_boundary = self._drop_weakly_paired_boundary(
            left_track,
            right_track,
            left_boundary,
            right_boundary,
            image_height=height,
        )

        support_target = max(
            self.minimum_boundary_points,
            ceil(self.sample_count * 0.35),
        )
        left_quality = min(1.0, len(left_track) / support_target) if left_boundary else 0.0
        right_quality = min(1.0, len(right_track) / support_target) if right_boundary else 0.0
        confidence = float((left_quality + right_quality) / 2.0)

        return PixelLaneBoundaries(
            left_boundary=left_boundary,
            right_boundary=right_boundary,
            confidence=confidence,
        )
