"""Baseline lane detection using classical OpenCV methods."""

from __future__ import annotations

import math
import warnings
from itertools import pairwise

import cv2
import numpy as np
from numpy.exceptions import RankWarning
from numpy.polynomial import Polynomial

from group2_autonomy.core.types import ImageFrame, LaneResult

from .lane_offset import lateral_offset


class LaneDetector:
    """Detect approximate left and right lane boundaries from an RGB image."""

    def __init__(
        self,
        *,
        canny_low: int = 50,
        canny_high: int = 150,
        hough_threshold: int = 30,
        min_line_length: int = 30,
        max_line_gap: int = 40,
        lane_width_m: float = 3.5,
    ) -> None:
        self.canny_low = canny_low
        self.canny_high = canny_high
        self.hough_threshold = hough_threshold
        self.min_line_length = min_line_length
        self.max_line_gap = max_line_gap

        if not np.isfinite(lane_width_m) or lane_width_m <= 0.0:
            raise ValueError("lane_width_m must be finite and greater than zero")

        self.lane_width_m = lane_width_m
        # Keep the last reliable lane briefly so a single bad frame
        # does not immediately remove the driving path.
        self._previous_centreline: tuple[tuple[float, float], ...] = ()
        self._previous_left_boundary: tuple[tuple[float, float], ...] = ()
        self._previous_right_boundary: tuple[tuple[float, float], ...] = ()
        self._missed_lane_frames = 0
        self._max_missed_lane_frames = 3

    def _clear_lane_cache(self) -> None:
        """Clear previously cached lane geometry."""
        self._previous_centreline = ()
        self._previous_left_boundary = ()
        self._previous_right_boundary = ()

    def _record_lane_miss(self) -> None:
        """Record one unusable frame and expire stale cached lane geometry."""
        self._missed_lane_frames += 1

        if self._missed_lane_frames > self._max_missed_lane_frames:
            self._clear_lane_cache()

    @staticmethod
    def _pixel_to_local_ground(
        point: tuple[float, float],
        *,
        image_width: int,
        image_height: int,
        horizontal_fov_rad: float,
        vertical_fov_rad: float,
        camera_height_m: float,
        camera_pitch_rad: float,
        camera_forward_offset_m: float = 0.0,
    ) -> tuple[float, float] | None:
        """Project one image pixel onto the flat ground plane.

        Coordinate convention:
        - Output is (forward_m, lateral_m) in the VEHICLE frame.
        - forward_m > 0 is in front of the vehicle origin (rear axle).
        - lateral_m > 0 is to the vehicle/image left.
        - lateral_m < 0 is to the vehicle/image right.
        - camera_pitch_rad > 0 means the camera is pitched downward.
        - camera_forward_offset_m is the forward distance from the vehicle
          origin to the camera optical centre. The ray/ground intersection is
          measured from the camera, so applying it is a pure translation along
          the heading axis: forward_m += offset, lateral_m unchanged. The
          default 0.0 reproduces the original camera-origin output exactly, so
          adapters that do not publish the offset keep their old geometry.
        """

        u, v = point

        focal_x_px = image_width / (2.0 * math.tan(horizontal_fov_rad / 2.0))
        focal_y_px = image_height / (2.0 * math.tan(vertical_fov_rad / 2.0))

        principal_x_px = image_width / 2.0
        principal_y_px = image_height / 2.0

        # Camera-frame ray:
        # x = forward, y = left, z = up.
        ray_forward = 1.0
        ray_lateral = (principal_x_px - u) / focal_x_px
        ray_up = -(v - principal_y_px) / focal_y_px

        # Rotate the complete camera ray into the vehicle frame.
        # Positive pitch means the camera points downward.
        cos_pitch = math.cos(camera_pitch_rad)
        sin_pitch = math.sin(camera_pitch_rad)

        vehicle_forward = cos_pitch * ray_forward + sin_pitch * ray_up
        vehicle_lateral = ray_lateral
        vehicle_up = -sin_pitch * ray_forward + cos_pitch * ray_up

        # The ray must point downward to intersect the ground in front
        # of the camera.
        if vehicle_up >= 0.0:
            return None

        scale = -camera_height_m / vehicle_up

        if scale <= 0.0:
            return None

        # Pure translation from the camera optical centre to the vehicle
        # origin. Lateral is unaffected: the offset has no lateral component.
        forward_m = scale * vehicle_forward + float(camera_forward_offset_m)
        lateral_m = scale * vehicle_lateral

        if forward_m <= 0.0:
            return None

        if not (math.isfinite(forward_m) and math.isfinite(lateral_m)):
            return None

        # Reject implausibly distant projected points.
        if forward_m > 30.0:
            return None

        if abs(lateral_m) > 8.0:
            return None

        return (
            float(forward_m),
            float(lateral_m),
        )

    @staticmethod
    def _get_projection_metadata(
        frame: ImageFrame,
    ) -> tuple[float, float, float, float, float] | None:
        """Return perspective camera metadata needed for ground projection.

        The tuple is (horizontal_fov_rad, vertical_fov_rad, camera_height_m,
        camera_pitch_rad, camera_forward_offset_m). The last element is the
        forward distance from the vehicle origin to the camera optical centre;
        it defaults to 0.0 when an adapter does not publish it, so every
        perspective producer returns vehicle-frame ground coordinates.
        """

        camera_info = frame.camera_info
        if camera_info is None:
            return None

        if camera_info.get("projection_model") != "perspective":
            return None

        horizontal_fov_rad = camera_info.get("horizontal_fov_rad")
        vertical_fov_rad = camera_info.get("vertical_fov_rad")
        camera_height_m = camera_info.get("camera_height_m")
        camera_pitch_rad = camera_info.get("camera_pitch_rad")
        camera_forward_offset_m = camera_info.get("camera_forward_offset_m", 0.0)

        values = (
            horizontal_fov_rad,
            vertical_fov_rad,
            camera_height_m,
            camera_pitch_rad,
            camera_forward_offset_m,
        )

        if not all(
            isinstance(value, (int, float)) and not isinstance(value, bool) for value in values
        ):
            return None

        horizontal_fov_rad = float(horizontal_fov_rad)
        vertical_fov_rad = float(vertical_fov_rad)
        camera_height_m = float(camera_height_m)
        camera_pitch_rad = float(camera_pitch_rad)
        camera_forward_offset_m = float(camera_forward_offset_m)

        if not all(
            math.isfinite(value)
            for value in (
                horizontal_fov_rad,
                vertical_fov_rad,
                camera_height_m,
                camera_pitch_rad,
                camera_forward_offset_m,
            )
        ):
            return None

        if not 0.0 < horizontal_fov_rad < math.pi:
            return None

        if not 0.0 < vertical_fov_rad < math.pi:
            return None

        if camera_height_m <= 0.0:
            return None

        if camera_forward_offset_m < 0.0:
            return None

        return (
            horizontal_fov_rad,
            vertical_fov_rad,
            camera_height_m,
            camera_pitch_rad,
            camera_forward_offset_m,
        )

    @classmethod
    def _project_points_to_local(
        cls,
        points: tuple[tuple[float, float], ...],
        *,
        image_width: int,
        image_height: int,
        horizontal_fov_rad: float,
        vertical_fov_rad: float,
        camera_height_m: float,
        camera_pitch_rad: float,
        camera_forward_offset_m: float = 0.0,
    ) -> tuple[tuple[float, float], ...]:
        """Project image-space lane points into vehicle-frame ground coordinates."""

        projected_points: list[tuple[float, float]] = []

        for point in points:
            projected = cls._pixel_to_local_ground(
                point,
                image_width=image_width,
                image_height=image_height,
                horizontal_fov_rad=horizontal_fov_rad,
                vertical_fov_rad=vertical_fov_rad,
                camera_height_m=camera_height_m,
                camera_pitch_rad=camera_pitch_rad,
                camera_forward_offset_m=camera_forward_offset_m,
            )

            if projected is not None:
                projected_points.append(projected)

        return tuple(projected_points)

    def detect(self, frame: ImageFrame) -> LaneResult:
        """Detect lane geometry from one camera frame."""

        image = frame.image
        height, width = image.shape[:2]

        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)

        # Improve local contrast so lane markings remain visible
        # when part of the road is under shadow.
        clahe = cv2.createCLAHE(
            clipLimit=2.0,
            tileGridSize=(8, 8),
        )
        enhanced = clahe.apply(gray)

        blurred = cv2.GaussianBlur(enhanced, (5, 5), 0)

        edges = cv2.Canny(
            blurred,
            self.canny_low,
            self.canny_high,
        )

        roi_mask = np.zeros_like(edges)

        polygon = np.array(
            [
                [
                    (0, height),
                    (int(width * 0.25), int(height * 0.55)),
                    (int(width * 0.75), int(height * 0.55)),
                    (width, height),
                ]
            ],
            dtype=np.int32,
        )

        cv2.fillPoly(roi_mask, polygon, 255)
        cropped_edges = cv2.bitwise_and(edges, roi_mask)

        lines = cv2.HoughLinesP(
            cropped_edges,
            rho=1,
            theta=np.pi / 180,
            threshold=self.hough_threshold,
            minLineLength=self.min_line_length,
            maxLineGap=self.max_line_gap,
        )

        left_lines: list[tuple[int, int, int, int]] = []
        right_lines: list[tuple[int, int, int, int]] = []

        if lines is not None:
            for line in lines:
                segment = np.asarray(line).reshape(-1)

                if segment.size != 4:
                    continue

                x1, y1, x2, y2 = map(int, segment)

                if x2 == x1:
                    continue

                slope = (y2 - y1) / (x2 - x1)

                if abs(slope) < 0.5:
                    continue

                mid_x = (x1 + x2) / 2.0

                if slope < 0 and mid_x < width / 2.0:
                    left_lines.append((x1, y1, x2, y2))
                elif slope > 0 and mid_x > width / 2.0:
                    right_lines.append((x1, y1, x2, y2))

        left_boundary = self._average_line(
            left_lines,
            height,
        )

        right_boundary = self._average_line(
            right_lines,
            height,
        )

        centreline: tuple[tuple[float, float], ...] = ()

        if left_boundary and right_boundary:
            centreline = tuple(
                (
                    (left_point[0] + right_point[0]) / 2.0,
                    (left_point[1] + right_point[1]) / 2.0,
                )
                for left_point, right_point in zip(
                    left_boundary,
                    right_boundary,
                    strict=True,
                )
            )

        projection_metadata = self._get_projection_metadata(frame)

        if projection_metadata is None:
            self._record_lane_miss()

            return LaneResult(
                left_boundary=(),
                right_boundary=(),
                centreline=(),
                lateral_offset_m=None,
                heading_error_rad=None,
                confidence=0.0,
            )

        (
            horizontal_fov_rad,
            vertical_fov_rad,
            camera_height_m,
            camera_pitch_rad,
            camera_forward_offset_m,
        ) = projection_metadata

        left_boundary = self._project_points_to_local(
            left_boundary,
            image_width=width,
            image_height=height,
            horizontal_fov_rad=horizontal_fov_rad,
            vertical_fov_rad=vertical_fov_rad,
            camera_height_m=camera_height_m,
            camera_pitch_rad=camera_pitch_rad,
            camera_forward_offset_m=camera_forward_offset_m,
        )

        right_boundary = self._project_points_to_local(
            right_boundary,
            image_width=width,
            image_height=height,
            horizontal_fov_rad=horizontal_fov_rad,
            vertical_fov_rad=vertical_fov_rad,
            camera_height_m=camera_height_m,
            camera_pitch_rad=camera_pitch_rad,
            camera_forward_offset_m=camera_forward_offset_m,
        )

        centreline = self._project_points_to_local(
            centreline,
            image_width=width,
            image_height=height,
            horizontal_fov_rad=horizontal_fov_rad,
            vertical_fov_rad=vertical_fov_rad,
            camera_height_m=camera_height_m,
            camera_pitch_rad=camera_pitch_rad,
            camera_forward_offset_m=camera_forward_offset_m,
        )

        if len(left_boundary) < 2:
            left_boundary = ()

        if len(right_boundary) < 2:
            right_boundary = ()

        if len(centreline) < 2:
            centreline = ()

        half_lane_width_m = self.lane_width_m / 2.0

        # If only the left boundary is available, estimate the centreline
        # by shifting it to the vehicle/right side.
        if not centreline and left_boundary and not right_boundary:
            centreline = tuple(
                (
                    forward_m,
                    lateral_m - half_lane_width_m,
                )
                for forward_m, lateral_m in left_boundary
            )

        # If only the right boundary is available, estimate the centreline
        # by shifting it to the vehicle/left side.
        elif not centreline and right_boundary and not left_boundary:
            centreline = tuple(
                (
                    forward_m,
                    lateral_m + half_lane_width_m,
                )
                for forward_m, lateral_m in right_boundary
            )

        geometry_valid = True

        if left_boundary and right_boundary:
            paired_count = min(len(left_boundary), len(right_boundary))

            lane_widths = [
                abs(left_boundary[i][1] - right_boundary[i][1]) for i in range(paired_count)
            ]

            if lane_widths:
                average_width = float(np.mean(lane_widths))

                if not (0.5 <= average_width <= 6.0):
                    minimum_support_margin = 2

                    if len(left_lines) >= len(right_lines) + minimum_support_margin:
                        right_boundary = ()
                        centreline = tuple(
                            (
                                forward_m,
                                lateral_m - half_lane_width_m,
                            )
                            for forward_m, lateral_m in left_boundary
                        )
                    elif len(right_lines) >= len(left_lines) + minimum_support_margin:
                        left_boundary = ()
                        centreline = tuple(
                            (
                                forward_m,
                                lateral_m + half_lane_width_m,
                            )
                            for forward_m, lateral_m in right_boundary
                        )
                    else:
                        geometry_valid = False

        if len(centreline) >= 2:
            max_lateral_slope = 1.0
            minimum_forward_step_m = 1.0e-6

            for previous_point, current_point in pairwise(centreline):
                forward_step_m = current_point[0] - previous_point[0]
                lateral_step_m = abs(current_point[1] - previous_point[1])

                if forward_step_m <= minimum_forward_step_m:
                    geometry_valid = False
                    break

                if lateral_step_m / forward_step_m > max_lateral_slope:
                    geometry_valid = False
                    break

        detected_sides = int(bool(left_boundary)) + int(bool(right_boundary))
        confidence = detected_sides / 2.0

        if not geometry_valid:
            confidence = min(confidence, 0.25)

        # Preserve a reliable lane for a few frames when detection
        # is temporarily lost because of shadow, blur, or occlusion.
        current_lane_valid = bool(centreline) and geometry_valid and detected_sides > 0

        if current_lane_valid:
            self._previous_centreline = centreline
            self._previous_left_boundary = left_boundary
            self._previous_right_boundary = right_boundary
            self._missed_lane_frames = 0

        elif self._previous_centreline and self._missed_lane_frames < self._max_missed_lane_frames:
            self._record_lane_miss()

            centreline = self._previous_centreline
            left_boundary = self._previous_left_boundary
            right_boundary = self._previous_right_boundary

            confidence = max(
                0.0,
                0.4 - 0.1 * self._missed_lane_frames,
            )

        else:
            self._record_lane_miss()

        return LaneResult(
            left_boundary=left_boundary,
            right_boundary=right_boundary,
            centreline=centreline,
            lateral_offset_m=lateral_offset(centreline) if current_lane_valid else None,
            heading_error_rad=None,
            confidence=confidence,
        )

    @staticmethod
    def _fit_lane_polynomial(
        y_array: np.ndarray,
        x_array: np.ndarray,
        *,
        maximum_degree: int,
        minimum_y_span: float,
    ) -> Polynomial | None:
        """Fit a numerically stable lane model, reducing degree when needed."""

        finite_mask = np.isfinite(y_array) & np.isfinite(x_array)

        y_array = y_array[finite_mask]
        x_array = x_array[finite_mask]

        if y_array.size < 2:
            return None

        # Collapse repeated independent coordinates so duplicates do not
        # artificially increase the apparent amount of fitting information.
        unique_y, inverse_indices = np.unique(
            y_array,
            return_inverse=True,
        )

        if unique_y.size < 2:
            return None

        y_span = float(np.ptp(unique_y))

        if not math.isfinite(y_span) or y_span <= minimum_y_span:
            return None

        collapsed_x = np.asarray(
            [np.median(x_array[inverse_indices == index]) for index in range(unique_y.size)],
            dtype=float,
        )

        y_midpoint = float((unique_y[0] + unique_y[-1]) / 2.0)
        y_scale = y_span / 2.0
        normalised_y = (unique_y - y_midpoint) / y_scale

        maximum_supported_degree = min(
            maximum_degree,
            int(unique_y.size) - 1,
        )

        for degree in range(
            maximum_supported_degree,
            0,
            -1,
        ):
            vandermonde = np.vander(
                normalised_y,
                N=degree + 1,
            )

            try:
                condition_number = float(np.linalg.cond(vandermonde))
            except np.linalg.LinAlgError:
                continue

            if not math.isfinite(condition_number) or condition_number > 1.0e8:
                continue

            try:
                with warnings.catch_warnings():
                    warnings.simplefilter(
                        "error",
                        RankWarning,
                    )

                    model = Polynomial.fit(
                        unique_y,
                        collapsed_x,
                        deg=degree,
                    )
            except (
                RankWarning,
                np.linalg.LinAlgError,
                FloatingPointError,
                ValueError,
            ):
                continue

            fitted_x = np.asarray(
                model(unique_y),
                dtype=float,
            )

            if np.all(np.isfinite(fitted_x)):
                return model

        return None

    @staticmethod
    def _average_line(
        lines: list[tuple[int, int, int, int]],
        image_height: int,
    ) -> tuple[tuple[float, float], ...]:
        """Fit detected line segments into a multi-point lane boundary."""

        if not lines:
            return ()

        x_values: list[int] = []
        y_values: list[int] = []

        for x1, y1, x2, y2 in lines:
            x_values.extend((x1, x2))
            y_values.extend((y1, y2))

        y_array = np.asarray(
            y_values,
            dtype=float,
        )
        x_array = np.asarray(
            x_values,
            dtype=float,
        )

        finite_mask = np.isfinite(y_array) & np.isfinite(x_array)

        y_array = y_array[finite_mask]
        x_array = x_array[finite_mask]

        if y_array.size < 2:
            return ()

        # A very narrow observation range cannot safely support
        # extrapolation across the complete lane ROI.
        minimum_y_span = max(
            2.0,
            image_height * 0.025,
        )

        fit = LaneDetector._fit_lane_polynomial(
            y_array,
            x_array,
            maximum_degree=2,
            minimum_y_span=minimum_y_span,
        )

        if fit is None:
            return ()

        fitted_x = np.asarray(
            fit(y_array),
            dtype=float,
        )
        residuals = np.abs(x_array - fitted_x)

        # Remove points that are too far from the first fitted curve.
        inlier_mask = residuals < 40.0

        refined_fit = LaneDetector._fit_lane_polynomial(
            y_array[inlier_mask],
            x_array[inlier_mask],
            maximum_degree=2,
            minimum_y_span=minimum_y_span,
        )

        if refined_fit is None:
            return ()

        y_bottom = float(image_height - 1)
        y_top = float(image_height * 0.6)

        sample_y = np.linspace(
            y_bottom,
            y_top,
            num=8,
        )
        sample_x = np.asarray(
            refined_fit(sample_y),
            dtype=float,
        )

        if not np.all(np.isfinite(sample_x)):
            return ()

        return tuple(
            (float(x), float(y))
            for x, y in zip(
                sample_x,
                sample_y,
                strict=True,
            )
        )
