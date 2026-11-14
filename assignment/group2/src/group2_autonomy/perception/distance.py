"""Lightweight monocular distance estimation for detected road objects."""

from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core.types import Detection

#: A bounding box whose bottom edge sits on (or within this many rows of) the
#: last image row cannot certify a visible ground contact. One row of quantisation
#: changes the reconstructed depth by about 1 % at the near limit, and the true
#: contact of anything nearer than camera_height / tan(vertical_fov / 2) is below
#: the frame, so the last row is exactly the boundary that must not be trusted.
GROUND_CONTACT_ROW_TOLERANCE_PX = 1


class GroundPlaneDistanceEstimator:
    """Estimate object distance using a flat-ground camera model.

    The bottom centre of a detection bounding box is treated as the
    approximate ground-contact point of the detected object.

    Positive camera pitch means the camera is tilted downward.

    Depth is reconstructed from the camera optical centre. When
    camera_forward_offset_m is greater than zero the reported distance is
    expressed in the vehicle frame, i.e. as a ground distance from the vehicle
    origin along the heading axis, which is the frame the planned local path
    uses.

    The bbox bottom edge is the only ground-contact evidence, so a detection
    whose bottom edge reaches the last image row is flagged with
    ground_contact_visible=False: its reported distance saturates at
    camera_height / tan(vertical_fov / 2) + camera_forward_offset_m and is an
    upper bound, not a measurement. Left/right image truncation is reported on
    truncated_left / truncated_right for diagnostics only.
    """

    def __init__(
        self,
        *,
        camera_height_m: float,
        vertical_fov_rad: float,
        horizontal_fov_rad: float | None = None,
        camera_pitch_rad: float = 0.0,
        camera_forward_offset_m: float = 0.0,
    ) -> None:
        if not math.isfinite(camera_height_m):
            raise ValueError("camera_height_m must be finite")

        if camera_height_m <= 0:
            raise ValueError("camera_height_m must be positive")

        if not math.isfinite(vertical_fov_rad):
            raise ValueError("vertical_fov_rad must be finite")

        if not 0 < vertical_fov_rad < math.pi:
            raise ValueError(
                "vertical_fov_rad must be between 0 and pi"
            )

        if not math.isfinite(camera_pitch_rad):
            raise ValueError(
                "camera_pitch_rad must be finite"
            )

        if not math.isfinite(camera_forward_offset_m) or camera_forward_offset_m < 0:
            raise ValueError(
                "camera_forward_offset_m must be finite and non-negative"
            )

        if horizontal_fov_rad is not None:
            if not math.isfinite(horizontal_fov_rad):
                raise ValueError("horizontal_fov_rad must be finite")
            if not 0 < horizontal_fov_rad < math.pi:
                raise ValueError(
                    "horizontal_fov_rad must be between 0 and pi"
                )

        self.camera_height_m = float(camera_height_m)
        self.vertical_fov_rad = float(vertical_fov_rad)
        self.horizontal_fov_rad = (
            None
            if horizontal_fov_rad is None
            else float(horizontal_fov_rad)
        )
        self.camera_pitch_rad = float(camera_pitch_rad)
        # Forward translation between the camera optical centre and the origin
        # of the vehicle/planning frame. The ground-plane model below measures
        # depth from the camera, so this offset is what turns that number into a
        # coordinate of the ego frame that planners index their paths with.
        self.camera_forward_offset_m = float(camera_forward_offset_m)

    def estimate(
        self,
        detection: Detection,
        *,
        image_height_px: int,
        image_width_px: int | None = None,
    ) -> Detection:
        """Return a detection with an estimated ground distance."""

        if image_height_px <= 0:
            raise ValueError("image_height_px must be positive")

        if image_width_px is not None and image_width_px <= 0:
            raise ValueError("image_width_px must be positive")

        _, _, _, y_max = detection.bounding_box

        focal_length_y_px = image_height_px / (
            2.0 * math.tan(self.vertical_fov_rad / 2.0)
        )

        principal_y_px = image_height_px / 2.0
        pixel_offset_y = y_max - principal_y_px

        image_angle_rad = math.atan2(
            pixel_offset_y,
            focal_length_y_px,
        )

        ground_angle_rad = (
            self.camera_pitch_rad + image_angle_rad
        )

        # The object must lie below the horizon and the viewing ray
        # must intersect the ground in front of the camera.
        if (
            not math.isfinite(ground_angle_rad)
            or not 0 < ground_angle_rad < math.pi / 2.0
        ):
            return replace(
                detection,
                distance_m=None,
                lateral_bounds_m=None,
            )

        # Ground depth measured from the camera optical centre. The lateral
        # extents below are a property of that projection, so they must be
        # scaled with the camera depth, not with the vehicle-frame distance.
        camera_depth_m = (
            self.camera_height_m
            / math.tan(ground_angle_rad)
        )

        distance_m = camera_depth_m + self.camera_forward_offset_m

        # Never propagate an invalid metric distance downstream.
        if not math.isfinite(distance_m) or distance_m <= 0:
            return replace(
                detection,
                distance_m=None,
                lateral_bounds_m=None,
            )

        lateral_bounds_m: tuple[float, float] | None = None
        if (
            self.horizontal_fov_rad is not None
            and image_width_px is not None
        ):
            x_min, _, x_max, _ = detection.bounding_box
            focal_length_x_px = image_width_px / (
                2.0 * math.tan(self.horizontal_fov_rad / 2.0)
            )
            principal_x_px = image_width_px / 2.0

            lateral_at_left_edge_m = camera_depth_m * (
                principal_x_px - x_min
            ) / focal_length_x_px
            lateral_at_right_edge_m = camera_depth_m * (
                principal_x_px - x_max
            ) / focal_length_x_px
            lateral_bounds_m = (
                min(lateral_at_left_edge_m, lateral_at_right_edge_m),
                max(lateral_at_left_edge_m, lateral_at_right_edge_m),
            )

        # Near-field semantics. The bbox bottom edge is the only evidence of the
        # ground contact, so when it reaches the last image row the contact is
        # inside the camera's near blind zone and distance_m becomes an UPPER
        # BOUND (see Detection in core/types.py). The horizontal truncation flags
        # are diagnostics: a clipped column makes the observed lateral extent a
        # fragment whose inner edge is biased toward the ego axis.
        ground_contact_visible = bool(y_max < image_height_px - GROUND_CONTACT_ROW_TOLERANCE_PX)
        truncated_left = None
        truncated_right = None
        if image_width_px is not None:
            x_min, _, x_max, _ = detection.bounding_box
            truncated_left = bool(x_min <= 0.0)
            truncated_right = bool(x_max >= image_width_px - 1)

        return replace(
            detection,
            distance_m=distance_m,
            lateral_bounds_m=lateral_bounds_m,
            ground_contact_visible=ground_contact_visible,
            truncated_left=truncated_left,
            truncated_right=truncated_right,
        )
