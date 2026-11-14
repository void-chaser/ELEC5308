"""Monocular apparent-size distance estimation for traffic signs."""

from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core.types import TrafficCondition


class TrafficSignDistanceEstimator:
    """Estimate sign distance from apparent image width."""

    def __init__(
        self,
        *,
        horizontal_fov_rad: float,
        sign_width_m: float,
        forward_offset_m: float = 0.0,
    ) -> None:
        if (
            not math.isfinite(horizontal_fov_rad)
            or not 0.0 < horizontal_fov_rad < math.pi
        ):
            raise ValueError(
                "horizontal_fov_rad must be finite and within (0, pi)"
            )

        if not math.isfinite(sign_width_m) or sign_width_m <= 0:
            raise ValueError(
                "sign_width_m must be finite and positive"
            )

        if not math.isfinite(forward_offset_m) or forward_offset_m < 0.0:
            raise ValueError(
                "forward_offset_m must be finite and non-negative"
            )

        self.horizontal_fov_rad = float(horizontal_fov_rad)
        self.sign_width_m = float(sign_width_m)
        #: Added to every estimate so the returned distance is measured from
        #: the vehicle origin, not from the camera optical centre. The demo
        #: passes camera_geometry.CAMERA_FORWARD_OFFSET_M (1.72 m).
        self.forward_offset_m = float(forward_offset_m)

    def estimate(
        self,
        condition: TrafficCondition,
        *,
        image_width_px: int,
    ) -> TrafficCondition:
        """Return the condition with an apparent-size distance estimate."""

        if image_width_px <= 0:
            raise ValueError("image_width_px must be positive")

        if condition.bounding_box is None:
            raise ValueError(
                "traffic condition requires a bounding_box"
            )

        x_min, _, x_max, _ = condition.bounding_box

        if not all(
            math.isfinite(value)
            for value in condition.bounding_box
        ):
            raise ValueError(
                "bounding_box values must be finite"
            )

        bounding_box_width_px = x_max - x_min

        if bounding_box_width_px <= 0:
            raise ValueError(
                "bounding_box width must be positive"
            )

        focal_length_px = image_width_px / (
            2.0 * math.tan(self.horizontal_fov_rad / 2.0)
        )

        camera_distance_m = (
            focal_length_px
            * self.sign_width_m
            / bounding_box_width_px
        )

        # The apparent-size estimate is a distance from the camera optical
        # centre; the planner and every other metric field use the vehicle
        # origin, so the forward offset is added exactly once, here.
        distance_m = camera_distance_m + self.forward_offset_m

        return replace(
            condition,
            distance_m=float(distance_m),
        )