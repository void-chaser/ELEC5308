"""Baseline drivable-area semantic segmentation."""

from __future__ import annotations

import cv2
import numpy as np

from group2_autonomy.core.types import ImageFrame, SegmentationResult


class DrivableAreaSegmenter:
    """Create a simple drivable-area mask using classical image processing."""

    BACKGROUND_CLASS = 0
    DRIVABLE_CLASS = 1

    def __init__(
        self,
        *,
        roi_top_ratio: float = 0.55,
        saturation_threshold: int = 80,
        value_low: int = 40,
        value_high: int = 220,
    ) -> None:
        self.roi_top_ratio = roi_top_ratio
        self.saturation_threshold = saturation_threshold
        self.value_low = value_low
        self.value_high = value_high

    def segment(self, frame: ImageFrame) -> SegmentationResult:
        """Segment the approximate drivable road region from one RGB frame."""

        image = frame.image
        height, width = image.shape[:2]

        hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)

        saturation = hsv[:, :, 1]
        value = hsv[:, :, 2]

        road_candidate = (
            (saturation <= self.saturation_threshold)
            & (value >= self.value_low)
            & (value <= self.value_high)
        )

        mask = np.zeros((height, width), dtype=np.uint8)

        roi_mask = np.zeros((height, width), dtype=np.uint8)

        polygon = np.array(
            [
                [
                    (0, height),
                    (int(width * 0.30), int(height * self.roi_top_ratio)),
                    (int(width * 0.70), int(height * self.roi_top_ratio)),
                    (width, height),
                ]
            ],
            dtype=np.int32,
        )

        cv2.fillPoly(roi_mask, polygon, 1)

        mask[
            road_candidate & (roi_mask == 1)
        ] = self.DRIVABLE_CLASS

        kernel = np.ones((5, 5), dtype=np.uint8)

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel,
        )

        return SegmentationResult(
            mask=mask,
            class_mapping={
                self.BACKGROUND_CLASS: "background",
                self.DRIVABLE_CLASS: "drivable_area",
            },
            timestamp=frame.timestamp,
        )