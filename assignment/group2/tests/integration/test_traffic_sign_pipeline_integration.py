"""Integration tests for optional traffic-sign perception."""

from __future__ import annotations

import math
from dataclasses import replace

import cv2
import numpy as np

from group2_autonomy.core.types import (
    Detection,
    ImageFrame,
    TrafficCondition,
)
from group2_autonomy.perception import traffic_sign_weights
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline


class FakeObjectDetector:
    """Small object detector used without loading real ML weights."""

    def detect(
        self,
        frame: ImageFrame,
    ) -> tuple[Detection, ...]:
        return (
            Detection(
                bounding_box=(100.0, 100.0, 200.0, 360.0),
                class_name="vehicle",
                confidence=0.9,
            ),
        )


class FakeTrafficSignPipeline:
    """Small traffic-sign processor used without loading real CNN weights."""

    def process(
        self,
        image: np.ndarray,
    ) -> tuple[TrafficCondition, ...]:
        return (
            TrafficCondition(
                condition_type="speed_limit",
                state="30",
                confidence=0.95,
                bounding_box=(
                    100.0,
                    50.0,
                    164.0,
                    114.0,
                ),
            ),
        )


def _make_frame() -> ImageFrame:
    """Create one perspective road frame for integration testing."""

    image = np.zeros(
        (480, 640, 3),
        dtype=np.uint8,
    )

    cv2.line(
        image,
        (180, 479),
        (280, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (460, 479),
        (360, 288),
        (255, 255, 255),
        8,
    )

    image[300:480, 120:520] = (120, 120, 120)

    return ImageFrame(
        image=image,
        timestamp=1.0,
        frame_id=1,
        camera_info={
            "width": 640,
            "height": 480,
            "projection_model": "perspective",
            "horizontal_fov_rad": math.pi / 2,
            "vertical_fov_rad": math.pi / 2,
            "camera_height_m": 1.0,
            "camera_pitch_rad": 0.0,
        },
    )


def test_combined_pipeline_preserves_lane_objects_and_traffic_signs() -> None:
    """Enabled traffic-sign perception should coexist with other perception."""

    pipeline = BaselinePerceptionPipeline(
        object_detector=FakeObjectDetector(),
        traffic_sign_pipeline=FakeTrafficSignPipeline(),
        traffic_sign_width_m=0.6,
    )

    frame = _make_frame()
    first = pipeline.process(frame)
    assert first.traffic_conditions[0].condition_type == "unknown_sign"
    for i in range(1, 3):
        result = pipeline.process(replace(frame, timestamp=1.0 + i, frame_id=1 + i))

    assert result.lane_result is not None
    assert result.segmentation_result is not None

    assert len(result.detections) == 1
    assert result.detections[0].class_name == "vehicle"

    assert len(result.traffic_conditions) == 1

    condition = result.traffic_conditions[0]

    assert condition.condition_type == "speed_limit"
    assert condition.state == "30"
    assert condition.distance_m is not None
    assert math.isfinite(condition.distance_m)
    assert condition.distance_m >= 0.0


def test_disabled_traffic_sign_perception_does_not_require_weights(
    monkeypatch,
) -> None:
    """Disabled traffic-sign perception must not attempt to obtain CNN weights."""

    def fail_if_called(*args, **kwargs):
        raise AssertionError(
            "Traffic-sign weights must not be requested when the feature is disabled"
        )

    monkeypatch.setattr(
        traffic_sign_weights,
        "ensure_traffic_sign_weights",
        fail_if_called,
    )

    pipeline = BaselinePerceptionPipeline()

    result = pipeline.process(_make_frame())

    assert result.lane_result is not None
    assert result.segmentation_result is not None
    assert result.traffic_conditions == ()