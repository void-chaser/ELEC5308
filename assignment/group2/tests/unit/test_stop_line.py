"""Synthetic calibrated geometry and stop-line integration regressions."""

import math
from dataclasses import replace

import numpy as np
import pytest

from group2_autonomy.core.types import ImageFrame, LaneResult, PerceptionResult, TrafficCondition
from group2_autonomy.perception.evaluation import result_record
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.stop_line import StopLineDetector


def scene(rows=(72,), columns=(65, 135)):
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    for row in rows:
        image[row : row + 3, columns[0] : columns[1]] = 255
    frame = ImageFrame(
        image,
        0,
        0,
        {
            "projection_model": "perspective",
            "horizontal_fov_rad": math.pi / 2,
            "vertical_fov_rad": math.pi / 2,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0,
        },
    )
    lane = LaneResult(
        left_boundary=((0, 1.75), (30, 1.75)),
        right_boundary=((0, -1.75), (30, -1.75)),
        confidence=0.9,
    )
    return frame, lane


def test_calibrated_stop_line_distance_uses_near_edge():
    frame, lane = scene()
    assert StopLineDetector().detect(frame, lane) == pytest.approx(1.5 * 50 / 24)


@pytest.mark.parametrize("columns", [(5, 40), (90, 110), (0, 200)])
def test_side_lane_narrow_and_clipped_markings_are_rejected(columns):
    frame, lane = scene(columns=columns)
    assert StopLineDetector().detect(frame, lane) is None


@pytest.mark.parametrize("rows", [(), (40,), (72, 82)])
def test_absent_above_horizon_and_crosswalk_are_unknown(rows):
    frame, lane = scene(rows=rows)
    assert StopLineDetector().detect(frame, lane) is None


@pytest.mark.parametrize(
    "lane_change",
    [
        {"confidence": 0.1},
        {"left_boundary": ()},
        {"right_boundary": ()},
        {"left_boundary": ((0, math.nan), (30, 1.75))},
        {"left_boundary": ((0, -2), (30, -2))},
    ],
)
def test_unreliable_lane_does_not_invent_distance(lane_change):
    frame, lane = scene()
    assert StopLineDetector().detect(frame, replace(lane, **lane_change)) is None


@pytest.mark.parametrize(
    "metadata",
    [
        None,
        {},
        {"projection_model": "world_surface"},
        {"projection_model": "perspective", "camera_height_m": math.nan},
    ],
)
def test_missing_or_invalid_calibration(metadata):
    frame, lane = scene()
    frame.camera_info = metadata
    assert StopLineDetector().detect(frame, lane) is None


def test_current_frame_distance_not_cached_with_object_inference():
    frame, lane = scene()

    class Lanes:
        def detect(self, frame):
            return lane

    class Detector:
        def detect(self, frame):
            return ()

    pipeline = BaselinePerceptionPipeline(
        lane_detector=Lanes(), object_detector=Detector(), min_detection_interval_s=1
    )
    result = pipeline.process(frame)
    assert result.stop_line_distance_m == pytest.approx(3.125)
    assert result_record(result, latency_ms=1)["stop_line_distance_m"] == pytest.approx(3.125)
    missing = replace(frame, image=np.zeros_like(frame.image), timestamp=0.1, frame_id=1)
    assert pipeline.process(missing).stop_line_distance_m is None


def test_distance_defaults_preserve_old_interfaces():
    assert PerceptionResult(0).stop_line_distance_m is None
    assert TrafficCondition("traffic_light", "red", 0.9).distance_m is None


@pytest.mark.parametrize("value", [-1, math.nan, math.inf])
def test_invalid_public_distance(value):
    with pytest.raises(ValueError):
        PerceptionResult(0, stop_line_distance_m=value)


def test_projection_beyond_supported_extent_returns_none():
    frame, lane = scene(rows=(51,), columns=(20, 180))
    # Extend boundary coverage to ensure rejection comes from projection, not lane range.
    lane = replace(
        lane, left_boundary=((0, 1.75), (100, 1.75)), right_boundary=((0, -1.75), (100, -1.75))
    )
    # Near edge at row 53 projects to 25m, too narrow to span lane; row 51 at 75m.
    frame.image[:] = 0
    frame.image[50:52, 20:180] = 255
    assert StopLineDetector().detect(frame, lane) is None


@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_invalid_observation_timestamp(value):
    with pytest.raises(ValueError):
        TrafficCondition("traffic_light", "red", 0.9, observed_at=value)
