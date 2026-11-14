"""Regression coverage for the detected-lane lateral offset interface."""

import numpy as np
import pytest

from group2_autonomy.core.types import ImageFrame, LaneResult
from group2_autonomy.perception.lane import LaneDetector
from group2_autonomy.perception.lane_offset import lateral_offset
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline


@pytest.mark.parametrize("offset", [-0.75, 0.0, 0.75])
def test_offset_uses_nearest_sample_in_metres_positive_left(offset):
    # Sloping centreline distinguishes nearest sample from extrapolation to x=0.
    assert lateral_offset(((8.0, offset + 0.5), (4.0, offset))) == pytest.approx(offset)


@pytest.mark.parametrize("centreline", [
    (),
    ((4.0, 0.5),),
    ((-1.0, 0.0), (4.0, 0.5)),
    ((4.0, float("nan")), (8.0, 0.5)),
    ((4.0, 0.0), (8.0, float("inf"))),
    ((4.0, 0.0), (float("nan"), 0.5)),
])
def test_unavailable_or_nonfinite_offset_is_none(centreline):
    assert lateral_offset(centreline) is None


def test_pipeline_preserves_detected_lane_offset(sample_image_frame):
    expected = LaneResult(lateral_offset_m=-0.5, confidence=0.5)

    class FixedDetector:
        def detect(self, frame):
            return expected

    result = BaselinePerceptionPipeline(lane_detector=FixedDetector()).process(sample_image_frame)
    assert result.lane_result is expected
    assert result.lane_result.lateral_offset_m == -0.5


def test_missing_calibration_does_not_publish_offset():
    frame = ImageFrame(np.zeros((48, 64, 3), dtype=np.uint8), 0.0, 0)
    result = LaneDetector().detect(frame)
    assert result.lateral_offset_m is None


@pytest.mark.parametrize("offset", [-0.75, 0.0, 0.75])
@pytest.mark.parametrize("observed_side", ["left", "right", "both"])
def test_classical_detector_publishes_current_lane_offset(monkeypatch, offset, observed_side):
    frame = ImageFrame(
        np.zeros((48, 64, 3), dtype=np.uint8), 0.0, 0,
        camera_info={
            "projection_model": "perspective",
            "horizontal_fov_rad": np.pi / 2,
            "vertical_fov_rad": np.pi / 2,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0.0,
        },
    )
    left = ((4.0, offset + 1.75), (8.0, offset + 2.0))
    right = ((4.0, offset - 1.75), (8.0, offset - 1.5))
    centre = ((4.0, offset), (8.0, offset + 0.25))
    projected = iter((
        left if observed_side != "right" else (),
        right if observed_side != "left" else (),
        centre if observed_side == "both" else (),
    ))
    detector = LaneDetector()
    monkeypatch.setattr(detector, "_project_points_to_local", lambda *a, **kw: next(projected))
    result = detector.detect(frame)
    assert result.lateral_offset_m == pytest.approx(offset)
    assert result.centreline == centre
