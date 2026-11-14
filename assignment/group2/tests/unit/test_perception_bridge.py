"""Tests for the Webots perception integration bridge."""

from dataclasses import replace

import pytest
from examples.webots_demo.controllers.group2_demo.perception_bridge import (
    DetectionPerceptionBridge,
)

from group2_autonomy.core import Detection, ImageFrame


class FakeDetector:
    """Minimal object detector used to test the perception bridge."""

    def __init__(self, detection: Detection) -> None:
        self.detection = detection
        self.received_frame: ImageFrame | None = None
        self.call_count = 0

    def detect(self, frame: ImageFrame) -> tuple[Detection, ...]:
        """Record the input frame and return one predefined detection."""
        self.received_frame = frame
        self.call_count += 1
        return (self.detection,)


def test_detection_perception_bridge_wraps_detector_output(
    sample_image_frame: ImageFrame,
    sample_detection: Detection,
) -> None:
    """Detector outputs should be exposed as a core PerceptionResult."""
    detector = FakeDetector(sample_detection)
    perception = DetectionPerceptionBridge(detector)

    result = perception.process(sample_image_frame)

    assert detector.received_frame is sample_image_frame
    assert result.timestamp == sample_image_frame.timestamp
    assert len(result.detections) == 1
    assert result.detections[0].observed_at == sample_image_frame.timestamp
    assert result.detections[0].bounding_box == sample_detection.bounding_box
    assert result.lane_result is None
    assert result.segmentation_result is None
    assert result.traffic_conditions == ()

def test_detection_perception_bridge_reuses_recent_detections(
    sample_image_frame: ImageFrame,
    sample_detection: Detection,
) -> None:
    """Detection results should be reused between scheduled inference calls."""
    detector = FakeDetector(sample_detection)
    perception = DetectionPerceptionBridge(
        detector,
        min_detection_interval_s=1.0,
    )

    first_result = perception.process(sample_image_frame)
    second_frame = replace(sample_image_frame,
                           timestamp=sample_image_frame.timestamp + 0.5,
                           frame_id=sample_image_frame.frame_id + 1)
    second_result = perception.process(second_frame)

    assert detector.call_count == 1
    assert first_result.detections[0].observed_at == sample_image_frame.timestamp
    assert second_result.detections[0].observed_at == sample_image_frame.timestamp
    assert second_result.timestamp == second_frame.timestamp


def test_reused_result_reports_is_fresh_false(
    sample_image_frame: ImageFrame,
    sample_detection: Detection,
) -> None:
    """A cached detection must never look like a current measurement."""
    detector = FakeDetector(sample_detection)
    perception = DetectionPerceptionBridge(detector, min_detection_interval_s=1.0)

    fresh = perception.process(sample_image_frame)
    reused_frame = replace(
        sample_image_frame,
        timestamp=sample_image_frame.timestamp + 0.5,
        frame_id=sample_image_frame.frame_id + 1,
    )
    reused = perception.process(reused_frame)

    assert detector.call_count == 1
    assert fresh.is_fresh is True
    assert fresh.detections[0].is_fresh is True
    assert reused.is_fresh is False
    assert reused.detections[0].is_fresh is False
    # The observation keeps the time it was actually measured at.
    assert reused.detections[0].observed_at == sample_image_frame.timestamp
    assert reused.timestamp == reused_frame.timestamp


def test_detection_freshness_recovers_when_the_interval_elapses(
    sample_image_frame: ImageFrame,
    sample_detection: Detection,
) -> None:
    """A new inference marks both the detection and the result fresh again."""
    detector = FakeDetector(sample_detection)
    perception = DetectionPerceptionBridge(detector, min_detection_interval_s=0.5)

    perception.process(sample_image_frame)
    stale = perception.process(replace(
        sample_image_frame,
        timestamp=sample_image_frame.timestamp + 0.25,
        frame_id=sample_image_frame.frame_id + 1,
    ))
    detection_time = sample_image_frame.timestamp + 0.75
    refreshed = perception.process(replace(
        sample_image_frame,
        timestamp=detection_time,
        frame_id=sample_image_frame.frame_id + 2,
    ))

    assert detector.call_count == 2
    assert stale.is_fresh is False
    assert refreshed.is_fresh is True
    assert refreshed.detections[0].is_fresh is True
    assert refreshed.detections[0].observed_at == detection_time

def test_detection_perception_bridge_rejects_invalid_interval(
    sample_detection: Detection,
) -> None:
    """Detection intervals must be non-negative finite values."""
    detector = FakeDetector(sample_detection)

    with pytest.raises(
        ValueError,
        match="min_detection_interval_s must be a non-negative finite value",
    ):
        DetectionPerceptionBridge(
            detector,
            min_detection_interval_s=-1.0,
        )
