"""Unit tests for the combined baseline perception pipeline."""

from __future__ import annotations

import math
from dataclasses import replace

import cv2
import numpy as np
import pytest

from group2_autonomy.core.types import (
    Detection,
    ImageFrame,
    LaneResult,
    TrafficCondition,
)
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline


class FakeDetector:
    """Small detector used without loading a real ML model."""

    def __init__(self) -> None:
        self.calls = 0

    def detect(
        self,
        frame: ImageFrame,
    ) -> tuple[Detection, ...]:
        self.calls += 1

        return (
            Detection(
                bounding_box=(100.0, 100.0, 200.0, 360.0),
                class_name="vehicle",
                confidence=0.9,
            ),
        )


class FakeTracker:
    """Tracker that assigns a deterministic ID."""

    def __init__(self) -> None:
        self.calls = 0

    def update(
        self,
        image: np.ndarray,
        detections: tuple[Detection, ...],
    ) -> tuple[Detection, ...]:
        self.calls += 1

        return tuple(
            replace(
                detection,
                tracking_id=7,
            )
            for detection in detections
        )


class FakeLaneDetector:
    """Lane backend used to verify dependency injection."""

    def __init__(self, result: LaneResult) -> None:
        self.result = result
        self.calls = 0
        self.last_frame: ImageFrame | None = None

    def detect(self, frame: ImageFrame) -> LaneResult:
        self.calls += 1
        self.last_frame = frame
        return self.result


class FakeTrafficSignPipeline:
    """Traffic-sign processor used without real model weights."""

    def __init__(self) -> None:
        self.calls = 0

    def process(
        self,
        image: np.ndarray,
    ) -> tuple[TrafficCondition, ...]:
        self.calls += 1

        return (
            TrafficCondition(
                condition_type="stop_sign",
                state="active",
                confidence=0.95,
                bounding_box=(
                    100.0,
                    50.0,
                    164.0,
                    114.0,
                ),
            ),
        )


def _make_frame(
    *,
    timestamp: float = 5.0,
    camera_info: dict[str, object] | None = None,
) -> ImageFrame:
    """Create a simple road-like test frame."""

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
        timestamp=timestamp,
        frame_id=10,
        camera_info=camera_info,
    )


def test_pipeline_returns_combined_perception_result() -> None:
    """Pipeline should return lane and segmentation results together."""

    frame = _make_frame()

    pipeline = BaselinePerceptionPipeline()

    result = pipeline.process(frame)

    assert result.timestamp == 5.0
    assert result.lane_result is not None
    assert result.segmentation_result is not None
    assert result.segmentation_result.mask.shape == (480, 640)
    assert result.detections == ()
    assert result.traffic_conditions == ()


def test_pipeline_includes_object_detections() -> None:
    """Optional detector results should populate PerceptionResult."""

    detector = FakeDetector()

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
    )

    result = pipeline.process(_make_frame())

    assert detector.calls == 1
    assert len(result.detections) == 1
    assert result.detections[0].class_name == "vehicle"
    assert result.detections[0].confidence == pytest.approx(0.9)
    assert result.detections[0].tracking_id is None


def test_pipeline_includes_traffic_conditions() -> None:
    """Optional traffic-sign results should populate PerceptionResult."""

    traffic_sign_pipeline = FakeTrafficSignPipeline()

    pipeline = BaselinePerceptionPipeline(
        traffic_sign_pipeline=traffic_sign_pipeline,
    )

    result = pipeline.process(_make_frame())

    assert traffic_sign_pipeline.calls == 1
    assert len(result.traffic_conditions) == 1

    condition = result.traffic_conditions[0]

    assert condition.condition_type == "stop_sign"
    assert condition.state == "active"
    assert condition.confidence == pytest.approx(0.95)
    assert condition.bounding_box == (
        100.0,
        50.0,
        164.0,
        114.0,
    )
    assert condition.distance_m is None


def test_pipeline_adds_traffic_sign_distance_from_camera_metadata() -> None:
    """Perspective camera metadata should enable sign distance."""

    traffic_sign_pipeline = FakeTrafficSignPipeline()

    camera_info = {
        "width": 640,
        "height": 480,
        "projection_model": "perspective",
        "horizontal_fov_rad": math.pi / 2,
    }

    pipeline = BaselinePerceptionPipeline(
        traffic_sign_pipeline=traffic_sign_pipeline,
        traffic_sign_width_m=0.6,
    )

    result = pipeline.process(
        _make_frame(
            camera_info=camera_info,
        )
    )

    assert len(result.traffic_conditions) == 1
    assert result.traffic_conditions[0].distance_m == pytest.approx(3.0)


def test_pipeline_preserves_objects_with_traffic_signs() -> None:
    """Traffic-sign processing should not remove object detections."""

    detector = FakeDetector()
    traffic_sign_pipeline = FakeTrafficSignPipeline()

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        traffic_sign_pipeline=traffic_sign_pipeline,
    )

    result = pipeline.process(_make_frame())

    assert len(result.detections) == 1
    assert result.detections[0].class_name == "vehicle"

    assert len(result.traffic_conditions) == 1
    assert result.traffic_conditions[0].condition_type == "stop_sign"


def test_pipeline_applies_tracking() -> None:
    """Tracker IDs should be preserved in final detections."""

    detector = FakeDetector()
    tracker = FakeTracker()

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        object_tracker=tracker,
    )

    result = pipeline.process(_make_frame())

    assert detector.calls == 1
    assert tracker.calls == 1
    assert len(result.detections) == 1
    assert result.detections[0].tracking_id == 7


def test_pipeline_adds_distance_from_camera_metadata() -> None:
    """Perspective camera metadata should enable distance estimation."""

    detector = FakeDetector()

    camera_info = {
        "width": 640,
        "height": 480,
        "projection_model": "perspective",
        "horizontal_fov_rad": 1.2,
        "vertical_fov_rad": math.pi / 2,
        "camera_height_m": 1.0,
        "camera_pitch_rad": 0.0,
    }

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
    )

    result = pipeline.process(
        _make_frame(
            camera_info=camera_info,
        )
    )

    assert len(result.detections) == 1
    assert result.detections[0].distance_m == pytest.approx(2.0)


def test_pipeline_skips_distance_for_non_perspective_camera() -> None:
    """Non-perspective renderers should not use ground-plane geometry."""

    detector = FakeDetector()

    camera_info = {
        "width": 640,
        "height": 480,
        "projection_model": "world_surface",
    }

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
    )

    result = pipeline.process(
        _make_frame(
            camera_info=camera_info,
        )
    )

    assert len(result.detections) == 1
    assert result.detections[0].distance_m is None


def test_pipeline_reuses_cached_detections_between_inference_steps() -> None:
    """Expensive object detection should not run on every control frame."""

    detector = FakeDetector()

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        min_detection_interval_s=0.2,
    )

    first_result = pipeline.process(
        _make_frame(
            timestamp=1.0,
        )
    )

    second_result = pipeline.process(
        _make_frame(
            timestamp=1.1,
        )
    )

    assert detector.calls == 1
    assert len(second_result.detections) == 1
    assert replace(second_result.detections[0], is_fresh=True) == first_result.detections[0]
    # A cached detection keeps its measurement time but must not look fresh.
    assert first_result.detections[0].is_fresh is True
    assert second_result.detections[0].is_fresh is False
    assert second_result.detections[0].observed_at == pytest.approx(1.0)


def test_pipeline_runs_detector_again_after_interval() -> None:
    """Detector should run again once the configured interval expires."""

    detector = FakeDetector()

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        min_detection_interval_s=0.2,
    )

    pipeline.process(
        _make_frame(
            timestamp=1.0,
        )
    )

    pipeline.process(
        _make_frame(
            timestamp=1.21,
        )
    )

    assert detector.calls == 2


def test_pipeline_rejects_tracker_without_detector() -> None:
    """Tracking cannot operate without object detections."""

    with pytest.raises(
        ValueError,
        match="object_tracker requires object_detector",
    ):
        BaselinePerceptionPipeline(
            object_tracker=FakeTracker(),
        )


@pytest.mark.parametrize(
    "interval",
    [
        -0.1,
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_pipeline_rejects_invalid_detection_interval(
    interval: float,
) -> None:
    """Detection interval must be finite and non-negative."""

    with pytest.raises(
        ValueError,
        match=("min_detection_interval_s must be finite and non-negative"),
    ):
        BaselinePerceptionPipeline(
            min_detection_interval_s=interval,
        )


@pytest.mark.parametrize(
    "sign_width_m",
    [
        0.0,
        -0.1,
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_pipeline_rejects_invalid_traffic_sign_width(
    sign_width_m: float,
) -> None:
    """Traffic-sign width must be finite and positive."""

    with pytest.raises(
        ValueError,
        match="traffic_sign_width_m must be finite and positive",
    ):
        BaselinePerceptionPipeline(
            traffic_sign_width_m=sign_width_m,
        )


def test_pipeline_skips_traffic_sign_distance_for_non_perspective_camera() -> None:
    """Non-perspective cameras should not use apparent-size sign distance."""

    traffic_sign_pipeline = FakeTrafficSignPipeline()

    camera_info = {
        "width": 640,
        "height": 480,
        "projection_model": "world_surface",
    }

    pipeline = BaselinePerceptionPipeline(
        traffic_sign_pipeline=traffic_sign_pipeline,
    )

    result = pipeline.process(
        _make_frame(
            camera_info=camera_info,
        )
    )

    assert len(result.traffic_conditions) == 1
    assert result.traffic_conditions[0].condition_type == "stop_sign"
    assert result.traffic_conditions[0].distance_m is None


def test_pipeline_uses_injected_lane_detector() -> None:
    """Pipeline should use the supplied lane detection backend."""

    expected = LaneResult(
        left_boundary=((5.0, 1.8),),
        right_boundary=((5.0, -1.8),),
        centreline=((5.0, 0.0),),
        confidence=0.8,
    )
    detector = FakeLaneDetector(expected)
    frame = _make_frame()

    pipeline = BaselinePerceptionPipeline(
        lane_detector=detector,
    )

    result = pipeline.process(frame)

    assert detector.calls == 1
    assert detector.last_frame is frame
    assert result.lane_result == expected


def test_pipeline_reset_preserves_injected_lane_detector() -> None:
    detector = FakeLaneDetector(LaneResult(confidence=0.8))
    pipeline = BaselinePerceptionPipeline(lane_detector=detector)
    pipeline.reset()
    assert pipeline.lane_detector is detector



def test_webots_fast_path_skips_only_unused_auxiliary_baselines():
    """Disable unrelated CPU masks while keeping the lane and YOLO branches."""
    detector = FakeDetector()
    lane = FakeLaneDetector(LaneResult(confidence=0.75))
    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        lane_detector=lane,
        enable_segmentation=False,
        enable_stop_line=False,
    )
    class MustNotRun:
        def segment(self, _frame):
            raise AssertionError("classical segmentation must be skipped")
        def detect(self, _frame, _lane):
            raise AssertionError("white-stripe scan must be skipped")
    pipeline.segmenter = MustNotRun()
    pipeline.stop_line_detector = MustNotRun()
    result = pipeline.process(_make_frame())
    assert lane.calls == 1
    assert detector.calls == 1
    assert result.lane_result.confidence == pytest.approx(0.75)
    assert result.segmentation_result is None
    assert result.stop_line_distance_m is None
    assert len(result.detections) == 1


def test_webots_tracker_excludes_lamps_but_preserves_raw_boxes_and_signs():
    """The light recognizer still receives the original YOLO observations."""
    class MixedDetector:
        def detect(self, _frame):
            return (
                Detection((15., 10., 42., 76.), "vehicle", 0.8),
                Detection((100., 10., 112., 51.), "traffic_light", 0.92),
                Detection((130., 10., 156., 41.), "traffic_sign", 0.88),
                Detection((170., 10., 182., 90.), "pedestrian", 0.77),
            )
    class RecordingTracker(FakeTracker):
        def update(self, image, detections):
            self.classes = tuple(d.class_name for d in detections)
            return super().update(image, detections)
    class RecordingLights:
        def __init__(self):
            self.detected_classes = None
        def process(self, image, raw):
            self.detected_classes = tuple(d.class_name for d in raw)
            return ()
        def reset(self):
            return None

    tracker = RecordingTracker()
    lights = RecordingLights()
    pipeline = BaselinePerceptionPipeline(
        object_detector=MixedDetector(),
        object_tracker=tracker,
        traffic_light_processor=lights,
        track_road_users_only=True,
        enable_segmentation=False,
        enable_stop_line=False,
    )
    result = pipeline.process(_make_frame())
    assert tracker.classes == ("vehicle", "pedestrian")
    assert lights.detected_classes == (
        "vehicle", "traffic_light", "traffic_sign", "pedestrian"
    )
    by_class = {d.class_name: d for d in result.detections}
    assert by_class["vehicle"].tracking_id == 7
    assert by_class["pedestrian"].tracking_id == 7
    assert by_class["traffic_light"].tracking_id is None
    assert by_class["traffic_light"].bounding_box == (100., 10., 112., 51.)
    assert by_class["traffic_sign"].tracking_id is None
    assert all(d.observed_at == pytest.approx(5.0) for d in result.detections)


@pytest.mark.parametrize("keyword", [
    "enable_segmentation", "enable_stop_line", "track_road_users_only",
])
def test_optional_performance_flags_require_booleans(keyword):
    with pytest.raises(TypeError, match=keyword):
        BaselinePerceptionPipeline(**{keyword: "false"})
