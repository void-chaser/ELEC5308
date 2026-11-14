"""PR correctness regressions for failed projection and cached signals."""

import math

import numpy as np
import pytest

from group2_autonomy.core.types import Detection, ImageFrame
from group2_autonomy.perception.hazard import HazardFilter
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline


def frame(bottom=75, camera_info=None):
    return ImageFrame(
        np.zeros((100, 200, 3), dtype=np.uint8),
        0,
        0,
        camera_info
        if camera_info is not None
        else {
            "projection_model": "perspective",
            "horizontal_fov_rad": math.pi / 2,
            "vertical_fov_rad": math.pi / 2,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0,
        },
    )


@pytest.mark.parametrize(
    "box", [(90, 10, 110, 40), (90, 20, 110, 51), (1000, 20, 1020, 70), (90, 20, 110, math.nan)]
)
def test_projection_failure_keeps_valid_distance_road_user(box):
    detection = Detection(box, "vehicle", 0.8, distance_m=10)
    assert HazardFilter().filter(frame(), (detection,), None) == (detection,)


@pytest.mark.parametrize("metadata", [{}, {"camera_height_m": math.nan}, {"horizontal_fov_rad": 0}])
def test_invalid_calibration_uses_conservative_fallback(metadata):
    current = frame()
    current.camera_info = {**current.camera_info, **metadata} if metadata else None
    detection = Detection((90, 20, 110, 70), "pedestrian", 0.8, distance_m=4)
    assert HazardFilter().filter(current, (detection,), None) == (detection,)


@pytest.mark.parametrize("distance", [None, math.nan, math.inf, 0])
def test_unknown_range_is_retained_without_fabricated_distance(distance):
    detection = Detection((90, 20, 110, 40), "vehicle", 0.8, distance_m=distance)
    result = HazardFilter().filter(frame(), (detection,), None)
    assert len(result) == 1
    assert result[0].distance_m is None


def test_fallback_still_excludes_nonroad_users_and_low_confidence():
    detections = (
        Detection((90, 10, 110, 40), "vehicle", 0.1, distance_m=4),
        Detection((90, 10, 110, 40), "traffic_light", 0.8, distance_m=4),
    )
    assert HazardFilter().filter(frame(), detections, None) == ()


@pytest.mark.parametrize("colour,state", [((0, 255, 0), "green"), ((255, 0, 0), "red")])
def test_cached_lamp_is_unknown_with_original_observation_timestamp(colour, state):
    class Detector:
        def detect(self, frame):
            return (Detection((25, 10, 45, 65), "traffic_light", 0.8),)

    pipeline = BaselinePerceptionPipeline(object_detector=Detector(), min_detection_interval_s=1)
    image = np.zeros((80, 80, 3), dtype=np.uint8)
    image[20:30, 30:40] = colour
    for i in range(3):
        fresh = pipeline.process(ImageFrame(image, i, i))
    assert fresh.traffic_conditions[0].state == state
    assert fresh.traffic_conditions[0].observed_at == 2
    assert fresh.traffic_conditions[0].is_fresh
    cached = pipeline.process(ImageFrame(image, 2.1, 4)).traffic_conditions[0]
    assert (cached.state, cached.confidence, cached.is_fresh) == ("unknown", 0, False)
    assert cached.observed_at == 2
    # No cached votes and no mutation of the last real observation.
    track = next(iter(pipeline.traffic_light_processor.tracker._tracks.values()))
    assert len(track.history) == 3
    assert fresh.traffic_conditions[0].state == state
    assert pipeline.process(ImageFrame(image, 3, 5)).traffic_conditions[0].state == state


def test_pipeline_keeps_hazard_when_distance_projection_cannot_intersect_ground():
    class Detector:
        def detect(self, frame):
            return (Detection((90, 10, 110, 40), "vehicle", 0.8),)

    pipeline = BaselinePerceptionPipeline(object_detector=Detector())
    result = pipeline.process(frame())
    assert len(result.hazard_detections) == 1
    assert result.hazard_detections[0].distance_m is None


def test_cached_sign_frames_do_not_consume_safety_recovery_hold():
    from group2_autonomy.core.types import TrafficCondition

    class Detector:
        def detect(self, frame):
            return ()

    class Signs:
        safety = True

        def process(self, image):
            return (
                TrafficCondition(
                    "stop_sign" if self.safety else "unknown_sign",
                    "active" if self.safety else "unknown",
                    0.9,
                    bounding_box=(10, 10, 30, 30),
                ),
            )

    signs = Signs()
    pipeline = BaselinePerceptionPipeline(
        object_detector=Detector(), traffic_sign_pipeline=signs, min_detection_interval_s=1
    )
    current = frame()
    assert pipeline.process(current).traffic_conditions[0].state == "active"
    signs.safety = False
    for timestamp in (0.1, 0.2, 0.3, 0.4):
        current.timestamp = timestamp
        cached = pipeline.process(current).traffic_conditions[0]
        assert cached.state == "active"
        assert not cached.is_fresh
        assert cached.observed_at == 0
    for timestamp in (1, 2):
        current.timestamp = timestamp
        assert pipeline.process(current).traffic_conditions[0].state == "active"
    current.timestamp = 3
    assert pipeline.process(current).traffic_conditions[0].state == "unknown"
