"""Control relevance and temporal confirmation regressions."""

import math
from dataclasses import replace

import numpy as np
import pytest

from group2_autonomy.core.types import (
    Detection,
    ImageFrame,
    LaneResult,
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.perception.hazard import HazardFilter
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.sign_tracking import TrafficSignTracker
from group2_autonomy.planning.basic_planner import BasicPlanner


@pytest.mark.parametrize(
    "kind,lateral,relevant",
    [
        ("vehicle", 3.5, False),
        ("vehicle", 0, True),
        ("pedestrian", 6, False),
        ("pedestrian", 2.8, True),
        ("traffic_light", 0, False),
    ],
)
def test_hazard_subset_preserves_debug_detection(kind, lateral, relevant):
    frame = ImageFrame(
        np.zeros((100, 200, 3), dtype=np.uint8),
        0,
        0,
        {
            "projection_model": "perspective",
            "horizontal_fov_rad": 2 * math.pi / 3,
            "vertical_fov_rad": math.pi / 2,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0,
        },
    )
    # Exact contact projection: forward=4m, supplied lateral position.
    x = 100 - lateral * (100 / math.tan(math.pi / 3)) / 4
    detection = Detection((x - 5, 40, x + 5, 68.75), kind, 0.33, 1, 4)
    lane = LaneResult(centreline=((0, 0), (20, 0)), confidence=1)
    hazards = HazardFilter().filter(frame, (detection,), lane)
    result = PerceptionResult(
        0, lane_result=lane, detections=(detection,), hazard_detections=hazards
    )
    assert result.detections == (detection,)
    assert result.hazard_detections == ((detection,) if relevant else ())


def sign(state="80", box=(10, 10, 30, 30)):
    return TrafficCondition("speed_limit", state, 0.95, bounding_box=box)


def test_single_wrong_sign_cannot_set_planner_memory():
    tracker = TrafficSignTracker()
    planner = BasicPlanner(cruise_speed_mps=25)
    conditions = tracker.update((sign("50"),))
    assert conditions[0].condition_type == "unknown_sign"
    assert (
        planner._speed_from_traffic_conditions(PerceptionResult(0, traffic_conditions=conditions), VehicleState(0, (0, 0), 0, 0, 0))
        == 25
    )


def test_consistent_sign_confirms_and_planner_remembers():
    tracker = TrafficSignTracker()
    for _ in range(2):
        assert tracker.update((sign(),))[0].condition_type == "unknown_sign"
    confirmed = tracker.update((sign(),))
    assert confirmed[0].state == "80"
    planner = BasicPlanner(cruise_speed_mps=25)
    assert planner._speed_from_traffic_conditions(
        PerceptionResult(0, traffic_conditions=confirmed), VehicleState(0, (0, 0), 0, 0, 0)
    ) == pytest.approx(80 / 3.6)
    assert tracker.update(()) == ()
    assert planner._speed_from_traffic_conditions(PerceptionResult(1), VehicleState(0, (0, 0), 0, 0, 1)) == pytest.approx(80 / 3.6)


def test_partial_sign_wrong_then_correct_converges():
    tracker = TrafficSignTracker()
    tracker.update((sign("50", (10, 10, 20, 30)),))
    for _ in range(2):
        assert tracker.update((sign(),))[0].condition_type == "unknown_sign"
    confirmed = tracker.update((sign(),))[0]
    assert (confirmed.condition_type, confirmed.state) == ("speed_limit", "80")


def test_expiry_and_explicit_reset_remove_votes():
    tracker = TrafficSignTracker(max_missed_frames=1)
    tracker.update((sign(),))
    tracker.update((sign(),))
    tracker.update(())
    tracker.update(())
    assert tracker.update((sign(),))[0].condition_type == "unknown_sign"
    tracker.update((sign(),))
    tracker.reset()
    assert tracker.update((sign(),))[0].condition_type == "unknown_sign"


def test_unknown_votes_and_one_to_one_association():
    tracker = TrafficSignTracker()
    unknown = replace(sign(), condition_type="unknown_sign", state="unknown")
    for _ in range(5):
        assert tracker.update((unknown,))[0].condition_type == "unknown_sign"
    tracker.reset()
    # Duplicate candidates in a frame cannot count as multiple observations.
    assert all(c.condition_type == "unknown_sign" for c in tracker.update((sign(), sign())))


def test_combined_pipeline_confirmation_and_timestamp_reset():
    class Processor:
        def process(self, image):
            return (sign(),)

    pipeline = BaselinePerceptionPipeline(traffic_sign_pipeline=Processor())
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    for i in range(3):
        result = pipeline.process(ImageFrame(image, i, i))
        assert result.traffic_conditions[0].condition_type == (
            "speed_limit" if i == 2 else "unknown_sign"
        )
    result = pipeline.process(ImageFrame(image, 0, 0))
    assert result.traffic_conditions[0].condition_type == "unknown_sign"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"min_observations": 1},
        {"window_size": 2},
        {"max_missed_frames": -1},
        {"majority_ratio": 0.5},
        {"iou_threshold": 0},
        {"min_confidence": math.nan},
    ],
)
def test_tracker_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        TrafficSignTracker(**kwargs)
