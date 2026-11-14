"""Regression coverage for stable traffic-sign classification and safety."""

from dataclasses import replace

import numpy as np
import pytest

from group2_autonomy.core.types import ImageFrame, TrafficCondition
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.sign_tracking import TrafficSignTracker


def sign(state="80", box=(10, 10, 30, 30), confidence=0.95):
    return TrafficCondition("speed_limit", state, confidence, bounding_box=box)


def confirm(tracker, condition):
    for _ in range(3):
        result = tracker.update((condition,))[0]
    return result


def test_same_sign_moves_and_preserves_stable_classification():
    tracker = TrafficSignTracker()
    assert confirm(tracker, sign()).state == "80"
    for state, x in [("60", 12), ("50", 14), ("30", 16)]:
        current = sign(state, (x, 10, x + 20, 30))
        result = tracker.update((current,))[0]
        assert result.state == "80"
        assert result.bounding_box == current.bounding_box
    assert len(tracker._tracks) == 1


def test_unknown_and_low_confidence_do_not_overwrite_stable_sign():
    tracker = TrafficSignTracker()
    confirm(tracker, sign())
    for _ in range(6):
        assert tracker.update((sign("30", confidence=0.2),))[0].state == "80"
    unknown = replace(sign(), condition_type="unknown_sign", state="unknown")
    assert tracker.update((unknown,))[0].state == "80"


def test_repeated_changed_classification_eventually_confirms():
    tracker = TrafficSignTracker()
    confirm(tracker, sign())
    assert tracker.update((sign("50"),))[0].state == "80"
    assert tracker.update((sign("50"),))[0].state == "80"
    assert tracker.update((sign("50"),))[0].state == "50"


def test_new_spatially_separate_sign_requires_own_confirmation():
    tracker = TrafficSignTracker()
    confirm(tracker, sign())
    new = sign("30", (100, 10, 120, 30))
    assert tracker.update((new,))[0].state == "unknown"
    assert tracker.update((new,))[0].state == "unknown"
    assert tracker.update((new,))[0].state == "30"


def test_disappearance_emits_nothing_and_expiry_removes_stable_state():
    tracker = TrafficSignTracker()
    confirm(tracker, sign())
    assert tracker.update(()) == ()
    assert tracker.update((sign("50"),))[0].state == "80"
    for _ in range(3):
        assert tracker.update(()) == ()
    assert tracker.update((sign("50"),))[0].state == "unknown"


def test_multiple_signs_associate_independently_when_order_changes():
    tracker = TrafficSignTracker()
    left = sign()
    right = sign("30", (100, 10, 120, 30))
    for conditions in [(left, right), (right, left), (left, right)]:
        result = tracker.update(conditions)
    assert [c.state for c in result] == ["80", "30"]
    result = tracker.update((replace(right, state="50"), replace(left, state="60")))
    assert [c.state for c in result] == ["30", "80"]


@pytest.mark.parametrize("kind", ["stop_sign", "no_entry"])
def test_safety_sign_triggers_immediately_and_recovers_from_false_positive(kind):
    tracker = TrafficSignTracker()
    confirm(tracker, sign())
    safety = replace(sign(), condition_type=kind, state="active")
    assert tracker.update((safety,))[0].condition_type == kind
    for _ in range(2):
        assert tracker.update((sign(),))[0].condition_type == kind
    assert tracker.update((sign(),))[0].state == "80"
    for _ in range(3):
        assert tracker.update(()) == ()
    assert tracker.update((sign(),))[0].state == "unknown"
    tracker.reset()
    assert tracker.update((safety,))[0].condition_type == kind


def test_pipeline_only_fresh_inference_votes_and_preserves_stable_sign():
    class Detector:
        def detect(self, frame):
            return ()

    class Processor:
        state = "80"

        def process(self, image):
            return (sign(self.state),)

    processor = Processor()
    pipeline = BaselinePerceptionPipeline(
        object_detector=Detector(),
        traffic_sign_pipeline=processor,
        min_detection_interval_s=1,
    )
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    for index, timestamp in enumerate([0, 0.2, 0.4, 1, 1.2]):
        result = pipeline.process(ImageFrame(image, timestamp, index))
        assert result.traffic_conditions[0].state == "unknown"
    assert pipeline.process(ImageFrame(image, 2, 5)).traffic_conditions[0].state == "80"
    processor.state = "30"
    assert pipeline.process(ImageFrame(image, 3, 6)).traffic_conditions[0].state == "80"


@pytest.mark.parametrize("kind", ["stop_sign", "no_entry"])
def test_low_confidence_safety_sign_does_not_confirm(kind):
    tracker = TrafficSignTracker()
    safety = replace(sign(confidence=0.2), condition_type=kind, state="active")
    for _ in range(6):
        assert tracker.update((safety,))[0].state == "unknown"


def test_confidence_average_excludes_ineligible_observations():
    tracker = TrafficSignTracker()
    tracker.update((sign(confidence=0.5),))
    assert confirm(tracker, sign(confidence=0.9)).confidence == pytest.approx(0.9)


@pytest.mark.parametrize("kind", ["stop_sign", "no_entry"])
def test_safety_unknown_observations_release_without_reasserting_old_votes(kind):
    tracker = TrafficSignTracker()
    safety = replace(sign(), condition_type=kind, state="active")
    unknown = replace(sign(), condition_type="unknown_sign", state="unknown")
    confirm(tracker, safety)
    for _ in range(2):
        assert tracker.update((unknown,))[0].condition_type == kind
    for _ in range(6):
        assert tracker.update((unknown,))[0].state == "unknown"


@pytest.mark.parametrize("kind", ["stop_sign", "no_entry"])
def test_reobserved_safety_renews_hold_and_tracks_are_independent(kind):
    tracker = TrafficSignTracker()
    safety = replace(sign(), condition_type=kind, state="active")
    other = sign("30", (100, 10, 120, 30))
    for _ in range(8):
        result = tracker.update((safety, other))
        assert result[0].condition_type == kind
    assert result[1].state == "30"
    tracker.update((sign(), other))
    tracker.update((sign(), other))
    assert tracker.update((safety, other))[0].condition_type == kind
    assert tracker.update((sign(), other))[0].condition_type == kind


@pytest.mark.parametrize("value", [0, -1, True, 1.5])
def test_invalid_safety_hold(value):
    with pytest.raises(ValueError):
        TrafficSignTracker(safety_hold_updates=value)
