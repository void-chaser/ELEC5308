"""Issue #49 item 5: the restored light channel keeps the #47 frame contract.

The integration mode consumes the same camera result on several control cycles
(the demo's traffic adapter runs on every cycle, not only on a new image). These
checks exercise that composition:

* a reused result cannot add a confirmation vote;
* two applies of the same observation frame produce one vote;
* a read-only diagnose() query leaves the matcher control state identical;
* only a genuinely new observation timestamp may release the latched red.
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest
from tests.unit.test_issue47_frame_idempotency import (
    d2_latched,
    detection,
    ego,
    frame,
    mapped_head_record,
)

from group2_autonomy.core import Detection, ImageFrame, LaneResult, PerceptionResult
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline


class _StubLaneDetector:
    def detect(self, frame):
        return LaneResult(centreline=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)),
                          confidence=0.9)


class _StubLampDetector:
    """Return one lamp box; counts how often real inference would have run."""

    def __init__(self):
        self.calls = 0

    def detect(self, frame):
        self.calls += 1
        return (Detection(bounding_box=(100.0, 100.0, 140.0, 150.0),
                          class_name="traffic_light", confidence=0.9),)


def _lamp_frame(timestamp: float) -> ImageFrame:
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    image[110:140, 110:130] = (255, 0, 0)
    return ImageFrame(image=image, timestamp=timestamp, frame_id=7, camera_info=None)


def test_reused_result_is_not_a_new_light_observation():
    detector = _StubLampDetector()
    pipeline = BaselinePerceptionPipeline(
        lane_detector=_StubLaneDetector(),
        object_detector=detector,
        object_tracker=None,
        traffic_sign_pipeline=None,
        traffic_light_distance_estimator=None,
        enable_segmentation=False,
        enable_stop_line=False,
        track_road_users_only=True,
        enable_traffic_lights=True,
        min_detection_interval_s=0.05,
    )
    results = []
    for index in range(3):
        timestamp = 1.0 + index * 0.1
        results.append(pipeline.process(_lamp_frame(timestamp)))

    # Three distinct frames confirm the red lamp (the tracker needs three).
    assert detector.calls == 3
    lights = [c for c in results[-1].traffic_conditions if c.condition_type == "traffic_light"]
    assert lights and lights[0].state == "red"
    assert lights[0].is_fresh is True

    # Same frame consumed again on later control cycles: one more process() call,
    # no new inference, and the light is explicitly not fresh. It cannot vote.
    reused = pipeline.process(_lamp_frame(1.2))
    assert detector.calls == 3
    reused_lights = [c for c in reused.traffic_conditions if c.condition_type == "traffic_light"]
    assert reused_lights and reused_lights[0].is_fresh is False
    assert reused_lights[0].state == "unknown"
    assert reused_lights[0].observed_at == pytest.approx(1.2)


def test_two_applies_of_one_frame_are_one_confirmation_and_diagnose_is_read_only():
    matcher, _planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    result = PerceptionResult(
        timestamp=50.5,
        traffic_conditions=(detection(stop, sibling, "green", track_id=999),),
    )

    mapped = matcher.apply(stop, frame(50.5), result)
    first = mapped_head_record(matcher, site, sibling)
    assert first["count"] == 1

    before = matcher.control_state_snapshot()
    # A read-only diagnostic query between two control cycles must not vote.
    matcher.diagnose(stop, frame(50.5), result.traffic_conditions[0])
    matcher.apply(stop, frame(50.5), result)
    after = matcher.control_state_snapshot()
    assert before == after
    assert mapped_head_record(matcher, site, sibling)["count"] == 1
    assert mapped.traffic_conditions[0].state == "unknown"

    # A reused result must not vote either, even at a later control timestamp.
    reused = replace(result, timestamp=50.6, is_fresh=False,
                     traffic_conditions=(replace(result.traffic_conditions[0], is_fresh=False),))
    latest = ego(110.945, -148.25, 0.0, timestamp=50.6)
    matcher.apply(latest, frame(50.6), reused)
    assert mapped_head_record(matcher, site, sibling)["count"] == 1

    # A genuinely new observation continues the count.
    fresh = replace(result, timestamp=50.7,
                    traffic_conditions=(replace(result.traffic_conditions[0], is_fresh=True),))
    matcher.apply(ego(110.945, -148.25, 0.0, timestamp=50.7), frame(50.7), fresh)
    assert mapped_head_record(matcher, site, sibling)["count"] == 2


def test_green_confirmation_snapshot_is_a_copy():
    matcher, _planner, site = d2_latched()
    stop = ego(110.945, -148.25, 0.0, timestamp=50.5)
    sibling = site["heads"][1]
    result = PerceptionResult(
        timestamp=50.5,
        traffic_conditions=(detection(stop, sibling, "green", track_id=999),),
    )
    matcher.apply(stop, frame(50.5), result)
    snapshot = matcher.green_confirmation_state()
    assert snapshot["mapped_head"]
    snapshot["mapped_head"].clear()
    assert matcher.green_confirmation_state()["mapped_head"]
