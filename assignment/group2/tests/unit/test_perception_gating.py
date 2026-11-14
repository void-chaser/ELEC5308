"""Frame gating decouples the perception rate from the control rate."""

from __future__ import annotations

import numpy as np
import pytest

from group2_autonomy.core.types import (
    Detection,
    ImageFrame,
    PerceptionResult,
    TrafficCondition,
)
from group2_autonomy.perception.gating import FrameGatedPerception, mark_reused


class RecordingPipeline:
    """Minimal pipeline that records which frames reached the real work."""

    def __init__(self) -> None:
        self.calls: list[tuple[int, float]] = []
        self.reset_calls = 0

    def process(self, frame: ImageFrame) -> PerceptionResult:
        self.calls.append((frame.frame_id, frame.timestamp))
        return PerceptionResult(
            timestamp=frame.timestamp,
            detections=(
                Detection(
                    bounding_box=(10.0, 10.0, 40.0, 40.0),
                    class_name="vehicle",
                    confidence=0.9,
                    observed_at=frame.timestamp,
                ),
            ),
            traffic_conditions=(
                TrafficCondition(
                    condition_type="traffic_light",
                    state="red",
                    confidence=0.8,
                    distance_m=12.0,
                    observed_at=frame.timestamp,
                ),
                TrafficCondition(
                    condition_type="speed_limit",
                    state="50",
                    confidence=0.9,
                    distance_m=15.0,
                    observed_at=frame.timestamp,
                ),
            ),
        )

    def reset(self) -> None:
        self.reset_calls += 1


def _frame(frame_id: int, timestamp: float, value: int = 0) -> ImageFrame:
    image = np.full((4, 4, 3), value, dtype=np.uint8)
    return ImageFrame(image=image, timestamp=timestamp, frame_id=frame_id)


def test_only_one_pipeline_call_per_camera_sample() -> None:
    """Steps between camera samples must reuse the last result."""
    inner = RecordingPipeline()
    gated = FrameGatedPerception(inner)

    results = [
        gated.process(_frame(0, 0.00)),
        gated.process(_frame(0, 0.01)),
        gated.process(_frame(0, 0.02)),
        gated.process(_frame(0, 0.03)),
        gated.process(_frame(1, 0.05)),
    ]

    assert inner.calls == [(0, 0.00), (1, 0.05)]
    assert gated.fresh_frames == 2
    assert gated.reused_steps == 3
    assert [result.is_fresh for result in results] == [True, False, False, False, True]


def test_reused_result_keeps_observation_time_and_is_not_fresh() -> None:
    """Reuse must preserve measurement time and demote stale observations."""
    inner = RecordingPipeline()
    gated = FrameGatedPerception(inner)

    fresh = gated.process(_frame(0, 1.00))
    reused = gated.process(_frame(0, 1.02))

    assert reused.timestamp == pytest.approx(fresh.timestamp)
    assert reused.timestamp == pytest.approx(1.00)
    assert reused.is_fresh is False
    assert reused.detections[0].is_fresh is False
    assert reused.detections[0].observed_at == pytest.approx(1.00)

    lights = [c for c in reused.traffic_conditions if c.condition_type == "traffic_light"]
    limits = [c for c in reused.traffic_conditions if c.condition_type == "speed_limit"]

    # A lamp that was not re-observed cannot keep voting on its state.
    assert lights[0].state == "unknown"
    assert lights[0].confidence == 0.0
    assert lights[0].is_fresh is False
    assert limits[0].state == "50"
    assert limits[0].is_fresh is False
    assert limits[0].observed_at == pytest.approx(1.00)


def test_repeated_reuse_does_not_advance_observation_time() -> None:
    """Age comes from the original observation, never from the loop clock."""
    gated = FrameGatedPerception(RecordingPipeline())

    gated.process(_frame(0, 2.00))
    ages = []
    for step in range(1, 5):
        now = 2.00 + 0.01 * step
        result = gated.process(_frame(0, now))
        ages.append(now - result.timestamp)

    assert ages == pytest.approx([0.01, 0.02, 0.03, 0.04])


def test_clock_rewind_resets_pipeline_and_reprocesses() -> None:
    """A backwards timestamp starts a new episode instead of reusing state."""
    inner = RecordingPipeline()
    gated = FrameGatedPerception(inner)

    gated.process(_frame(3, 5.00))
    rewound = gated.process(_frame(0, 0.00))

    assert inner.reset_calls == 1
    assert inner.calls == [(3, 5.00), (0, 0.00)]
    assert rewound.is_fresh is True


def test_mark_reused_preserves_empty_hazard_result() -> None:
    """A legacy result without hazard data must stay distinguishable."""
    result = PerceptionResult(timestamp=0.5, hazard_detections=None)

    reused = mark_reused(result)

    assert reused.hazard_detections is None
    assert reused.is_fresh is False
    assert reused.timestamp == pytest.approx(0.5)