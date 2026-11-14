"""Reuse perception output between camera samples without pretending it is new."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Protocol

from group2_autonomy.core.types import Detection, ImageFrame, PerceptionResult, TrafficCondition


class PerceptionProcessor(Protocol):
    """Minimal perception contract needed by the gate."""

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Process one image frame."""
        ...


def mark_reused(result: PerceptionResult) -> PerceptionResult:
    """Return a cached result relabelled as a reuse of the original measurement.

    The original ``timestamp`` and every ``observed_at`` value are preserved so
    downstream safety logic ages the data from when it was actually observed.
    Traffic lights are demoted to ``unknown`` because a lamp state that was not
    re-observed must not keep adding temporal confirmation votes.
    """
    conditions: list[TrafficCondition] = []
    for condition in result.traffic_conditions:
        if condition.condition_type == "traffic_light":
            conditions.append(replace(condition, state="unknown", confidence=0.0, is_fresh=False))
        else:
            conditions.append(replace(condition, is_fresh=False))
    detections: tuple[Detection, ...] = tuple(
        replace(detection, is_fresh=False) for detection in result.detections
    )
    hazards = result.hazard_detections
    if hazards is not None:
        hazards = tuple(replace(detection, is_fresh=False) for detection in hazards)
    return replace(
        result,
        detections=detections,
        hazard_detections=hazards,
        traffic_conditions=tuple(conditions),
        is_fresh=False,
    )


class FrameGatedPerception:
    """Run the wrapped pipeline only when the simulator produced a new frame.

    The physics and control loop still runs at the simulator basic time step.
    The camera may sample more slowly, so most steps have no new image; between
    samples this class returns the latest :class:`PerceptionResult` with
    ``is_fresh=False`` and its original observation timestamps. Consumers must
    age the data from those timestamps and fail closed once their own freshness
    limit is exceeded.

    Parameters
    ----------
    inner:
        Full perception pipeline, called only for a new camera frame.
    """

    def __init__(self, inner: PerceptionProcessor) -> None:
        self.inner = inner
        self._last_result: PerceptionResult | None = None
        self._last_frame_id: int | None = None
        self.fresh_frames = 0
        self.reused_steps = 0

    @property
    def latest(self) -> PerceptionResult | None:
        """Most recent real perception result, or ``None`` before the first."""
        return self._last_result

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Return a fresh result for a new frame, otherwise the cached result."""
        previous = self._last_result
        rewind = (
            previous is not None
            and math.isfinite(frame.timestamp)
            and frame.timestamp < previous.timestamp
        )
        if previous is None or rewind or frame.frame_id != self._last_frame_id:
            if rewind:
                self.reset()
            result = self.inner.process(frame)
            self._last_result = result
            self._last_frame_id = frame.frame_id
            self.fresh_frames += 1
            return result
        self.reused_steps += 1
        return mark_reused(previous)

    def reset(self) -> None:
        """Drop cached results at an episode boundary or a clock rewind."""
        self._last_result = None
        self._last_frame_id = None
        self.fresh_frames = 0
        self.reused_steps = 0
        reset = getattr(self.inner, "reset", None)
        if callable(reset):
            reset()
