"""Integration bridge between object detection and the core perception API."""

import math
from dataclasses import replace
from typing import Protocol

from group2_autonomy.core import (
    Detection,
    ImageFrame,
    PerceptionResult,
)


class ObjectDetector(Protocol):
    """Minimal detector contract required by the Webots demo."""

    def detect(
        self,
        frame: ImageFrame,
    ) -> tuple[Detection, ...]:
        """Detect objects in one simulator-independent camera frame."""
        ...


class DetectionPerceptionBridge:
    """Expose an object detector through the core PerceptionModule interface.

    Expensive object detection can optionally run at a lower frequency than
    the simulator control loop.  Between detector updates, the most recent
    detections are reused while the returned PerceptionResult keeps the
    timestamp of the current camera frame. Each cached Detection retains the
    original ``observed_at`` timestamp from the frame on which it was made.

    Freshness follows the same contract as
    :class:`group2_autonomy.perception.pipeline.BaselinePerceptionPipeline` and
    :class:`group2_autonomy.perception.gating.FrameGatedPerception`: a result
    computed from this frame is ``is_fresh=True`` and its detections are
    re-stamped with this frame time; a reused cache is ``is_fresh=False`` for
    the result and every returned detection, and keeps the original
    ``observed_at``. Consumers must age the data from ``observed_at`` and may
    not authorise a new manoeuvre from reused detections.
    """

    def __init__(
        self,
        detector: ObjectDetector,
        *,
        min_detection_interval_s: float = 0.0,
    ) -> None:
        """Configure the detector and optional inference interval.

        Parameters
        ----------
        detector:
            Object detector used to process simulator-independent ImageFrame
            objects.
        min_detection_interval_s:
            Minimum simulation-time interval between detector inference calls.
            A value of 0.0 runs detection on every frame.
        """
        if (
            not math.isfinite(min_detection_interval_s)
            or min_detection_interval_s < 0.0
        ):
            raise ValueError(
                "min_detection_interval_s must be a non-negative finite value."
            )

        self.detector = detector
        self.min_detection_interval_s = float(min_detection_interval_s)

        # Cache the most recent detections so the simulator control loop can
        # continue running between expensive detector inference calls.
        self._last_detection_timestamp: float | None = None
        self._last_detections: tuple[Detection, ...] = ()

    def process(self, frame: ImageFrame) -> PerceptionResult:
        """Run detection when due and return a core PerceptionResult."""
        should_run_detector = (
            self._last_detection_timestamp is None
            or frame.timestamp < self._last_detection_timestamp
            or (
                frame.timestamp - self._last_detection_timestamp
                >= self.min_detection_interval_s
            )
        )

        if should_run_detector:
            self._last_detections = tuple(
                replace(detection, observed_at=frame.timestamp, is_fresh=True)
                for detection in self.detector.detect(frame)
            )
            self._last_detection_timestamp = frame.timestamp
            detections = self._last_detections
            is_fresh = True
        else:
            # Reuse is not a measurement: demote the cached copies while
            # keeping the time they were actually observed at.
            detections = tuple(
                replace(detection, is_fresh=False) for detection in self._last_detections
            )
            is_fresh = False

        return PerceptionResult(
            timestamp=frame.timestamp,
            detections=detections,
            is_fresh=is_fresh,
        )
