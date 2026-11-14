"""Reuse shared YOLO boxes for sign crops, with optional colour fallback."""

import numpy as np

from group2_autonomy.core.types import Detection, TrafficCondition
from group2_autonomy.perf import NULL_PROFILER, NullProfiler, StepProfiler

from .sign_geometry import ColorSignGeometryValidator
from .sign_tracking import TrafficSignTracker
from .traffic_sign import TrafficSignCandidate, TrafficSignCandidateDetector, TrafficSignRecognizer


class UnifiedTrafficSignProcessor:
    """Share detector inference, preserve CNN recognition and downstream confirmation.

    hybrid keeps colour recall because COCO weights detect only stop signs.
    yolo requires sign-capable weights for other road signs.
    """

    def __init__(
        self,
        recognizer: TrafficSignRecognizer,
        *,
        source: str = "hybrid",
        color_detector: TrafficSignCandidateDetector | None = None,
        validate_colour_geometry: bool = True,
        profiler: NullProfiler | StepProfiler | None = None,
    ):
        if source not in {"colour", "hybrid", "yolo"}:
            raise ValueError("sign source must be colour, hybrid or yolo")
        self.profiler: NullProfiler | StepProfiler = profiler or NULL_PROFILER
        self.validate_colour_geometry = validate_colour_geometry
        self.geometry_validator = ColorSignGeometryValidator()
        self.recognizer = recognizer
        self.source = source
        self.color_detector = color_detector or TrafficSignCandidateDetector()

    def process_with_detections(
        self, image: np.ndarray, detections: tuple[Detection, ...]
    ) -> tuple[TrafficCondition, ...]:
        candidates = []
        if self.source != "colour":
            candidates.extend(
                TrafficSignCandidate(d.bounding_box, "yolo")
                for d in detections
                if d.class_name == "traffic_sign"
            )
        if self.source != "yolo":
            with self.profiler.stage("perception.sign_candidates"):
                colour_candidates = self.color_detector.detect(image)
            for candidate in colour_candidates:
                # A lamp crop should be processed by the light-state branch only.
                if any(
                    self._covered(candidate.bounding_box, d.bounding_box)
                    for d in detections
                    if d.class_name == "traffic_light"
                ):
                    continue
                if not any(
                    self._covered(candidate.bounding_box, c.bounding_box) for c in candidates
                ):
                    candidates.append(candidate)
        conditions = []
        with self.profiler.stage("perception.sign_inference"):
            for candidate in candidates:
                if (
                    self.validate_colour_geometry
                    and candidate.dominant_color != "yolo"
                    and not self.geometry_validator.accepts(image, candidate)
                ):
                    conditions.append(
                        TrafficCondition(
                            "unknown_sign", "unknown", 0.0, bounding_box=candidate.bounding_box
                        )
                    )
                else:
                    condition = self.recognizer.recognize(image, candidate)
                    if (
                        self.validate_colour_geometry
                        and candidate.dominant_color != "yolo"
                        and not self.geometry_validator.accepts_label(
                            image, candidate, condition
                        )
                    ):
                        condition = TrafficCondition(
                            "unknown_sign", "unknown", 0.0, bounding_box=candidate.bounding_box
                        )
                    conditions.append(condition)
        return tuple(conditions)

    @staticmethod
    def _covered(candidate, target) -> bool:
        if TrafficSignTracker._iou(candidate, target) >= 0.2:
            return True
        x1, y1, x2, y2 = candidate
        a1, b1, a2, b2 = target
        area = (x2 - x1) * (y2 - y1)
        intersection = max(0, min(x2, a2) - max(x1, a1)) * max(0, min(y2, b2) - max(y1, b1))
        return area > 0 and intersection / area >= 0.8

    def process(self, image: np.ndarray) -> tuple[TrafficCondition, ...]:
        return self.process_with_detections(image, ())
