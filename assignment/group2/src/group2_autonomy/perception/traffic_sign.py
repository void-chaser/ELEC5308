"""Lightweight traffic-sign candidate detection and recognition."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import cv2
import numpy as np

from group2_autonomy.core.types import BoundingBox, TrafficCondition


@dataclass(frozen=True, slots=True)
class TrafficSignCandidate:
    """A colour-based traffic-sign candidate region."""

    bounding_box: BoundingBox
    dominant_color: str


@dataclass(frozen=True, slots=True)
class TrafficSignPrediction:
    """Classifier output for one cropped traffic-sign candidate."""

    label: str
    confidence: float
    #: Second-best class and its probability.  The difference (margin) is the
    #: model's own evidence that the top label is not a coin flip; the planner
    #: uses it to refuse a speed-limit *raise* the model is unsure about.
    runner_up_label: str = "unknown"
    runner_up_confidence: float = 0.0

    def __post_init__(self) -> None:
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be between 0 and 1")
        if not 0.0 <= self.runner_up_confidence <= 1.0:
            raise ValueError("runner_up_confidence must be between 0 and 1")

    @property
    def margin(self) -> float:
        """Top-1 minus top-2 probability, clamped to [0, 1]."""
        return max(0.0, self.confidence - self.runner_up_confidence)


class TrafficSignClassifier(Protocol):
    """Interface implemented by a traffic-sign image classifier."""

    def predict(self, image: np.ndarray) -> TrafficSignPrediction:
        """Classify one cropped traffic-sign image."""
        ...


class TrafficSignCandidateDetector:
    """Detect red and blue traffic-sign candidates using HSV colour masks."""

    def __init__(
        self,
        *,
        min_area_px: float = 100.0,
        min_aspect_ratio: float = 0.5,
        max_aspect_ratio: float = 1.5,
    ) -> None:
        if not math.isfinite(min_area_px) or min_area_px <= 0:
            raise ValueError(
                "min_area_px must be finite and positive"
            )

        if (
            not math.isfinite(min_aspect_ratio)
            or min_aspect_ratio <= 0
        ):
            raise ValueError(
                "min_aspect_ratio must be finite and positive"
            )

        if not math.isfinite(max_aspect_ratio):
            raise ValueError(
                "max_aspect_ratio must be finite"
            )

        if max_aspect_ratio < min_aspect_ratio:
            raise ValueError(
                "max_aspect_ratio must be greater than or equal to "
                "min_aspect_ratio"
            )

        self.min_area_px = float(min_area_px)
        self.min_aspect_ratio = float(min_aspect_ratio)
        self.max_aspect_ratio = float(max_aspect_ratio)

    def detect(self, image: np.ndarray) -> tuple[TrafficSignCandidate, ...]:
        """Return likely red or blue traffic-sign regions."""

        image_arr = np.asarray(image)

        if (
            image_arr.ndim != 3
            or image_arr.shape[2] != 3
            or image_arr.dtype != np.uint8
        ):
            raise ValueError(
                "image must be an RGB uint8 array with shape (H, W, 3)"
            )

        if image_arr.shape[0] == 0 or image_arr.shape[1] == 0:
            raise ValueError(
                "image height and width must be positive"
            )

        hsv = cv2.cvtColor(image_arr, cv2.COLOR_RGB2HSV)

        red_mask_low = cv2.inRange(
            hsv,
            np.array([0, 80, 60], dtype=np.uint8),
            np.array([10, 255, 255], dtype=np.uint8),
        )

        red_mask_high = cv2.inRange(
            hsv,
            np.array([170, 80, 60], dtype=np.uint8),
            np.array([179, 255, 255], dtype=np.uint8),
        )

        red_mask = cv2.bitwise_or(red_mask_low, red_mask_high)

        blue_mask = cv2.inRange(
            hsv,
            np.array([90, 80, 60], dtype=np.uint8),
            np.array([135, 255, 255], dtype=np.uint8),
        )

        candidates = [
            *self._candidates_from_mask(red_mask, "red"),
            *self._candidates_from_mask(blue_mask, "blue"),
        ]

        candidates.sort(
            key=lambda candidate: (
                candidate.bounding_box[1],
                candidate.bounding_box[0],
            )
        )

        return tuple(candidates)

    def _candidates_from_mask(
        self,
        mask: np.ndarray,
        color_name: str,
    ) -> list[TrafficSignCandidate]:
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        candidates: list[TrafficSignCandidate] = []

        for contour in contours:
            area = cv2.contourArea(contour)

            if area < self.min_area_px:
                continue

            x, y, width, height = cv2.boundingRect(contour)

            if height == 0:
                continue

            aspect_ratio = width / height

            if not self.min_aspect_ratio <= aspect_ratio <= self.max_aspect_ratio:
                continue

            candidates.append(
                TrafficSignCandidate(
                    bounding_box=(
                        float(x),
                        float(y),
                        float(x + width),
                        float(y + height),
                    ),
                    dominant_color=color_name,
                )
            )

        return candidates


_SIGN_MAPPING: dict[str, tuple[str, str]] = {
    "speed_limit_30": ("speed_limit", "30"),
    "speed_limit_50": ("speed_limit", "50"),
    "speed_limit_60": ("speed_limit", "60"),
    "speed_limit_80": ("speed_limit", "80"),
    "stop": ("stop_sign", "active"),
    "no_entry": ("no_entry", "active"),
    "mandatory_keep_right": ("mandatory_direction", "keep_right"),
    "mandatory_keep_left": ("mandatory_direction", "keep_left"),
    "mandatory_straight": ("mandatory_direction", "straight"),
}

_SIGN_DOMINANT_COLOR: dict[str, str] = {
    "speed_limit_30": "red",
    "speed_limit_50": "red",
    "speed_limit_60": "red",
    "speed_limit_80": "red",
    "stop": "red",
    "no_entry": "red",
    "mandatory_keep_right": "blue",
    "mandatory_keep_left": "blue",
    "mandatory_straight": "blue",
}


class TrafficSignRecognizer:
    """Convert classifier predictions into project TrafficCondition values."""

    def __init__(
        self,
        classifier: TrafficSignClassifier,
        *,
        confidence_threshold: float = 0.6,
        crop_padding_ratio: float = 0.10,
    ) -> None:
        if not 0.0 <= confidence_threshold <= 1.0:
            raise ValueError(
                "confidence_threshold must be between 0 and 1"
            )

        if (
            not math.isfinite(crop_padding_ratio)
            or crop_padding_ratio < 0
        ):
            raise ValueError(
                "crop_padding_ratio must be finite and non-negative"
            )

        self.classifier = classifier
        self.confidence_threshold = float(confidence_threshold)
        self.crop_padding_ratio = float(crop_padding_ratio)

    def recognize(
        self,
        image: np.ndarray,
        candidate: TrafficSignCandidate,
    ) -> TrafficCondition:
        """Recognize one traffic-sign candidate."""

        x_min, y_min, x_max, y_max = candidate.bounding_box

        height, width = image.shape[:2]

        # Clip the original candidate box to the image.
        #
        # This box is preserved in the public TrafficCondition output
        # because it represents the detected sign location and is used
        # for visualisation and distance estimation.
        left = max(0, int(x_min))
        top = max(0, int(y_min))
        right = min(width, int(x_max))
        bottom = min(height, int(y_max))

        if left >= right or top >= bottom:
            return TrafficCondition(
                condition_type="unknown_sign",
                state="unknown",
                confidence=0.0,
            )

        clipped_bounding_box: BoundingBox = (
            float(left),
            float(top),
            float(right),
            float(bottom),
        )

        # Reject traffic-sign candidates that are too close to the image boundary.
        # Partially visible signs can produce unreliable classifier predictions.
        margin_x = max(2, int(width * 0.02))
        margin_y = max(2, int(height * 0.02))

        touches_image_edge = (
            left <= margin_x
            or top <= margin_y
            or right >= width - margin_x
            or bottom >= height - margin_y
        )

        if touches_image_edge:
            return TrafficCondition(
                condition_type="unknown_sign",
                state="unknown",
                confidence=0.0,
                bounding_box=clipped_bounding_box,
            )

        # Expand the crop used only for classification.
        #
        # Colour-based detection can produce a box that is too tight around
        # the coloured region of the sign. A small amount of surrounding
        # context makes the classifier input closer to the GTSRB training
        # images.
        box_width = right - left
        box_height = bottom - top

        pad_x = box_width * self.crop_padding_ratio
        pad_y = box_height * self.crop_padding_ratio

        crop_left = max(
            0,
            int(left - pad_x),
        )
        crop_top = max(
            0,
            int(top - pad_y),
        )
        crop_right = min(
            width,
            int(right + pad_x),
        )
        crop_bottom = min(
            height,
            int(bottom + pad_y),
        )

        crop = image[
            crop_top:crop_bottom,
            crop_left:crop_right,
        ]

        prediction = self.classifier.predict(crop)

        if prediction.confidence < self.confidence_threshold:
            return TrafficCondition(
                condition_type="unknown_sign",
                state="unknown",
                confidence=prediction.confidence,
                bounding_box=clipped_bounding_box,
            )

        mapped = _SIGN_MAPPING.get(prediction.label)

        if mapped is None:
            return TrafficCondition(
                condition_type="unknown_sign",
                state="unknown",
                confidence=prediction.confidence,
                bounding_box=clipped_bounding_box,
            )

        expected_color = _SIGN_DOMINANT_COLOR[prediction.label]

        # YOLO candidates carry no colour hint; colour proposals retain validation.
        if candidate.dominant_color not in {expected_color, "yolo"}:
            return TrafficCondition(
                condition_type="unknown_sign",
                state="unknown",
                confidence=prediction.confidence,
                bounding_box=clipped_bounding_box,
            )

        condition_type, state = mapped

        return TrafficCondition(
            condition_type=condition_type,
            state=state,
            confidence=prediction.confidence,
            bounding_box=clipped_bounding_box,
            sign_margin=prediction.margin,
        )


class TrafficSignPipeline:
    """Run traffic-sign candidate detection and recognition."""

    def __init__(
        self,
        detector: TrafficSignCandidateDetector,
        recognizer: TrafficSignRecognizer,
        *,
        include_unknown_signs: bool = False,
    ) -> None:
        self.detector = detector
        self.recognizer = recognizer
        self.include_unknown_signs = include_unknown_signs

    def process(
        self,
        image: np.ndarray,
    ) -> tuple[TrafficCondition, ...]:
        """Detect and recognize traffic signs in one RGB image."""

        candidates = self.detector.detect(image)

        conditions = [
            self.recognizer.recognize(image, candidate)
            for candidate in candidates
        ]

        if not self.include_unknown_signs:
            conditions = [
                condition
                for condition in conditions
                if condition.condition_type != "unknown_sign"
            ]

        return tuple(conditions)
