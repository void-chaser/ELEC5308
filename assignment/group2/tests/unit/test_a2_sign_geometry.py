"""Colour fallback must not promote obvious rectangular objects."""

import cv2
import numpy as np

from group2_autonomy.core.types import Detection
from group2_autonomy.perception.traffic_sign import TrafficSignPrediction, TrafficSignRecognizer
from group2_autonomy.perception.unified_signs import UnifiedTrafficSignProcessor


class Classifier:
    def predict(self, image):
        return TrafficSignPrediction("speed_limit_80", 0.99)


def test_rectangular_colour_object_stays_unknown_even_with_confident_classifier():
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    image[20:60, 20:60] = (255, 0, 0)
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()), source="colour")
    conditions = processor.process(image)
    assert len(conditions) == 1
    assert conditions[0].condition_type == "unknown_sign"


def test_circular_colour_candidate_remains_recognizable():
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    cv2.circle(image, (40, 40), 20, (255, 0, 0), -1)
    cv2.circle(image, (40, 40), 14, (255, 255, 255), -1)
    cv2.putText(image, "80", (29, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()), source="colour")
    conditions = processor.process(image)
    assert len(conditions) == 1
    assert conditions[0].state == "80"


def test_lit_bulb_nested_inside_larger_lamp_is_not_a_sign_candidate():
    image = np.zeros((200, 200, 3), dtype=np.uint8)
    cv2.circle(image, (100, 40), 12, (255, 0, 0), -1)
    light = Detection((70, 10, 130, 190), "traffic_light", 0.9)
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()))
    assert processor.process_with_detections(image, (light,)) == ()


def test_red_bulb_cannot_become_stop_sign_via_colour_fallback():
    class StopClassifier:
        def predict(self, image):
            return TrafficSignPrediction("stop", 0.99)

    image = np.zeros((100, 100, 3), dtype=np.uint8)
    cv2.circle(image, (40, 40), 20, (255, 0, 0), -1)
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(StopClassifier()))
    assert processor.process(image)[0].condition_type == "unknown_sign"
