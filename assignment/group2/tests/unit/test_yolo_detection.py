"""Tests for the YOLO object detector."""

from types import SimpleNamespace

import numpy as np
import torch

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception import yolo_detection
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector


class FakeYOLOModel:
    """Return deterministic YOLO-style predictions."""

    def predict(self, **kwargs):
        boxes = SimpleNamespace(
            xyxy=torch.tensor(
                [
                    [10.0, 20.0, 50.0, 80.0],
                    [100.0, 40.0, 180.0, 160.0],
                    [200.0, 30.0, 230.0, 90.0],
                    [300.0, 40.0, 350.0, 100.0],
                ]
            ),
            cls=torch.tensor([0.0, 2.0, 9.0, 16.0]),
            conf=torch.tensor([0.90, 0.85, 0.80, 0.95]),
        )

        result = SimpleNamespace(
            boxes=boxes,
            names={
                0: "person",
                2: "car",
                9: "traffic light",
                16: "dog",
            },
        )

        return [result]


def test_yolo_detector_maps_supported_coco_classes(monkeypatch):
    fake_model = FakeYOLOModel()

    monkeypatch.setattr(
        yolo_detection,
        "YOLO",
        lambda model_name: fake_model,
    )

    detector = YOLOObjectDetector()

    frame = ImageFrame(
        image=np.zeros((200, 400, 3), dtype=np.uint8),
        timestamp=1.0,
        frame_id=1,
    )

    detections = detector.detect(frame)

    assert len(detections) == 3

    assert detections[0].class_name == "pedestrian"
    assert detections[1].class_name == "vehicle"
    assert detections[2].class_name == "traffic_light"

    assert detections[0].bounding_box == (
        10.0,
        20.0,
        50.0,
        80.0,
    )