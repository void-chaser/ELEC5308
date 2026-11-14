"""Shared sign boxes, labelled metrics and offline recorder regressions."""

import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from group2_autonomy.core.types import Detection, ImageFrame, PerceptionResult
from group2_autonomy.perception import yolo_detection
from group2_autonomy.perception.evaluation import (
    PerceptionEvaluator,
    PerceptionRecorder,
    result_record,
)
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.traffic_sign import TrafficSignPrediction, TrafficSignRecognizer
from group2_autonomy.perception.unified_signs import UnifiedTrafficSignProcessor


class Classifier:
    def predict(self, image):
        return TrafficSignPrediction("speed_limit_60", 0.95)


def sign_detection():
    return Detection((20, 20, 40, 40), "traffic_sign", 0.9)


def test_hybrid_deduplicates_sign_and_excludes_lamp_colour_candidate():
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    image[20:40, 20:40] = (255, 0, 0)
    image[60:80, 60:80] = (255, 0, 0)
    light = Detection((60, 60, 80, 80), "traffic_light", 0.9)
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()))
    conditions = processor.process_with_detections(image, (sign_detection(), light))
    assert len(conditions) == 1
    assert conditions[0].state == "60"


def test_yolo_only_signs_share_one_inference_and_skip_deepsort():
    class Detector:
        calls = 0

        def detect(self, frame):
            self.calls += 1
            return (sign_detection(),)

    class Tracker:
        def update(self, image, detections):
            assert detections == ()
            return ()

    detector = Detector()
    processor = UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()), source="yolo")
    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        object_tracker=Tracker(),
        traffic_sign_pipeline=processor,
        min_detection_interval_s=0,
    )
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    for i in range(3):
        result = pipeline.process(ImageFrame(image, i, i))
    assert detector.calls == 3
    assert result.traffic_conditions[0].state == "60"
    assert result.detections == (replace(sign_detection(), observed_at=2),)
    assert result.detections[0].observed_at == 2
    assert result.hazard_detections == ()


def test_cached_yolo_detection_keeps_original_measurement_timestamp():
    class Detector:
        calls = 0

        def detect(self, frame):
            self.calls += 1
            return (sign_detection(),)

    detector = Detector()
    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        min_detection_interval_s=10,
    )
    image = np.zeros((100, 100, 3), dtype=np.uint8)

    first = pipeline.process(ImageFrame(image, 2, 0))
    cached = pipeline.process(ImageFrame(image, 3, 1))

    assert detector.calls == 1
    assert first.detections[0].observed_at == 2
    assert cached.timestamp == 3
    assert cached.detections[0].observed_at == 2


def test_custom_yolo_mapping_and_coco_stop_sign(monkeypatch):
    prediction = SimpleNamespace(
        boxes=SimpleNamespace(
            xyxy=torch.tensor([[1, 2, 10, 20], [20, 2, 30, 20]]),
            cls=torch.tensor([0, 1]),
            conf=torch.tensor([0.9, 0.9]),
        ),
        names={0: "stop sign", 1: "speed_board"},
    )
    monkeypatch.setattr(
        yolo_detection, "YOLO", lambda _: SimpleNamespace(predict=lambda **kwargs: [prediction])
    )
    detector = yolo_detection.YOLOObjectDetector(class_mapping={"speed_board": "traffic_sign"})
    result = detector.detect(ImageFrame(np.zeros((40, 40, 3), dtype=np.uint8), 0, 0))
    assert [d.class_name for d in result] == ["traffic_sign", "traffic_sign"]


def test_evaluator_counts_misses_false_hazards_and_id_switches():
    front = Detection((0, 0, 10, 10), "vehicle", 0.9, 1, 4)
    side = Detection((20, 0, 30, 10), "vehicle", 0.9, 2, 4)
    truth = {
        "detections": [
            {
                "bounding_box": front.bounding_box,
                "class_name": "vehicle",
                "object_id": "front",
                "hazard": True,
            },
            {"bounding_box": side.bounding_box, "class_name": "vehicle", "hazard": False},
            {"bounding_box": (40, 0, 50, 10), "class_name": "pedestrian", "hazard": True},
        ]
    }
    evaluator = PerceptionEvaluator()
    result = PerceptionResult(0, detections=(front, side), hazard_detections=(front, side))
    evaluator.update(result_record(result, latency_ms=10), truth)
    changed = replace(front, tracking_id=3)
    evaluator.update(
        result_record(replace(result, detections=(changed, side)), latency_ms=20), truth
    )
    report = evaluator.report()
    assert report["per_class"]["vehicle"]["tp"] == 4
    assert report["per_class"]["pedestrian"]["fn"] == 2
    assert report["hazards"] == {"tp": 2, "fp": 2, "fn": 2, "precision": 0.5, "recall": 0.5}
    assert report["id_switches"] == 1
    assert report["mean_latency_ms"] == 15


def test_unlabelled_report_has_no_accuracy_claim():
    evaluator = PerceptionEvaluator()
    evaluator.update(result_record(PerceptionResult(0), latency_ms=10))
    report = evaluator.report()
    assert report["labelled_frames"] == 0
    assert report["per_class"] == {}
    assert report["hazards"]["precision"] is None


def test_recorder_writes_portable_manifest(tmp_path):
    frame = ImageFrame(np.zeros((40, 40, 3), dtype=np.uint8), 1, 1)
    recorder = PerceptionRecorder(tmp_path / "recording")
    recorder.record(frame, PerceptionResult(1))
    item = json.loads((tmp_path / "recording/manifest.jsonl").read_text())
    assert item["image"] == "frame_000000.jpg"
    assert "annotations" not in item
    assert (tmp_path / "recording" / item["image"]).is_file()


def test_invalid_sign_source():
    with pytest.raises(ValueError):
        UnifiedTrafficSignProcessor(TrafficSignRecognizer(Classifier()), source="bad")
