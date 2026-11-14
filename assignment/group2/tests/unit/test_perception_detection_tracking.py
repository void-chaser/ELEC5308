"""Unit tests for object detection post-processing and tracking."""

from __future__ import annotations

import warnings

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("torchvision")
pytest.importorskip("deep_sort_realtime")

from group2_autonomy.core import Detection, ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector
from group2_autonomy.perception.tracking import DeepSORTObjectTracker


class FakeDetectionModel:
    """Return fixed Faster R-CNN-style predictions."""

    def __call__(self, images):
        assert len(images) == 1

        return [
            {
                "boxes": torch.tensor(
                    [
                        [10.0, 10.0, 50.0, 50.0],
                        [12.0, 12.0, 48.0, 48.0],
                        [60.0, 10.0, 90.0, 50.0],
                        [0.0, 0.0, 5.0, 5.0],
                    ]
                ),
                "labels": torch.tensor(
                    [
                        3,    # car
                        8,    # truck
                        1,    # person
                        999,  # unsupported class
                    ]
                ),
                "scores": torch.tensor(
                    [
                        0.95,
                        0.80,
                        0.90,
                        0.99,
                    ]
                ),
            }
        ]


def test_detector_maps_classes_and_removes_duplicate_vehicle_boxes() -> None:
    """Detector should map supported COCO classes and suppress duplicates."""

    detector = FasterRCNNObjectDetector.__new__(FasterRCNNObjectDetector)
    detector.model = FakeDetectionModel()
    detector.device = torch.device("cpu")
    detector.confidence_threshold = 0.5
    detector.nms_iou_threshold = 0.4

    frame = ImageFrame(
        image=np.zeros((100, 100, 3), dtype=np.uint8),
        timestamp=1.0,
        frame_id=1,
    )

    detections = detector.detect(frame)

    assert len(detections) == 2

    vehicles = [
        detection
        for detection in detections
        if detection.class_name == "vehicle"
    ]

    pedestrians = [
        detection
        for detection in detections
        if detection.class_name == "pedestrian"
    ]

    assert len(vehicles) == 1
    assert len(pedestrians) == 1

    assert vehicles[0].confidence == pytest.approx(0.95)
    assert pedestrians[0].confidence == pytest.approx(0.90)

    assert vehicles[0].tracking_id is None
    assert vehicles[0].distance_m is None


def test_detector_prepares_read_only_numpy_image_without_warning() -> None:
    """Detector should safely accept a read-only NumPy image."""

    detector = FasterRCNNObjectDetector.__new__(FasterRCNNObjectDetector)
    detector.device = torch.device("cpu")

    image = np.zeros((32, 48, 3), dtype=np.uint8)
    image.setflags(write=False)

    with warnings.catch_warnings():
        warnings.simplefilter("error")
        tensor = detector._prepare_image(image)

    assert tensor.shape == (3, 32, 48)
    assert tensor.dtype == torch.float32
    assert tensor.device.type == "cpu"


class FakeTrack:
    """Minimal DeepSORT-compatible track."""

    def __init__(
        self,
        track_id: int,
        confirmed: bool,
        box: tuple[float, float, float, float],
        class_name: str,
        confidence: float,
    ) -> None:
        self.track_id = track_id
        self._confirmed = confirmed
        self._box = box
        self._class_name = class_name
        self._confidence = confidence

    def is_confirmed(self) -> bool:
        return self._confirmed

    def to_ltrb(self, orig=True):
        assert orig is True
        return self._box

    def get_det_class(self):
        return self._class_name

    def get_det_conf(self):
        return self._confidence


class FakeDeepSort:
    """Capture tracker inputs and return fixed tracks."""

    def __init__(self) -> None:
        self.last_detections = None
        self.last_frame = None

    def update_tracks(self, detections, frame):
        self.last_detections = detections
        self.last_frame = frame

        return [
            FakeTrack(
                track_id=7,
                confirmed=True,
                box=(10.0, 20.0, 50.0, 70.0),
                class_name="vehicle",
                confidence=0.92,
            ),
            FakeTrack(
                track_id=8,
                confirmed=False,
                box=(60.0, 20.0, 80.0, 60.0),
                class_name="vehicle",
                confidence=0.85,
            ),
        ]


def test_tracker_converts_boxes_and_returns_confirmed_tracking_id() -> None:
    """Tracker should convert bbox format and emit confirmed tracks only."""

    fake_deepsort = FakeDeepSort()

    tracker = DeepSORTObjectTracker.__new__(DeepSORTObjectTracker)
    tracker.tracker = fake_deepsort

    image = np.zeros((100, 100, 3), dtype=np.uint8)

    detections = (
        Detection(
            bounding_box=(10.0, 20.0, 50.0, 70.0),
            class_name="vehicle",
            confidence=0.92,
        ),
    )

    tracked = tracker.update(
        image=image,
        detections=detections,
    )

    # DeepSORT expects [left, top, width, height].
    assert fake_deepsort.last_detections == [
        ([10.0, 20.0, 40.0, 50.0], 0.92, "vehicle")
    ]

    assert fake_deepsort.last_frame is image

    # The unconfirmed fake track should not be returned.
    assert len(tracked) == 1

    result = tracked[0]

    assert result.bounding_box == (10.0, 20.0, 50.0, 70.0)
    assert result.class_name == "vehicle"
    assert result.confidence == pytest.approx(0.92)
    assert result.tracking_id == 7
    assert result.distance_m is None