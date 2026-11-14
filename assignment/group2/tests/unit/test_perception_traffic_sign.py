import math

import numpy as np
import pytest
import torch

from group2_autonomy.perception.traffic_sign import (
    TrafficSignCandidate,
    TrafficSignCandidateDetector,
    TrafficSignPipeline,
    TrafficSignPrediction,
    TrafficSignRecognizer,
)
from group2_autonomy.perception.traffic_sign_model import (
    GTSRBTrafficSignClassifier,
    TrafficSignCNN,
)


class FakeTrafficSignClassifier:
    """Simple fake classifier used to test recognition logic."""

    def __init__(self, label: str, confidence: float) -> None:
        self.label = label
        self.confidence = confidence
        self.last_image: np.ndarray | None = None

    def predict(self, image: np.ndarray) -> TrafficSignPrediction:
        self.last_image = image

        return TrafficSignPrediction(
            label=self.label,
            confidence=self.confidence,
        )


def test_detector_finds_red_square_candidate() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    image[50:100, 120:170] = [255, 0, 0]

    detector = TrafficSignCandidateDetector(min_area_px=100.0)

    candidates = detector.detect(image)

    assert len(candidates) == 1
    assert candidates[0].dominant_color == "red"


def test_detector_finds_blue_square_candidate() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    image[80:130, 40:90] = [0, 0, 255]

    detector = TrafficSignCandidateDetector(min_area_px=100.0)

    candidates = detector.detect(image)

    assert len(candidates) == 1
    assert candidates[0].dominant_color == "blue"


def test_detector_ignores_small_red_noise() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    image[50:55, 120:125] = [255, 0, 0]

    detector = TrafficSignCandidateDetector(min_area_px=100.0)

    candidates = detector.detect(image)

    assert candidates == ()


def test_detector_ignores_elongated_red_region() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    image[80:100, 50:200] = [255, 0, 0]

    detector = TrafficSignCandidateDetector(
        min_area_px=100.0,
        min_aspect_ratio=0.5,
        max_aspect_ratio=1.5,
    )

    candidates = detector.detect(image)

    assert candidates == ()


def test_detector_rejects_non_rgb_image() -> None:
    image = np.zeros((200, 300), dtype=np.uint8)

    detector = TrafficSignCandidateDetector()

    with pytest.raises(
        ValueError,
        match="image must be an RGB uint8 array",
    ):
        detector.detect(image)


def test_detector_rejects_non_uint8_image() -> None:
    image = np.zeros((200, 300, 3), dtype=np.float32)

    detector = TrafficSignCandidateDetector()

    with pytest.raises(
        ValueError,
        match="image must be an RGB uint8 array",
    ):
        detector.detect(image)


def test_recognizer_maps_speed_limit_prediction() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="speed_limit_60",
        confidence=0.95,
    )

    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=0.6,
    )

    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 150.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "speed_limit"
    assert result.state == "60"
    assert result.confidence == pytest.approx(0.95)

def test_recognizer_maps_stop_prediction() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="stop",
        confidence=0.96,
    )

    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=0.6,
    )

    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 150.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "stop_sign"
    assert result.state == "active"
    assert result.confidence == pytest.approx(0.96)
    assert result.bounding_box == (
        100.0,
        50.0,
        150.0,
        100.0,
    )

def test_recognizer_clips_bounding_box_to_image() -> None:
    image = np.zeros((100, 120, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="stop",
        confidence=0.95,
    )

    recognizer = TrafficSignRecognizer(classifier)

    candidate = TrafficSignCandidate(
        bounding_box=(-10.0, 20.0, 140.0, 90.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.bounding_box == (
        0.0,
        20.0,
        120.0,
        90.0,
    )

def test_recognizer_returns_unknown_for_low_confidence() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="speed_limit_60",
        confidence=0.4,
    )

    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=0.6,
    )

    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 150.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "unknown_sign"
    assert result.state == "unknown"
    assert result.confidence == pytest.approx(0.4)


def test_recognizer_returns_unknown_for_unsupported_label() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="animal_crossing",
        confidence=0.95,
    )

    recognizer = TrafficSignRecognizer(classifier)

    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 150.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "unknown_sign"
    assert result.state == "unknown"
    assert result.confidence == pytest.approx(0.95)


def test_recognizer_crops_candidate_before_classification() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="no_entry",
        confidence=0.9,
    )

    recognizer = TrafficSignRecognizer(classifier)

    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 160.0, 120.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert classifier.last_image is not None
    assert classifier.last_image.shape == (84, 72, 3)

    assert result.condition_type == "no_entry"
    assert result.state == "active"
    assert result.confidence == pytest.approx(0.9)

    assert result.bounding_box == (
        100.0,
        50.0,
        160.0,
        120.0,
    )

def test_pipeline_detects_and_recognizes_sign() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    # Create a synthetic red square that the candidate detector can find.
    image[50:100, 120:170] = [255, 0, 0]

    detector = TrafficSignCandidateDetector(
        min_area_px=100.0,
    )

    classifier = FakeTrafficSignClassifier(
        label="speed_limit_60",
        confidence=0.95,
    )

    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=0.6,
    )

    pipeline = TrafficSignPipeline(
        detector,
        recognizer,
    )

    conditions = pipeline.process(image)

    assert len(conditions) == 1

    condition = conditions[0]

    assert condition.condition_type == "speed_limit"
    assert condition.state == "60"
    assert condition.confidence == pytest.approx(0.95)


def test_pipeline_returns_empty_tuple_when_no_candidate_exists() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    detector = TrafficSignCandidateDetector(
        min_area_px=100.0,
    )

    classifier = FakeTrafficSignClassifier(
        label="speed_limit_60",
        confidence=0.95,
    )

    recognizer = TrafficSignRecognizer(classifier)

    pipeline = TrafficSignPipeline(
        detector,
        recognizer,
    )

    conditions = pipeline.process(image)

    assert conditions == ()


def test_pipeline_drops_unknown_signs_by_default() -> None:
    """Colour blobs that are not recognised signs should not reach planning."""

    image = np.zeros((200, 300, 3), dtype=np.uint8)
    image[50:100, 120:170] = [255, 0, 0]

    detector = TrafficSignCandidateDetector(
        min_area_px=100.0,
    )
    classifier = FakeTrafficSignClassifier(
        label="animal_crossing",
        confidence=0.95,
    )
    recognizer = TrafficSignRecognizer(classifier)
    pipeline = TrafficSignPipeline(
        detector,
        recognizer,
    )

    assert pipeline.process(image) == ()


def test_recognizer_rejects_prediction_with_incompatible_sign_color() -> None:
    """Red candidates cannot become blue mandatory-direction signs."""

    image = np.zeros((200, 300, 3), dtype=np.uint8)
    classifier = FakeTrafficSignClassifier(
        label="mandatory_keep_right",
        confidence=0.99,
    )
    recognizer = TrafficSignRecognizer(classifier)
    candidate = TrafficSignCandidate(
        bounding_box=(100.0, 50.0, 150.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "unknown_sign"
    assert result.state == "unknown"


@pytest.mark.parametrize(
    "min_area_px",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_detector_rejects_non_finite_min_area(
    min_area_px: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="min_area_px must be finite and positive",
    ):
        TrafficSignCandidateDetector(
            min_area_px=min_area_px,
        )


@pytest.mark.parametrize(
    "min_aspect_ratio",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_detector_rejects_non_finite_min_aspect_ratio(
    min_aspect_ratio: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="min_aspect_ratio must be finite and positive",
    ):
        TrafficSignCandidateDetector(
            min_aspect_ratio=min_aspect_ratio,
        )


@pytest.mark.parametrize(
    "max_aspect_ratio",
    [
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_detector_rejects_non_finite_max_aspect_ratio(
    max_aspect_ratio: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="max_aspect_ratio must be finite",
    ):
        TrafficSignCandidateDetector(
            max_aspect_ratio=max_aspect_ratio,
        )


@pytest.mark.parametrize(
    "shape",
    [
        (0, 100, 3),
        (100, 0, 3),
    ],
)
def test_detector_rejects_zero_sized_image(
    shape: tuple[int, int, int],
) -> None:
    image = np.zeros(
        shape,
        dtype=np.uint8,
    )

    detector = TrafficSignCandidateDetector()

    with pytest.raises(
        ValueError,
        match="image height and width must be positive",
    ):
        detector.detect(image)


def test_traffic_sign_cnn_accepts_48x48_input() -> None:
    model = TrafficSignCNN(num_classes=43)

    image_batch = torch.zeros(
        (1, 3, 48, 48),
        dtype=torch.float32,
    )

    output = model(image_batch)

    assert output.shape == (1, 43)


def test_gtsrb_classifier_runs_real_cnn_path(
    tmp_path,
) -> None:
    model = TrafficSignCNN(num_classes=43)

    # Make the model deterministic.
    for parameter in model.parameters():
        torch.nn.init.zeros_(parameter)

    weights_path = tmp_path / "traffic_sign_test.pt"

    torch.save(
        model.state_dict(),
        weights_path,
    )

    classifier = GTSRBTrafficSignClassifier(
        weights_path,
        device="cpu",
    )

    image = np.zeros(
        (80, 60, 3),
        dtype=np.uint8,
    )

    prediction = classifier.predict(image)

    assert prediction.label == "unknown"
    assert prediction.confidence == pytest.approx(
        1.0 / 43.0,
    )

def test_recognizer_rejects_candidate_near_image_edge() -> None:
    image = np.zeros((200, 300, 3), dtype=np.uint8)

    classifier = FakeTrafficSignClassifier(
        label="speed_limit_30",
        confidence=0.99,
    )

    recognizer = TrafficSignRecognizer(classifier)

    candidate = TrafficSignCandidate(
        bounding_box=(260.0, 50.0, 300.0, 100.0),
        dominant_color="red",
    )

    result = recognizer.recognize(image, candidate)

    assert result.condition_type == "unknown_sign"
    assert result.state == "unknown"
    assert result.confidence == pytest.approx(0.0)
