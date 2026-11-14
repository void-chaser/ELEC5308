import numpy as np
from elec5308_detection.postprocess import DetectionResult, non_max_suppression


def test_removes_obvious_duplicate():
    boxes = np.array([[0,0,10,10], [1,1,11,11], [30,30,40,40]], dtype=float)
    scores = np.array([0.95, 0.80, 0.70])
    result = non_max_suppression(boxes, scores, 0.5, 0.5)
    assert isinstance(result, DetectionResult)
    assert result.indices.tolist() == [0, 2]


def test_confidence_filtering():
    boxes = np.array([[0,0,10,10], [20,20,30,30]], dtype=float)
    scores = np.array([0.49, 0.50])
    result = non_max_suppression(boxes, scores, 0.5, 0.5)
    assert result.indices.tolist() == [1]


def test_empty_input():
    result = non_max_suppression(np.empty((0,4)), np.empty((0,)), 0.5, 0.5)
    assert result.indices.shape == (0,)
    assert result.boxes.shape == (0,4)
    assert result.scores.shape == (0,)
