"""Unit tests for the baseline drivable-area segmenter."""

import numpy as np

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.segmentation import DrivableAreaSegmenter


def test_segmenter_returns_correct_mask_shape() -> None:
    """Segmentation mask should match the input image height and width."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=1.0,
        frame_id=0,
    )

    segmenter = DrivableAreaSegmenter()
    result = segmenter.segment(frame)

    assert result.mask.shape == (480, 640)
    assert result.mask.dtype == np.uint8
    assert result.timestamp == 1.0


def test_segmenter_detects_simple_gray_drivable_region() -> None:
    """A simple gray road region inside the ROI should be marked drivable."""

    image = np.zeros((480, 640, 3), dtype=np.uint8)

    image[300:480, 120:520] = (120, 120, 120)

    frame = ImageFrame(
        image=image,
        timestamp=2.0,
        frame_id=1,
    )

    segmenter = DrivableAreaSegmenter()
    result = segmenter.segment(frame)

    assert result.mask[400, 320] == 1
    assert result.class_mapping[0] == "background"
    assert result.class_mapping[1] == "drivable_area"


def test_segmenter_keeps_upper_image_as_background() -> None:
    """Pixels above the road ROI should remain background."""

    image = np.full((480, 640, 3), 120, dtype=np.uint8)

    frame = ImageFrame(
        image=image,
        timestamp=3.0,
        frame_id=2,
    )

    segmenter = DrivableAreaSegmenter()
    result = segmenter.segment(frame)

    assert result.mask[100, 320] == 0