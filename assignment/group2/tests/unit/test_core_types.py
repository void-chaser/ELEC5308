"""Tests for simulator-independent shared data structures."""

import numpy as np
import pytest

from group2_autonomy.core import (
    ControlCommand,
    Detection,
    ImageFrame,
    NavigationGoal,
    PerceptionResult,
    SegmentationResult,
    TrafficCondition,
)


def test_image_frame_accepts_rgb_image() -> None:
    """A valid RGB image should create an ImageFrame."""
    image = np.zeros((48, 64, 3), dtype=np.uint8)

    frame = ImageFrame(image=image, timestamp=1.5, frame_id=7)

    assert frame.image is image
    assert frame.timestamp == 1.5
    assert frame.frame_id == 7


def test_image_frame_rejects_non_rgb_image() -> None:
    """An image without three colour channels should be rejected."""
    image = np.zeros((48, 64), dtype=np.uint8)

    with pytest.raises(ValueError, match="shape"):
        ImageFrame(image=image, timestamp=0.0, frame_id=0)


@pytest.mark.parametrize(
    ("steering", "throttle", "brake"),
    [
        (1.1, 0.0, 0.0),
        (0.0, -0.1, 0.0),
        (0.0, 0.0, 1.1),
    ],
)
def test_control_command_rejects_values_outside_normalised_ranges(
    steering: float,
    throttle: float,
    brake: float,
) -> None:
    """Control values outside their documented ranges should be rejected."""
    with pytest.raises(ValueError):
        ControlCommand(
            steering=steering,
            throttle=throttle,
            brake=brake,
            timestamp=0.0,
        )


def test_detection_rejects_reversed_bounding_box() -> None:
    """Bounding-box minimum coordinates must not exceed maximum coordinates."""
    with pytest.raises(ValueError, match="bounding_box"):
        Detection(
            bounding_box=(20.0, 10.0, 5.0, 30.0),
            class_name="vehicle",
            confidence=0.9,
        )


def test_segmentation_result_rejects_non_2d_mask() -> None:
    """A semantic segmentation mask must contain one class per pixel."""
    mask = np.zeros((48, 64, 3), dtype=np.uint8)

    with pytest.raises(ValueError, match="two-dimensional"):
        SegmentationResult(mask=mask, class_mapping={0: "road"}, timestamp=0.0)


def test_navigation_goal_requires_destination_information() -> None:
    """A navigation goal must contain a position or waypoints."""
    with pytest.raises(ValueError, match="position or waypoints"):
        NavigationGoal()


def test_perception_result_uses_empty_collections_by_default() -> None:
    """Missing detections should be represented by empty collections."""
    result = PerceptionResult(timestamp=0.0)

    assert result.detections == ()
    assert result.traffic_conditions == ()

@pytest.mark.parametrize(
    "distance_m",
    [
        float("nan"),
        float("inf"),
        float("-inf"),
    ],
)
def test_traffic_condition_rejects_non_finite_distance(distance_m):
    with pytest.raises(ValueError, match="distance_m must be finite"):
        TrafficCondition(
            condition_type="traffic_sign",
            state="speed_limit_50",
            confidence=0.9,
            distance_m=distance_m,
        )
