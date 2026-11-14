"""Shared pytest fixtures for module and integration tests."""

import numpy as np
import pytest

from group2_autonomy.core import (
    ControlCommand,
    Detection,
    ImageFrame,
    LaneResult,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    SegmentationResult,
    VehicleState,
)


@pytest.fixture
def sample_rgb_image() -> np.ndarray:
    """Return a small synthetic RGB image."""
    return np.zeros((48, 64, 3), dtype=np.uint8)


@pytest.fixture
def sample_image_frame(sample_rgb_image: np.ndarray) -> ImageFrame:
    """Return a simulator-independent camera frame."""
    return ImageFrame(
        image=sample_rgb_image,
        timestamp=1.0,
        frame_id=1,
        camera_info={
            "width": 64,
            "height": 48,
            "colour_order": "RGB",
        },
    )


@pytest.fixture
def sample_vehicle_state() -> VehicleState:
    """Return a vehicle moving forward in local coordinates."""
    return VehicleState(
        speed_mps=5.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )


@pytest.fixture
def sample_lane_result() -> LaneResult:
    """Return simple parallel lane boundaries and a centreline."""
    return LaneResult(
        left_boundary=((0.0, 1.8), (5.0, 1.8), (10.0, 1.8)),
        right_boundary=((0.0, -1.8), (5.0, -1.8), (10.0, -1.8)),
        centreline=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)),
        lateral_offset_m=0.0,
        heading_error_rad=0.0,
        confidence=0.95,
    )


@pytest.fixture
def sample_segmentation_result() -> SegmentationResult:
    """Return a small two-class semantic segmentation result."""
    mask = np.zeros((48, 64), dtype=np.uint8)
    mask[24:, :] = 1

    return SegmentationResult(
        mask=mask,
        class_mapping={0: "background", 1: "road"},
        timestamp=1.0,
    )


@pytest.fixture
def sample_detection() -> Detection:
    """Return one tracked vehicle detection."""
    return Detection(
        bounding_box=(20.0, 10.0, 40.0, 35.0),
        class_name="vehicle",
        confidence=0.9,
        tracking_id=1,
        distance_m=12.0,
    )


@pytest.fixture
def sample_perception_result(
    sample_lane_result: LaneResult,
    sample_segmentation_result: SegmentationResult,
    sample_detection: Detection,
) -> PerceptionResult:
    """Return a combined perception result."""
    return PerceptionResult(
        timestamp=1.0,
        lane_result=sample_lane_result,
        segmentation_result=sample_segmentation_result,
        detections=(sample_detection,),
    )


@pytest.fixture
def sample_navigation_goal() -> NavigationGoal:
    """Return a local destination in front of the vehicle."""
    return NavigationGoal(position=(20.0, 0.0))


@pytest.fixture
def sample_planned_path() -> PlannedPath:
    """Return a straight local path."""
    return PlannedPath(
        waypoints=((0.0, 0.0), (5.0, 0.0), (10.0, 0.0)),
        target_speed_mps=5.0,
        timestamp=1.0,
    )


@pytest.fixture
def sample_control_command() -> ControlCommand:
    """Return a valid normalised vehicle command."""
    return ControlCommand(
        steering=0.1,
        throttle=0.3,
        brake=0.0,
        timestamp=1.0,
    )