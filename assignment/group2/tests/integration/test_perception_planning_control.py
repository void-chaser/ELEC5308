"""Integration tests for perception, planning, and control."""

import math

import cv2
import numpy as np
import pytest

from group2_autonomy.control import BasicController
from group2_autonomy.core import (
    ImageFrame,
    PerceptionResult,
    VehicleState,
)
from group2_autonomy.perception.lane import LaneDetector
from group2_autonomy.planning import BasicPlanner


def _max_linear_residual(
    points: tuple[tuple[float, float], ...],
) -> float:
    """Return the maximum lateral residual from a best-fit straight line."""

    point_array = np.asarray(
        points,
        dtype=float,
    )

    forward_values = point_array[:, 0]
    lateral_values = point_array[:, 1]

    linear_fit = np.polyfit(
        forward_values,
        lateral_values,
        deg=1,
    )

    fitted_lateral = np.polyval(
        linear_fit,
        forward_values,
    )

    residuals = np.abs(
        lateral_values - fitted_lateral
    )

    return float(np.max(residuals))


def test_perception_planning_control_pipeline() -> None:
    """Test lateral sign through the perception-planning-control pipeline."""

    width = 640
    height = 480

    image = np.zeros(
        (height, width, 3),
        dtype=np.uint8,
    )

    # Create a lane deliberately shifted to the vehicle's right.
    # Image centre is x = 320.
    # Under the shared convention:
    # +x = forward
    # +y = left
    # therefore a lane to the right should have negative lateral values.
    cv2.line(
        image,
        (230, 479),
        (330, 288),
        (255, 255, 255),
        8,
    )

    cv2.line(
        image,
        (510, 479),
        (410, 288),
        (255, 255, 255),
        8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=1.0,
        frame_id=0,
        camera_info={
            "width": width,
            "height": height,
            "projection_model": "perspective",
            "horizontal_fov_rad": 1.0,
            "vertical_fov_rad": 0.75,
            "camera_height_m": 1.4,
            "camera_pitch_rad": 0.0,
        },
    )

    # Perception
    lane_detector = LaneDetector()
    lane_result = lane_detector.detect(frame)

    assert lane_result.confidence > 0.0
    assert len(lane_result.centreline) >= 2

    for forward_m, lateral_m in lane_result.centreline:
        assert math.isfinite(forward_m)
        assert math.isfinite(lateral_m)
        assert forward_m > 0.0

        # The synthetic lane is to the right of the vehicle,
        # so the lateral coordinate must be negative.
        assert lateral_m < 0.0

    # Catch accidental raw pixel coordinates.
    assert max(
        forward_m
        for forward_m, _ in lane_result.centreline
    ) < 100.0

    perception_result = PerceptionResult(
        timestamp=frame.timestamp,
        lane_result=lane_result,
    )

    vehicle_state = VehicleState(
        speed_mps=2.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )

    # Planning
    planner = BasicPlanner()

    planned_path = planner.plan(
        vehicle_state=vehicle_state,
        perception=perception_result,
    )

    assert len(planned_path.waypoints) > 0
    assert planned_path.target_speed_mps >= 0.0
    assert planned_path.timestamp == perception_result.timestamp

    for forward_m, lateral_m in planned_path.waypoints:
        assert math.isfinite(forward_m)
        assert math.isfinite(lateral_m)

    # The planner must preserve the negative lateral sign.
    assert any(
        lateral_m < 0.0
        for _, lateral_m in planned_path.waypoints
    )

    # Control
    controller = BasicController()

    command = controller.compute(
        vehicle_state=vehicle_state,
        path=planned_path,
    )

    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0
    assert command.timestamp == planned_path.timestamp

    # The lane is to the right, so steering should also be negative.
    assert command.steering < 0.0


def test_curved_lane_planning_control_pipeline() -> None:
    """Test curved lane geometry through perception, planning, and control."""

    width = 640
    height = 480

    image = np.zeros(
        (height, width, 3),
        dtype=np.uint8,
    )

    # Create a gently curved lane bending to the vehicle's right.
    left_boundary = np.array(
        [
            [220, 479],
            [240, 420],
            [270, 360],
            [310, 300],
            [330, 288],
        ],
        dtype=np.int32,
    )

    right_boundary = np.array(
        [
            [500, 479],
            [480, 420],
            [455, 360],
            [430, 300],
            [420, 288],
        ],
        dtype=np.int32,
    )

    cv2.polylines(
        image,
        [left_boundary],
        isClosed=False,
        color=(255, 255, 255),
        thickness=8,
    )

    cv2.polylines(
        image,
        [right_boundary],
        isClosed=False,
        color=(255, 255, 255),
        thickness=8,
    )

    frame = ImageFrame(
        image=image,
        timestamp=2.0,
        frame_id=1,
        camera_info={
            "width": width,
            "height": height,
            "projection_model": "perspective",
            "horizontal_fov_rad": 1.0,
            "vertical_fov_rad": 0.75,
            "camera_height_m": 1.4,
            "camera_pitch_rad": 0.0,
        },
    )

    # Perception
    lane_detector = LaneDetector()
    lane_result = lane_detector.detect(frame)

    assert lane_result.confidence > 0.0

    # Curved lane detection should produce multiple centreline points.
    assert len(lane_result.centreline) > 2

    for forward_m, lateral_m in lane_result.centreline:
        assert math.isfinite(forward_m)
        assert math.isfinite(lateral_m)
        assert forward_m > 0.0

    # Verify that the detected centreline is genuinely curved rather than
    # several collinear points forming a straight diagonal path.
    lane_max_residual = _max_linear_residual(
        lane_result.centreline
    )

    assert lane_max_residual > 0.01

    perception_result = PerceptionResult(
        timestamp=frame.timestamp,
        lane_result=lane_result,
    )

    vehicle_state = VehicleState(
        speed_mps=2.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=2.0,
    )

    # Planning
    planner = BasicPlanner()

    planned_path = planner.plan(
        vehicle_state=vehicle_state,
        perception=perception_result,
    )

    assert len(planned_path.waypoints) > 2
    assert planned_path.timestamp == perception_result.timestamp

    for forward_m, lateral_m in planned_path.waypoints:
        assert math.isfinite(forward_m)
        assert math.isfinite(lateral_m)

    # BasicPlanner smooths and resamples the detected centreline, so the
    # planned path is not expected to exactly match the detector output.
    # Instead, verify that the curved geometry remains non-collinear.
    planned_max_residual = _max_linear_residual(
        planned_path.waypoints
    )

    assert planned_max_residual > 0.01

    # Control
    controller = BasicController()

    command = controller.compute(
        vehicle_state=vehicle_state,
        path=planned_path,
    )

    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0
    assert command.timestamp == planned_path.timestamp

    # The synthetic lane bends to the right,
    # so the controller should generate right steering.
    assert command.steering < 0.0

def _make_validation_vehicle_state(
    speed_mps: float,
    timestamp: float = 10.0,
) -> VehicleState:
    """Create a vehicle state for speed-aware integration validation."""

    return VehicleState(
        speed_mps=speed_mps,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def _make_validation_perception(
    centreline: tuple[tuple[float, float], ...],
    timestamp: float = 10.0,
) -> PerceptionResult:
    """Create a reliable lane result for planning-control validation."""

    from group2_autonomy.core import LaneResult

    return PerceptionResult(
        timestamp=timestamp,
        lane_result=LaneResult(
            centreline=centreline,
            confidence=0.9,
        ),
    )


def _assert_valid_control_command(command) -> None:
    """Check that a control command is finite and within valid limits."""

    assert math.isfinite(command.steering)
    assert math.isfinite(command.throttle)
    assert math.isfinite(command.brake)

    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0


def test_speed_aware_straight_road_validation() -> None:
    """Validate planning and control at the Issue #78 road speeds."""

    validation_speeds = (
        8.33,
        13.89,
        16.67,
        22.22,
    )

    straight_lane = (
        (0.0, 0.0),
        (5.0, 0.0),
        (10.0, 0.0),
        (15.0, 0.0),
        (20.0, 0.0),
        (25.0, 0.0),
        (30.0, 0.0),
    )

    perception = _make_validation_perception(straight_lane)
    controller = BasicController()

    for speed_mps in validation_speeds:
        planner = BasicPlanner(
            cruise_speed_mps=speed_mps,
        )

        vehicle_state = _make_validation_vehicle_state(
            speed_mps=speed_mps,
        )

        planned_path = planner.plan(
            vehicle_state=vehicle_state,
            perception=perception,
        )

        command = controller.compute(
            vehicle_state=vehicle_state,
            path=planned_path,
        )

        assert planned_path.target_speed_mps == pytest.approx(
            speed_mps,
            abs=0.01,
        )

        assert command.steering == pytest.approx(
            0.0,
            abs=1e-9,
        )

        assert command.throttle == pytest.approx(
            0.0,
            abs=0.01,
        )

        assert command.brake == pytest.approx(
            0.0,
            abs=0.01,
        )

        _assert_valid_control_command(command)


def test_high_speed_curve_reduces_target_speed_and_brakes() -> None:
    """A high-speed approach to a bend should request a lower speed."""

    radius_m = 40.0

    curve_lane = tuple(
        (
            radius_m * math.sin(angle),
            radius_m * (1.0 - math.cos(angle)),
        )
        for angle in np.linspace(
            0.0,
            math.radians(35.0),
            12,
        )
    )

    vehicle_state = _make_validation_vehicle_state(
        speed_mps=22.22,
        timestamp=20.0,
    )

    perception = _make_validation_perception(
        curve_lane,
        timestamp=20.0,
    )

    planner = BasicPlanner(
        cruise_speed_mps=22.22,
        smoothing_window=1,
    )

    controller = BasicController()

    planned_path = planner.plan(
        vehicle_state=vehicle_state,
        perception=perception,
    )

    command = controller.compute(
        vehicle_state=vehicle_state,
        path=planned_path,
    )

    # Curvature-aware planning must reduce the requested speed before
    # entering the approximately 40 m radius bend.
    assert planned_path.target_speed_mps < 22.22

    # The vehicle is currently faster than the curve-safe target,
    # so longitudinal control should request braking.
    assert command.throttle == 0.0
    assert command.brake > 0.0

    # The path bends left in the shared +y-left coordinate convention.
    assert command.steering > 0.0

    _assert_valid_control_command(command)


def test_speed_aware_braking_validation() -> None:
    """Validate controlled braking from a higher to a lower road speed."""

    straight_lane = (
        (0.0, 0.0),
        (5.0, 0.0),
        (10.0, 0.0),
        (15.0, 0.0),
        (20.0, 0.0),
        (25.0, 0.0),
        (30.0, 0.0),
    )

    vehicle_state = _make_validation_vehicle_state(
        speed_mps=22.22,
        timestamp=30.0,
    )

    perception = _make_validation_perception(
        straight_lane,
        timestamp=30.0,
    )

    planner = BasicPlanner(
        cruise_speed_mps=16.67,
    )

    controller = BasicController()

    planned_path = planner.plan(
        vehicle_state=vehicle_state,
        perception=perception,
    )

    command = controller.compute(
        vehicle_state=vehicle_state,
        path=planned_path,
    )

    assert planned_path.target_speed_mps == pytest.approx(
        16.67,
        abs=0.01,
    )

    assert command.steering == pytest.approx(
        0.0,
        abs=1e-9,
    )

    assert command.throttle == 0.0
    assert 0.0 < command.brake < 1.0

    _assert_valid_control_command(command)
