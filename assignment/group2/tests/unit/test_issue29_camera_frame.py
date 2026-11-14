"""Issue #29 regression tests: camera extrinsics and the ego-frame distance."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

from group2_autonomy.core.types import Detection, PerceptionResult
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator
from group2_autonomy.planning.basic_planner import BasicPlanner

REPO = Path(__file__).resolve().parents[2]
CONTROLLER_DIR = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
EVIDENCE = REPO / "docs" / "issue29-evidence" / "issue29-rootcause-20261022-a1"

# r3c recorded geometry (docs/issue21-evidence/.../run-normal-F-left-r3c).
# This is the detector box that produced the false stop; the issue #29
# Supervisor probe reproduced it frame-for-frame.
R3C_BBOX = (0.32, 101.09, 115.45, 174.93)
R3C_DISTANCE_M = 4.876779070459522
R3C_LATERAL_M = (0.7400545686053027, 2.6634044617475308)
R3C_PATH = (
    (0.0, 0.0),
    (0.9983675329020341, 0.042357792012342375),
    (1.9965561830220064, -0.006666345509941059),
    (2.9913596151017043, -0.10768015731100089),
    (3.983575440273315, -0.23183492476660453),
    (4.973716312523647, -0.37181065323175555),
    (5.555439155998924, -0.4577928149792063),
)

HORIZONTAL_FOV_RAD = 1.0
IMAGE_WIDTH_PX = 320
IMAGE_HEIGHT_PX = 180
VERTICAL_FOV_RAD = 2.0 * math.atan(
    (IMAGE_HEIGHT_PX / IMAGE_WIDTH_PX) * math.tan(HORIZONTAL_FOV_RAD / 2.0)
)


def _camera_geometry():
    sys.path.insert(0, str(CONTROLLER_DIR))
    try:
        import camera_geometry
    finally:
        sys.path.remove(str(CONTROLLER_DIR))
    return camera_geometry


def _estimator(camera_height_m: float, forward_offset_m: float) -> GroundPlaneDistanceEstimator:
    return GroundPlaneDistanceEstimator(
        camera_height_m=camera_height_m,
        vertical_fov_rad=VERTICAL_FOV_RAD,
        horizontal_fov_rad=HORIZONTAL_FOV_RAD,
        camera_pitch_rad=0.0,
        camera_forward_offset_m=forward_offset_m,
    )


def _estimate(camera_height_m: float, forward_offset_m: float, bbox=R3C_BBOX) -> Detection:
    detection = Detection(bounding_box=bbox, class_name="vehicle", confidence=0.62)
    return _estimator(camera_height_m, forward_offset_m).estimate(
        detection, image_height_px=IMAGE_HEIGHT_PX, image_width_px=IMAGE_WIDTH_PX)


def _planner() -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.5,
                        stop_distance_m=5.0, slow_distance_m=10.0)


def _speed(detection: Detection, path=R3C_PATH) -> float:
    planner = _planner()
    perception = PerceptionResult(timestamp=0.0, detections=(detection,),
                                  hazard_detections=None)
    return float(planner._speed_from_obstacles(perception, path))


def test_measured_extrinsics_remove_the_false_stop_from_issue_29() -> None:
    """The r3c detection no longer commands 0 m/s once the frame is correct."""
    camera = _camera_geometry()
    fixed = _estimate(camera.CAMERA_HEIGHT_M, camera.CAMERA_FORWARD_OFFSET_M)

    assert fixed.distance_m == pytest.approx(7.644, abs=0.01)
    assert fixed.lateral_bounds_m[0] == pytest.approx(0.901, abs=0.01)
    assert fixed.distance_m > 5.0
    assert _speed(fixed) == pytest.approx(13.219, abs=0.05)


def test_published_extrinsics_reproduce_the_stop_that_issue_29_reports() -> None:
    """Guard the regression: the old 1.40 m / no-offset frame still stops."""
    old = _estimate(1.40, 0.0)

    assert old.distance_m == pytest.approx(4.828, abs=0.01)
    assert _speed(old) == 0.0


def test_recorded_detection_values_reproduce_the_stop() -> None:
    """The values written to the r3c trace are still a stop for the same path."""
    recorded = Detection(bounding_box=R3C_BBOX, class_name="vehicle", confidence=0.62,
                         distance_m=R3C_DISTANCE_M, lateral_bounds_m=R3C_LATERAL_M)
    assert _speed(recorded) == 0.0


def test_camera_height_alone_removes_the_stop() -> None:
    """The calibration defect the issue predicted is sufficient on its own."""
    camera = _camera_geometry()
    height_only = _estimate(camera.CAMERA_HEIGHT_M, 0.0)

    assert height_only.distance_m == pytest.approx(5.924, abs=0.01)
    assert _speed(height_only) > 0.0


def test_vehicle_inside_the_corridor_still_stops() -> None:
    """Negative control: a vehicle in the planned corridor must still stop the car."""
    blocker = Detection(bounding_box=(150.0, 120.0, 200.0, 179.0), class_name="vehicle",
                        confidence=0.8, distance_m=4.6, lateral_bounds_m=(-0.4, 0.5))
    planner = _planner()
    perception = PerceptionResult(timestamp=0.0, detections=(blocker,),
                                  hazard_detections=None)

    assert planner._obstacle_overlaps_path(blocker, R3C_PATH) is True
    assert planner._speed_from_obstacles(perception, R3C_PATH) == 0.0


def test_vehicle_in_the_target_lane_reduces_speed_but_is_not_ignored() -> None:
    """Negative control: the A4 control car at 7.8 m is seen and slows the car."""
    camera = _camera_geometry()
    fixed = _estimate(camera.CAMERA_HEIGHT_M, camera.CAMERA_FORWARD_OFFSET_M,
                      bbox=(149.68, 133.65, 248.58, 172.83))
    planner = _planner()
    perception = PerceptionResult(timestamp=0.0, detections=(fixed,),
                                  hazard_detections=None)

    assert fixed.distance_m == pytest.approx(7.794, abs=0.02)
    assert planner._obstacle_overlaps_path(fixed, R3C_PATH) is True
    speed = planner._speed_from_obstacles(perception, R3C_PATH)
    assert 0.0 < speed < 25.0


def test_forward_offset_shifts_distance_without_scaling_lateral_bounds() -> None:
    """The offset is a translation: distance moves by it, lateral does not."""
    without = _estimate(1.7178, 0.0)
    with_offset = _estimate(1.7178, 1.72)

    assert with_offset.distance_m == pytest.approx(without.distance_m + 1.72)
    assert with_offset.lateral_bounds_m == pytest.approx(without.lateral_bounds_m)


@pytest.mark.parametrize("offset_m", [-0.1, float("nan"), float("inf")])
def test_estimator_rejects_invalid_forward_offset(offset_m: float) -> None:
    """The offset is a metric distance from the camera to the origin."""
    with pytest.raises(ValueError, match="camera_forward_offset_m"):
        _estimator(1.7178, offset_m)


def test_camera_geometry_matches_the_measured_probe() -> None:
    """The controller constants must equal the values measured by the probe."""
    camera = _camera_geometry()
    assert camera.CAMERA_HEIGHT_M == pytest.approx(1.7178, abs=1e-4)
    assert camera.CAMERA_PITCH_RAD == pytest.approx(0.0, abs=1e-9)
    assert camera.CAMERA_FORWARD_OFFSET_M == pytest.approx(1.72, abs=1e-6)
    # Closest ground distance a level camera at this height can see.
    assert camera.near_blind_distance_m() == pytest.approx(5.588, abs=0.01)

    record = EVIDENCE / "probe" / "probe_record.json"
    if not record.is_file():
        pytest.skip("probe record not present")
    probe = json.loads(record.read_text(encoding="utf-8"))
    assert camera.CAMERA_FORWARD_OFFSET_M == pytest.approx(
        probe["camera_in_ego_frame"]["forward_m"], abs=1e-6)
    assert camera.CAMERA_PITCH_RAD == pytest.approx(
        probe["camera_axis_in_ego_frame"]["x"]["pitch_down_rad"], abs=1e-9)
    assert camera.CAMERA_HEIGHT_M == pytest.approx(
        probe["camera"]["position"][2] - 0.021, abs=1e-3)
