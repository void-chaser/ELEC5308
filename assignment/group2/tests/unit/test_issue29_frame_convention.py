"""Issue #29 round 2 — one ground-measurement frame for every producer.

These tests pin the coordinate convention that round 1 only half-applied: lane
geometry, hazard geometry, stop lines, ground distances and the overlay inverse
all report (forward, lateral) in the VEHICLE frame, i.e. measured from the
vehicle origin, with the camera-to-origin offset applied as a pure forward
translation.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

from group2_autonomy.core.types import Detection, ImageFrame, LaneResult
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator
from group2_autonomy.perception.lane import LaneDetector
from group2_autonomy.planning import BasicPlanner

REPO = Path(__file__).resolve().parents[2]
CONTROLLER_DIR = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

from group2_demo import project_ground_point_to_pixel

IMAGE_WIDTH = 320
IMAGE_HEIGHT = 180
HFOV = 1.0
VFOV = 2.0 * math.atan((IMAGE_HEIGHT / IMAGE_WIDTH) * math.tan(HFOV / 2.0))
CAMERA_HEIGHT_M = 1.7178
CAMERA_OFFSET_M = 1.72


def _camera_info(offset_m: float | None = CAMERA_OFFSET_M) -> dict:
    info = {
        "width": IMAGE_WIDTH,
        "height": IMAGE_HEIGHT,
        "projection_model": "perspective",
        "horizontal_fov_rad": HFOV,
        "vertical_fov_rad": VFOV,
        "camera_height_m": CAMERA_HEIGHT_M,
        "camera_pitch_rad": 0.0,
    }
    if offset_m is not None:
        info["camera_forward_offset_m"] = offset_m
    return info


def _frame(offset_m: float | None = CAMERA_OFFSET_M) -> ImageFrame:
    return ImageFrame(
        image=__import__("numpy").zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype="uint8"),
        timestamp=0.0,
        frame_id=0,
        camera_info=_camera_info(offset_m),
    )


def _project(pixel, offset_m: float):
    return LaneDetector._pixel_to_local_ground(
        pixel,
        image_width=IMAGE_WIDTH,
        image_height=IMAGE_HEIGHT,
        horizontal_fov_rad=HFOV,
        vertical_fov_rad=VFOV,
        camera_height_m=CAMERA_HEIGHT_M,
        camera_pitch_rad=0.0,
        camera_forward_offset_m=offset_m,
    )


def _estimator(offset_m: float) -> GroundPlaneDistanceEstimator:
    return GroundPlaneDistanceEstimator(
        camera_height_m=CAMERA_HEIGHT_M,
        vertical_fov_rad=VFOV,
        horizontal_fov_rad=HFOV,
        camera_pitch_rad=0.0,
        camera_forward_offset_m=offset_m,
    )


PIXELS = ((160.0, 150.0), (60.0, 165.0), (250.0, 158.0), (160.0, 120.0))


@pytest.mark.parametrize("pixel", PIXELS)
def test_forward_offset_is_a_pure_forward_translation(pixel) -> None:
    camera_frame = _project(pixel, 0.0)
    vehicle_frame = _project(pixel, CAMERA_OFFSET_M)

    assert camera_frame is not None and vehicle_frame is not None
    assert vehicle_frame[0] == pytest.approx(camera_frame[0] + CAMERA_OFFSET_M, abs=1e-9)
    # Lateral is unchanged: the offset has no lateral component.
    assert vehicle_frame[1] == pytest.approx(camera_frame[1], abs=1e-12)


@pytest.mark.parametrize("pixel", PIXELS)
def test_default_offset_reproduces_the_legacy_output_exactly(pixel) -> None:
    implicit = LaneDetector._pixel_to_local_ground(
        pixel,
        image_width=IMAGE_WIDTH,
        image_height=IMAGE_HEIGHT,
        horizontal_fov_rad=HFOV,
        vertical_fov_rad=VFOV,
        camera_height_m=CAMERA_HEIGHT_M,
        camera_pitch_rad=0.0,
    )
    explicit = _project(pixel, 0.0)

    assert implicit == explicit


def test_projection_metadata_publishes_the_offset_and_defaults_to_zero() -> None:
    published = LaneDetector._get_projection_metadata(_frame(CAMERA_OFFSET_M))
    defaulted = LaneDetector._get_projection_metadata(_frame(None))
    rejected = LaneDetector._get_projection_metadata(_frame(-0.5))

    assert published is not None and published[4] == pytest.approx(CAMERA_OFFSET_M)
    assert defaulted is not None and defaulted[4] == 0.0
    # A negative forward offset is not a valid camera mount: fail closed.
    assert rejected is None


def test_lane_points_and_ground_distance_share_the_vehicle_frame() -> None:
    """The estimator's distance and the lane projection must agree at one pixel."""

    pixel = (160.0, 150.0)
    forward_m, lateral_m = _project(pixel, CAMERA_OFFSET_M)
    assert abs(lateral_m) < 0.05

    detection = Detection(
        bounding_box=(150.0, 100.0, 170.0, pixel[1]), class_name="vehicle", confidence=0.6
    )
    estimated = _estimator(CAMERA_OFFSET_M).estimate(
        detection, image_height_px=IMAGE_HEIGHT, image_width_px=IMAGE_WIDTH
    )

    # Bottom-centre of the bbox is the ground contact, so both producers must
    # report the same station for it, measured from the vehicle origin.
    assert estimated.distance_m == pytest.approx(forward_m, abs=1e-6)


def test_first_pixel_row_below_the_horizon_is_the_near_blind_distance() -> None:
    """Anything nearer than this saturates, which is why the flag exists."""

    # The last image row is already one row inside the blind zone, so the two
    # numbers differ by the row quantisation (about 1 %).
    blind_m = CAMERA_HEIGHT_M / math.tan(VFOV / 2.0) + CAMERA_OFFSET_M
    detection = Detection(
        bounding_box=(0.0, 0.0, IMAGE_WIDTH - 1.0, IMAGE_HEIGHT - 1.0),
        class_name="vehicle",
        confidence=0.5,
    )
    estimated = _estimator(CAMERA_OFFSET_M).estimate(
        detection, image_height_px=IMAGE_HEIGHT, image_width_px=IMAGE_WIDTH
    )

    assert estimated.distance_m == pytest.approx(blind_m, rel=1.5e-2)
    assert estimated.ground_contact_visible is False


def test_estimator_reports_ground_contact_visibility_and_truncation() -> None:
    estimator = _estimator(CAMERA_OFFSET_M)
    visible = estimator.estimate(
        Detection(bounding_box=(60.0, 90.0, 200.0, 174.0), class_name="vehicle",
                  confidence=0.5),
        image_height_px=IMAGE_HEIGHT, image_width_px=IMAGE_WIDTH,
    )
    clipped_bottom = estimator.estimate(
        Detection(bounding_box=(60.0, 90.0, 200.0, IMAGE_HEIGHT - 1.0),
                  class_name="vehicle", confidence=0.5),
        image_height_px=IMAGE_HEIGHT, image_width_px=IMAGE_WIDTH,
    )
    clipped_left = estimator.estimate(
        Detection(bounding_box=(0.0, 90.0, 120.0, 174.0), class_name="vehicle",
                  confidence=0.5),
        image_height_px=IMAGE_HEIGHT, image_width_px=IMAGE_WIDTH,
    )

    assert visible.ground_contact_visible is True
    assert visible.truncated_left is False and visible.truncated_right is False
    # The bbox bottom row is the last row: the contact is inside the near blind
    # zone, so the distance is only an upper bound.
    assert clipped_bottom.ground_contact_visible is False
    assert clipped_bottom.distance_m == pytest.approx(
        CAMERA_HEIGHT_M / math.tan(VFOV / 2.0) + CAMERA_OFFSET_M, rel=1.5e-2)
    assert clipped_left.truncated_left is True
    assert clipped_left.ground_contact_visible is True


def test_overlay_inverse_round_trip_stays_within_one_pixel() -> None:
    camera_info = _camera_info(CAMERA_OFFSET_M)
    for pixel in PIXELS:
        point = _project(pixel, CAMERA_OFFSET_M)
        assert point is not None
        restored = project_ground_point_to_pixel(point, camera_info)
        assert restored is not None
        assert abs(restored[0] - pixel[0]) <= 1
        assert abs(restored[1] - pixel[1]) <= 1


LANE_SLOPE = 0.5


def _slanted_lane(shift_m: float = 0.0) -> LaneResult:
    """A straight lane with lateral slope LANE_SLOPE, sampled every 4 m.

    shift_m moves every sample nearer by that distance without changing its
    lateral value, i.e. it reproduces exactly the camera-frame lane array that
    the round-1 producers emitted for the same physical markings.
    """

    def boundary(base_lateral_m: float) -> tuple[tuple[float, float], ...]:
        return tuple(
            (forward - shift_m, base_lateral_m + LANE_SLOPE * (forward - 20.0))
            for forward in (4.0, 8.0, 12.0, 16.0)
        )

    left = boundary(1.75)
    right = boundary(-1.75)
    centre = tuple(
        ((l[0] + r[0]) / 2.0, (l[1] + r[1]) / 2.0) for l, r in zip(left, right)
    )
    return LaneResult(
        left_boundary=left, right_boundary=right, centreline=centre, confidence=0.9
    )


def test_obstacle_lane_corridor_is_sampled_at_the_ego_frame_station() -> None:
    """Mixing a camera-frame lane with a vehicle-frame detection flips the verdict."""

    planner = BasicPlanner()
    station_m = 12.0
    # Lane centre at the detection station, in the vehicle frame.
    lane_centre_m = LANE_SLOPE * (station_m - 20.0)

    ego_lane = _slanted_lane()
    camera_lane = _slanted_lane(shift_m=CAMERA_OFFSET_M)
    assert planner._boundary_lateral_at_forward(
        ego_lane.centreline, station_m
    ) == pytest.approx(lane_centre_m)
    # The camera-frame array evaluated at the same station reports the lateral of
    # a point 1.72 m further ahead, i.e. it is biased by offset * slope.
    stale_centre_m = planner._boundary_lateral_at_forward(camera_lane.centreline, station_m)
    assert stale_centre_m == pytest.approx(lane_centre_m + CAMERA_OFFSET_M * LANE_SLOPE)

    detection = Detection(
        bounding_box=(120.0, 150.0, 180.0, 170.0),
        class_name="vehicle",
        confidence=0.6,
        distance_m=station_m,
        lateral_bounds_m=(lane_centre_m + 2.30, lane_centre_m + 2.60),
    )
    # 2.30 m from the lane centre is outside the 1.75 + 0.35 m corridor.
    assert planner._obstacle_overlaps_lane(detection, ego_lane) is False
    # The 0.86 m station error of the mixed pair moves the corridor onto it.
    assert planner._obstacle_overlaps_lane(detection, camera_lane) is True
