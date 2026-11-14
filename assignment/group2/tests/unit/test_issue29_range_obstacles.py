"""Issue #29 round 3: range obstacles, the path corridor and bumper clearance."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from group2_autonomy.core import Detection, PerceptionResult, RangeScan
from group2_autonomy.perception.range_obstacles import (
    BEAM_CLUSTER_GAP_M,
    MAX_SCAN_RANGE_M,
    RangeObstacleExtractor,
    cluster_points,
    fuse_range_scan,
    path_with_tangent_extension,
    point_to_polyline_distance,
    scan_points,
)
from group2_autonomy.planning.basic_planner import BasicPlanner
from group2_autonomy.planning.lane_change import LaneChangePlanner, TargetLaneObservation

REPO = Path(__file__).resolve().parents[2]
FIXTURES = Path(__file__).resolve().parent / "fixtures" / "issue29_round3_scans.json"

MOUNT_FORWARD_M = 3.91
FRONT_OVERHANG_M = 3.6775
CRUISE_MPS = 25.0
STEP_RAD = math.pi / 180.0
ANGLE_MIN_RAD = math.pi / 2.0 - 0.5 * STEP_RAD

CAMERA_INFO = {
    "width": 320,
    "height": 180,
    "projection_model": "perspective",
    "horizontal_fov_rad": 1.0,
    "vertical_fov_rad": 2.0 * math.atan((180 / 320) * math.tan(0.5)),
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
}


def make_scan(points, beams: int = 180, mount_forward_m: float = MOUNT_FORWARD_M) -> RangeScan:
    """Build a 180-beam scan whose beams pass through the given points."""
    ranges = [float("inf")] * beams
    for forward, lateral in points:
        dx = forward - mount_forward_m
        angle = math.atan2(lateral, dx)
        index = round((angle - ANGLE_MIN_RAD) / -STEP_RAD)
        if not 0 <= index < beams:
            raise ValueError("point outside the field of view")
        ranges[index] = math.hypot(dx, lateral)
    return RangeScan(
        timestamp=1.0,
        angle_min_rad=ANGLE_MIN_RAD,
        angle_increment_rad=-STEP_RAD,
        ranges_m=tuple(ranges),
        max_range_m=80.0,
        mount_forward_m=mount_forward_m,
        mount_up_m=0.45,
    )


def obstacle_scan(forward: float, lateral: float = 0.0, points: int = 5) -> RangeScan:
    """Build a continuous surface at a constant forward distance.

    The beams are consecutive indices, so the points form one cluster whatever
    the lateral offset is.
    """
    center_angle = math.atan2(lateral, forward - MOUNT_FORWARD_M)
    center_index = round((center_angle - ANGLE_MIN_RAD) / -STEP_RAD)
    ranges = [float("inf")] * 180
    for offset in range(-(points // 2), points // 2 + 1):
        index = center_index + offset
        if not 0 <= index < 180:
            raise ValueError("obstacle outside the field of view")
        angle = ANGLE_MIN_RAD + index * -STEP_RAD
        ranges[index] = (forward - MOUNT_FORWARD_M) / math.cos(angle)
    return RangeScan(
        timestamp=1.0,
        angle_min_rad=ANGLE_MIN_RAD,
        angle_increment_rad=-STEP_RAD,
        ranges_m=tuple(ranges),
        max_range_m=80.0,
        mount_forward_m=MOUNT_FORWARD_M,
        mount_up_m=0.45,
    )


def fixture_scan(entry) -> RangeScan:
    scan = entry["lidar_scan"]
    return RangeScan(
        timestamp=scan["timestamp_s"],
        angle_min_rad=scan["angle_min_rad"],
        angle_increment_rad=scan["angle_increment_rad"],
        ranges_m=tuple(
            float("inf") if value is None else value / 1000.0 for value in scan["range_mm"]
        ),
        max_range_m=scan["max_range_m"],
        mount_forward_m=scan["mount_forward_m"],
        mount_left_m=scan["mount_left_m"],
        mount_up_m=scan["mount_up_m"],
        mount_yaw_rad=scan["mount_yaw_rad"],
    )


def planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=CRUISE_MPS, minimum_speed_mps=1.0,
                        slow_distance_m=10.0, obstacle_lane_margin_m=0.35, **kwargs)


# --------------------------------------------------------------------- points


def test_scan_points_use_the_mount_and_the_webots_beam_order() -> None:
    scan = make_scan([(8.0, 1.0), (8.0, -1.0), (12.0, 0.0)])
    points = scan_points(scan)

    assert len(points) == 3
    # Beam 0 is the LEFT edge of the field of view and the beam index grows
    # toward the right, so the right-hand point has the larger index.
    by_lateral = sorted(points, key=lambda item: item[2])
    assert by_lateral[0][2] == pytest.approx(-1.0, abs=0.15)
    assert by_lateral[-1][2] == pytest.approx(1.0, abs=0.15)
    assert by_lateral[0][0] > by_lateral[-1][0]
    assert by_lateral[0][1] == pytest.approx(8.0, abs=0.15)
    assert by_lateral[-1][1] == pytest.approx(8.0, abs=0.15)


def test_scan_points_drop_returns_beyond_the_decision_horizon() -> None:
    scan = make_scan([(8.0, 0.0)], beams=180)
    beyond = RangeScan(
        timestamp=0.0,
        angle_min_rad=0.0,
        angle_increment_rad=-STEP_RAD,
        ranges_m=(MAX_SCAN_RANGE_M + 5.0,),
        max_range_m=80.0,
        mount_forward_m=MOUNT_FORWARD_M,
    )

    assert len(scan_points(scan)) == 1
    assert scan_points(beyond) == ()


# ----------------------------------------------------------------- clustering


def test_cluster_splits_on_a_gap_larger_than_the_threshold() -> None:
    points = ((10, 5.0, 0.0), (11, 5.2, 0.0), (12, 6.5, 0.0))

    clusters = cluster_points(points)

    assert len(clusters) == 2
    assert len(clusters[0]) == 2
    assert len(clusters[1]) == 1


def test_cluster_requires_adjacent_beams_even_when_points_are_close() -> None:
    points = ((10, 5.0, 0.0), (12, 5.01, 0.0))

    clusters = cluster_points(points)

    assert len(clusters) == 2


def test_cluster_threshold_covers_one_beam_step_at_the_range_limit() -> None:
    # One degree at the range limit is 0.44 m, so a continuous surface must
    # stay in one cluster there.
    step = MAX_SCAN_RANGE_M * STEP_RAD
    assert step < BEAM_CLUSTER_GAP_M


# ------------------------------------------------------------------- corridor


def test_corridor_accepts_the_ego_lane_and_rejects_the_adjacent_lane() -> None:
    path = ((0.0, 0.0), (20.0, 0.0))
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    in_lane = extractor.extract(obstacle_scan(8.0, 0.0), path)
    next_lane = extractor.extract(obstacle_scan(8.0, 2.5), path)

    assert in_lane[0].in_corridor is True
    assert next_lane[0].in_corridor is False


def test_corridor_extends_beyond_the_end_of_the_frozen_path() -> None:
    path = ((0.0, 0.0), (5.0, 0.0))
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M,
                                       slow_distance_m=10.0)

    assert extractor.extension_m == pytest.approx(13.6775)
    extended = path_with_tangent_extension(path, extractor.extension_m)
    assert extended[-1][0] == pytest.approx(18.6775)

    ahead = extractor.extract(obstacle_scan(12.0, 0.0), path)
    side = extractor.extract(obstacle_scan(12.0, 3.0), path)

    assert ahead[0].in_corridor is True
    assert side[0].in_corridor is False


def test_corridor_follows_a_ninety_degree_turn() -> None:
    path = ((0.0, 0.0), (8.0, 0.0), (8.0, 8.0))
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    on_the_turn = extractor.extract(obstacle_scan(8.0, 6.0), path)
    off_the_turn = extractor.extract(obstacle_scan(12.0, 6.0), path)

    assert on_the_turn[0].in_corridor is True
    assert off_the_turn[0].in_corridor is False


def test_point_to_polyline_distance_uses_the_nearest_segment() -> None:
    polyline = ((0.0, 0.0), (10.0, 0.0))

    assert point_to_polyline_distance((5.0, 2.0), polyline) == pytest.approx(2.0)
    assert point_to_polyline_distance((12.0, 3.0), polyline) == pytest.approx(
        math.hypot(2.0, 3.0)
    )


def test_single_point_cluster_needs_two_frames() -> None:
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)
    path = ((0.0, 0.0), (20.0, 0.0))
    scan = make_scan([(8.0, 0.0)])

    assert extractor.extract(scan, path) == ()
    confirmed = extractor.extract(scan, path)

    assert len(confirmed) == 1
    assert confirmed[0].point_count == 1


# -------------------------------------------------------------------- fusion


def test_associated_detection_adopts_the_range_geometry() -> None:
    # A real car's rear face is about as wide as its camera box. The scan stub is
    # 15 beams (15 degrees, 2.1 m at 8 m) so the bbox-width coverage rule can
    # associate it; a 5-beam stub is narrower than any vehicle and is exactly the
    # narrow-cluster case the round-4 rule must refuse.
    scan = obstacle_scan(8.0, 0.0, points=15)
    detection = Detection(
        bounding_box=(120.0, 80.0, 210.0, 170.0),
        class_name="vehicle",
        confidence=0.6,
        distance_m=11.0,
        lateral_bounds_m=(-0.4, 0.6),
    )
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    fused, diagnostics = fuse_range_scan(
        scan=scan,
        detections=(detection,),
        camera_info=CAMERA_INFO,
        path=((0.0, 0.0), (20.0, 0.0)),
        extractor=extractor,
    )

    assert diagnostics["associated_detections"] == 1
    assert len(fused) == 1
    assert fused[0].geometry_source == "lidar"
    assert fused[0].distance_m == pytest.approx(8.0, abs=0.1)
    assert fused[0].corridor_confirmed is True
    assert fused[0].bounding_box == detection.bounding_box


def test_unassociated_detection_keeps_the_camera_geometry() -> None:
    scan = obstacle_scan(8.0, 0.0)
    # Columns near the right edge of the image cannot overlap a cluster that is
    # projected onto the centre columns.
    detection = Detection(
        bounding_box=(300.0, 80.0, 319.0, 170.0),
        class_name="vehicle",
        confidence=0.6,
        distance_m=11.0,
        lateral_bounds_m=(-3.9, -3.6),
    )
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    fused, diagnostics = fuse_range_scan(
        scan=scan,
        detections=(detection,),
        camera_info=CAMERA_INFO,
        path=((0.0, 0.0), (20.0, 0.0)),
        extractor=extractor,
    )
    camera_detections = [item for item in fused if item.geometry_source == "camera"]

    assert diagnostics["associated_detections"] == 0
    assert diagnostics["unassociated_camera_detections"] == 1
    assert len(camera_detections) == 1
    assert camera_detections[0].distance_m == pytest.approx(11.0)


def test_associated_detection_outside_the_corridor_is_resolved() -> None:
    scan = obstacle_scan(12.0, 3.0)
    detection = Detection(
        bounding_box=(60.0, 80.0, 90.0, 170.0),
        class_name="vehicle",
        confidence=0.6,
        distance_m=13.0,
        lateral_bounds_m=(1.0, 3.4),
    )
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    fused, diagnostics = fuse_range_scan(
        scan=scan,
        detections=(detection,),
        camera_info=CAMERA_INFO,
        path=((0.0, 0.0), (20.0, 0.0)),
        extractor=extractor,
    )

    assert diagnostics["associated_detections"] == 1
    assert diagnostics["dropped_detections"] == 1
    assert fused == ()


def test_lidar_only_obstacle_in_the_corridor_is_added() -> None:
    scan = obstacle_scan(8.0, 0.0)
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)

    fused, diagnostics = fuse_range_scan(
        scan=scan,
        detections=(),
        camera_info=CAMERA_INFO,
        path=((0.0, 0.0), (20.0, 0.0)),
        extractor=extractor,
    )

    assert diagnostics["lidar_only_count"] == 1
    assert len(fused) == 1
    assert fused[0].class_name == "lidar_obstacle"
    assert fused[0].corridor_confirmed is True
    assert diagnostics["nearest_in_corridor"]["point_count"] == 5


# ------------------------------------------------------- planner / clearance


def speed_for(detections, path=None, **kwargs) -> float:
    perception = PerceptionResult(timestamp=0.0, detections=tuple(detections))
    instance = planner(**kwargs)
    return float(instance._speed_from_obstacles(
        perception, tuple(path) if path else None,
        corridor_path=tuple(path) if path else None,
    ))


def detection_at(forward: float) -> Detection:
    return Detection(bounding_box=(140.0, 100.0, 180.0, 170.0), class_name="vehicle",
                     confidence=0.7, distance_m=forward, lateral_bounds_m=(-0.5, 0.5))


def test_clearance_stop_is_inclusive_at_the_bumper_gap() -> None:
    assert speed_for([detection_at(FRONT_OVERHANG_M + 5.0)],
                     front_overhang_m=FRONT_OVERHANG_M) == 0.0
    assert speed_for([detection_at(FRONT_OVERHANG_M + 4.9)],
                     front_overhang_m=FRONT_OVERHANG_M) == 0.0


def test_clearance_slow_band_and_release_with_hysteresis() -> None:
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    path = ((0.0, 0.0), (30.0, 0.0))
    perception_stop = PerceptionResult(timestamp=0.0,
                                       detections=(detection_at(FRONT_OVERHANG_M + 5.0),))
    perception_half = PerceptionResult(timestamp=0.0,
                                       detections=(detection_at(FRONT_OVERHANG_M + 7.5),))
    perception_free = PerceptionResult(timestamp=0.0,
                                       detections=(detection_at(FRONT_OVERHANG_M + 12.0),))

    assert instance._speed_from_obstacles(perception_stop, path, corridor_path=path) == 0.0
    # 7.5 m clearance is halfway through the 5-10 m band: half cruise speed.
    assert instance._speed_from_obstacles(perception_half, path,
                                          corridor_path=path) == pytest.approx(12.5)
    assert instance._speed_from_obstacles(perception_free, path,
                                          corridor_path=path) == pytest.approx(CRUISE_MPS)


def test_missed_frames_hold_the_stop_for_one_cycle() -> None:
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    path = ((0.0, 0.0), (30.0, 0.0))
    stop = PerceptionResult(timestamp=0.0,
                            detections=(detection_at(FRONT_OVERHANG_M + 4.0),))
    empty = PerceptionResult(timestamp=0.0, detections=())

    assert instance._speed_from_obstacles(stop, path, corridor_path=path) == 0.0
    assert instance._speed_from_obstacles(empty, path, corridor_path=path) == 0.0
    assert instance._speed_from_obstacles(empty, path,
                                          corridor_path=path) == pytest.approx(CRUISE_MPS)


def test_front_overhang_zero_keeps_the_legacy_thresholds() -> None:
    assert speed_for([detection_at(5.0)]) == 0.0
    assert speed_for([detection_at(5.5)]) == pytest.approx(2.5)
    assert speed_for([detection_at(10.0)]) == pytest.approx(CRUISE_MPS)


def test_corridor_confirmed_detection_is_not_rejected_by_a_short_path() -> None:
    detection = detection_at(FRONT_OVERHANG_M + 6.0)
    detection.corridor_confirmed = True

    # The path ends 5 m ahead; the obstacle is 6 m of clearance ahead. Without
    # the producer verdict the planner would fail closed on the missing path
    # segment and stop; with it, the slow band applies.
    assert speed_for([detection], path=((0.0, 0.0), (5.0, 0.0)),
                     front_overhang_m=FRONT_OVERHANG_M) == pytest.approx(5.0)


def test_planner_with_a_scan_uses_the_range_channel() -> None:
    scan = obstacle_scan(7.0, 0.0)
    perception = PerceptionResult(timestamp=1.0, detections=(), range_scan=scan,
                                  camera_info=CAMERA_INFO)
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    path = ((0.0, 0.0), (20.0, 0.0))

    assert instance._speed_from_obstacles(perception, path, corridor_path=path) == 0.0
    assert instance.last_range_fusion["lidar_only_count"] == 1
    assert instance.last_obstacle_nearest["geometry_source"] == "lidar"
    assert instance.last_obstacle_nearest["clearance_m"] == pytest.approx(
        7.0 - FRONT_OVERHANG_M, abs=0.15
    )


# ------------------------------------------------------------ lane change B3


def observation(offset: float) -> TargetLaneObservation:
    return TargetLaneObservation(
        lateral_offset_m=offset,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=40.0,
        nearest_rear_gap_m=40.0,
        lane_geometry_valid=True,
        observation_timestamp_s=10.0,
        from_lane_id="A",
        to_lane_id="B",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=False,
        rear_clear=False,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
    )


def test_arrival_sign_tolerance_accepts_the_recorded_arrival_transient() -> None:
    planner_instance = LaneChangePlanner()

    assert planner_instance.denial_reason(
        observation(-0.0035), current_time_s=10.0, active_change=True) is None
    assert planner_instance.denial_reason(
        observation(0.30), current_time_s=10.0, active_change=True) is None


def test_arrival_sign_tolerance_rejects_a_wrong_side_observation() -> None:
    planner_instance = LaneChangePlanner()

    # 0.9 m on the wrong side of the target centre is 0.9 m from the lane
    # centre and only 0.85 m from the lane edge: it is a real wrong-side
    # reading, not an arrival transient.
    reason = planner_instance.denial_reason(
        observation(-0.9), current_time_s=10.0, active_change=True)

    assert reason == "observation_lateral_sign_invalid"


def test_a_wrong_sign_at_the_start_of_the_manoeuvre_is_still_rejected() -> None:
    planner_instance = LaneChangePlanner()

    reason = planner_instance.denial_reason(
        observation(-0.2), current_time_s=10.0, active_change=False)

    assert reason == "observation_lateral_sign_invalid"


def test_completion_tolerance_is_unchanged() -> None:
    planner_instance = LaneChangePlanner()

    assert planner_instance.arrival_lateral_tolerance_m == pytest.approx(1.5)
    assert planner_instance.arrival_sign_tolerance_m == pytest.approx(0.35)


# ------------------------------------------------- P1/P2 real-data regressions


def _fixture():
    return json.loads(FIXTURES.read_text(encoding="utf-8"))


@pytest.mark.parametrize("key", ["s1_t31", "s1_t32"])
def test_p1_normal_f_left_does_not_brake_for_the_parked_car(key: str) -> None:
    """The real S1 scan at the lane change must not put the parked car in the corridor."""
    entry = _fixture()[key]
    scan = fixture_scan(entry)
    path = tuple((float(x), float(y)) for x, y in entry["planned_local_path_m"])
    perception = PerceptionResult(timestamp=scan.timestamp, detections=(),
                                  range_scan=scan, camera_info=CAMERA_INFO)
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)

    speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))
    fusion = instance.last_range_fusion

    assert speed == pytest.approx(CRUISE_MPS)
    assert fusion["in_corridor_count"] == 0
    assert fusion["nearest_in_corridor"] is None


@pytest.mark.parametrize("key, expected_clearance", [("s2_t2", 3.54), ("s2_t3", 2.59)])
def test_p2_the_real_lead_car_stops_with_a_bumper_gap(key: str,
                                                      expected_clearance: float) -> None:
    """The real S2 scan of the 8 m lead car commands a stop at a positive gap."""
    entry = _fixture()[key]
    scan = fixture_scan(entry)
    path = tuple((float(x), float(y)) for x, y in entry["planned_local_path_m"])
    perception = PerceptionResult(timestamp=scan.timestamp, detections=(),
                                  range_scan=scan, camera_info=CAMERA_INFO)
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)

    speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))

    assert speed == 0.0
    assert instance.last_obstacle_nearest["geometry_source"] == "lidar"
    assert instance.last_obstacle_nearest["clearance_m"] == pytest.approx(
        expected_clearance, abs=0.12
    )
    assert instance.last_obstacle_nearest["clearance_m"] > 2.0


# -------------------------------------------------------------------
# Regression: 31 Oct roadside false stop at the first lane change.
# The LiDAR-only 4-point return had path distance ~2.05 m, lane
# association half-width 2.10 m, clearance ~3.33 m; it is outside
# the actual BMW swept-body envelope and must not trigger a full stop.
# -------------------------------------------------------------------

def test_lidar_only_roadside_cluster_is_not_a_stop_with_body_sweep() -> None:
    path = ((0.0, 0.0), (20.0, 0.0))
    scan = obstacle_scan(7.01, 2.12, points=5)
    extractor = RangeObstacleExtractor(
        front_overhang_m=FRONT_OVERHANG_M,
        lidar_only_half_width_m=1.515,
    )
    fused, diagnostics = fuse_range_scan(
        scan=scan, detections=(), camera_info=CAMERA_INFO,
        path=path, extractor=extractor,
    )
    # It remains inside the broad 2.10 m lane corridor for correlation.
    assert diagnostics["in_corridor_count"] == 1
    assert diagnostics["lidar_only_count"] == 0
    assert diagnostics["roadside_lidar_only_ignored"] == 1
    assert diagnostics["nearest_roadside_lidar_only_ignored"]["corridor_distance_m"] > 1.515
    assert fused == ()


def test_central_lidar_only_obstacle_still_causes_bumper_gap_stop() -> None:
    path = ((0.0, 0.0), (20.0, 0.0))
    scan = obstacle_scan(7.0, 0.0)
    perception = PerceptionResult(
        timestamp=scan.timestamp, detections=(), range_scan=scan,
        camera_info=CAMERA_INFO,
    )
    instance = planner(front_overhang_m=FRONT_OVERHANG_M,
                       lidar_only_half_width_m=1.515)
    assert instance._speed_from_obstacles(perception, path, corridor_path=path) == 0.0
    assert instance.last_obstacle_nearest["class_name"] == "lidar_obstacle"
    assert instance.last_range_fusion["roadside_lidar_only_ignored"] == 0


def test_roadside_only_scan_no_longer_stops_demo_planner() -> None:
    path = ((0.0, 0.0), (20.0, 0.0))
    scan = obstacle_scan(7.01, 2.12, points=5)
    perception = PerceptionResult(
        timestamp=scan.timestamp, detections=(), range_scan=scan,
        camera_info=CAMERA_INFO,
    )
    instance = planner(front_overhang_m=FRONT_OVERHANG_M,
                       lidar_only_half_width_m=1.515)
    assert instance._speed_from_obstacles(perception, path, corridor_path=path) == pytest.approx(CRUISE_MPS)
    assert instance.last_obstacle_nearest is None
    assert instance.last_range_fusion["roadside_lidar_only_ignored"] == 1


def test_camera_corroborated_roadside_range_is_not_suppressed() -> None:
    path = ((0.0, 0.0), (20.0, 0.0))
    scan = obstacle_scan(8.0, 2.05, points=5)
    extractor = RangeObstacleExtractor(
        front_overhang_m=FRONT_OVERHANG_M,
        lidar_only_half_width_m=1.515,
    )
    # Associate a camera box exactly with the projected LiDAR cluster.
    from group2_autonomy.perception.range_obstacles import pixel_column_range
    obstacle = extractor.extract(scan, path)[0]
    columns = pixel_column_range(obstacle.points_m, CAMERA_INFO)
    assert columns is not None
    det = Detection(
        bounding_box=(columns[0], 50.0, columns[1], 170.0),
        class_name="vehicle", confidence=0.9, distance_m=8.0,
        lateral_bounds_m=(1.7, 2.3),
    )
    fused, diagnostics = fuse_range_scan(
        scan=scan, detections=(det,), camera_info=CAMERA_INFO,
        path=path, extractor=extractor,
    )
    assert diagnostics["associated_detections"] == 1
    assert diagnostics["roadside_lidar_only_ignored"] == 0
    assert len(fused) == 1
    assert fused[0].class_name == "vehicle"


def test_degenerate_path_keeps_lidar_fail_closed() -> None:
    scan = obstacle_scan(7.01, 2.12, points=5)
    extractor = RangeObstacleExtractor(
        front_overhang_m=FRONT_OVERHANG_M,
        lidar_only_half_width_m=1.515,
    )
    _, diagnostics = fuse_range_scan(
        scan=scan, detections=(), camera_info=CAMERA_INFO,
        path=(), extractor=extractor,
    )
    assert diagnostics["corridor_source"] == "ego_heading_fallback"
    assert diagnostics["lidar_only_count"] == 1
    assert diagnostics["roadside_lidar_only_ignored"] == 0


@pytest.mark.parametrize("width", [-1.0, 0.0, float("inf"), float("nan"), 3.0])
def test_invalid_lidar_only_width_fails_fast(width: float) -> None:
    with pytest.raises(ValueError):
        RangeObstacleExtractor(lidar_only_half_width_m=width)
    with pytest.raises(ValueError):
        planner(lidar_only_half_width_m=width)
