"""Issue #29 round 4: fail-closed fusion and the range-scan age gate.

The drop rule used to divide the column overlap by min(cluster width, bbox
width), so a narrow cluster anywhere inside a wide vehicle box scored 1.0 and
could resolve that vehicle as a non-threat. The rule now demands bbox-width
coverage, prefers any in-corridor cluster, and refuses to fuse a scan outside
the perception-age budget.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from group2_autonomy.core import Detection, PerceptionResult, RangeScan
from group2_autonomy.perception.range_obstacles import (
    ASSOCIATION_MIN_BBOX_COVERAGE,
    RangeObstacleExtractor,
    _bbox_coverage_ratio,
    _column_overlap_ratio,
    fuse_range_scan,
    pixel_column_range,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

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


def _empty_ranges() -> list[float]:
    return [float("inf")] * 180


def _add_surface(ranges: list[float], forward: float, lateral: float, points: int) -> None:
    """Write one continuous surface at a constant forward distance."""
    center_angle = math.atan2(lateral, forward - MOUNT_FORWARD_M)
    center_index = round((center_angle - ANGLE_MIN_RAD) / -STEP_RAD)
    for offset in range(-(points // 2), points // 2 + 1):
        index = center_index + offset
        if not 0 <= index < 180:
            raise ValueError("surface outside the field of view")
        angle = ANGLE_MIN_RAD + index * -STEP_RAD
        ranges[index] = (forward - MOUNT_FORWARD_M) / math.cos(angle)


def _scan(ranges: list[float], timestamp: float = 1.0) -> RangeScan:
    return RangeScan(
        timestamp=timestamp,
        angle_min_rad=ANGLE_MIN_RAD,
        angle_increment_rad=-STEP_RAD,
        ranges_m=tuple(ranges),
        max_range_m=80.0,
        mount_forward_m=MOUNT_FORWARD_M,
        mount_up_m=0.45,
    )


def _fixture_scan(entry) -> RangeScan:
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


def _planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=CRUISE_MPS, minimum_speed_mps=1.0,
                        slow_distance_m=10.0, obstacle_lane_margin_m=0.35,
                        front_overhang_m=FRONT_OVERHANG_M, **kwargs)


def _detection(bbox, distance_m: float) -> Detection:
    return Detection(bounding_box=bbox, class_name="vehicle", confidence=0.6,
                     distance_m=distance_m, lateral_bounds_m=(-0.6, 0.6))


def _fuse(scan, detections, path, **kwargs):
    return fuse_range_scan(
        scan=scan,
        detections=detections,
        camera_info=CAMERA_INFO,
        path=path,
        extractor=RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M,
                                         margin_m=0.35, slow_distance_m=10.0),
        **kwargs,
    )


# ------------------------------------------------------- the narrow-cluster rule


def test_narrow_out_of_corridor_cluster_inside_a_wide_bbox_keeps_the_detection() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 9.0, 2.6, 3)          # a short pole, outside the corridor
    scan = _scan(ranges)
    path = ((0.0, 0.0), (20.0, 0.0))
    bbox = (40.0, 60.0, 280.0, 170.0)          # a wide vehicle box
    detection = _detection(bbox, distance_m=10.4)

    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)
    obstacles = extractor.extract(scan, path)
    assert len(obstacles) == 1 and obstacles[0].in_corridor is False
    columns = pixel_column_range(obstacles[0].points_m, CAMERA_INFO)
    # The regression that motivated the change: the legacy denominator says 1.0,
    # the bbox-normalised coverage says the pole explains 2 % of the box.
    assert _column_overlap_ratio(columns, (bbox[0], bbox[2])) == pytest.approx(1.0)
    coverage = _bbox_coverage_ratio(columns, (bbox[0], bbox[2]))
    assert coverage < ASSOCIATION_MIN_BBOX_COVERAGE

    fused, diagnostics = _fuse(scan, (detection,), path)

    assert diagnostics["associated_detections"] == 0
    assert diagnostics["dropped_detections"] == 0
    assert diagnostics["unassociated_camera_detections"] == 1
    assert len(fused) == 1 and fused[0].geometry_source == "camera"
    assert fused[0].distance_m == pytest.approx(10.4)


def test_an_in_corridor_cluster_wins_over_an_out_of_corridor_cluster() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 8.0, 0.0, 9)          # on the path, 8 m ahead
    _add_surface(ranges, 12.0, 0.9, 3)         # 4.0 m right of the turned path
    scan = _scan(ranges)
    path = ((0.0, 0.0), (8.0, 0.0), (8.0, 8.0))
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M)
    obstacles = extractor.extract(scan, path)
    assert len(obstacles) == 2
    by_corridor = {obstacle.in_corridor: obstacle for obstacle in obstacles}
    assert set(by_corridor) == {True, False}

    columns = [pixel_column_range(obstacle.points_m, CAMERA_INFO)
               for obstacle in obstacles]
    in_corridor = next(index for index, obstacle in enumerate(obstacles)
                       if obstacle.in_corridor)
    out_of_corridor = next(index for index, obstacle in enumerate(obstacles)
                           if not obstacle.in_corridor)
    # One bbox overlaps both clusters; only the in-corridor one covers half of
    # it, so that cluster must supply the geometry and the detection must stay.
    bbox = (130.0, 60.0, 178.0, 170.0)
    coverage = {index: _bbox_coverage_ratio(columns[index], (bbox[0], bbox[2]))
                for index in (in_corridor, out_of_corridor)}
    assert coverage[in_corridor] >= ASSOCIATION_MIN_BBOX_COVERAGE
    assert coverage[out_of_corridor] > 0.0

    detection = _detection(bbox, distance_m=12.5)
    fused, diagnostics = _fuse(scan, (detection,), path)

    assert diagnostics["associated_detections"] == 1
    assert diagnostics["dropped_detections"] == 0
    assert len(fused) == 1
    assert fused[0].geometry_source == "lidar"
    assert fused[0].distance_m == pytest.approx(8.0, abs=0.2)
    assert fused[0].corridor_confirmed is True


def test_two_disjoint_clusters_cannot_both_cover_half_of_one_bbox() -> None:
    """Why the threat-priority guard is belt and braces rather than a tie-break.

    The beams are ordered by azimuth and the pinhole column is monotone in the
    azimuth, so two clusters built from disjoint beam runs project to column
    intervals that normally do not overlap. Their bbox-normalised coverages are
    then disjoint parts of the same box, so they cannot both reach one half
    except for a measure-zero tiling. The fusion still prefers an in-corridor
    cluster explicitly instead of relying on that geometry.
    """
    ranges = _empty_ranges()
    _add_surface(ranges, 8.0, 0.0, 9)
    _add_surface(ranges, 12.0, 0.9, 3)
    scan = _scan(ranges)
    path = ((0.0, 0.0), (8.0, 0.0), (8.0, 8.0))
    obstacles = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M).extract(scan, path)
    columns = [pixel_column_range(obstacle.points_m, CAMERA_INFO) for obstacle in obstacles]

    left = min(item[0] for item in columns)
    right = max(item[1] for item in columns)
    coverages = [_bbox_coverage_ratio(item, (left, right)) for item in columns]

    assert sum(coverages) <= 1.0 + 1e-9
    assert sum(1 for value in coverages
               if value >= ASSOCIATION_MIN_BBOX_COVERAGE) <= 1


# ------------------------------------------------------------ the real S1 car


def test_the_real_s1_parked_car_is_still_resolved_as_a_non_threat() -> None:
    entry = json.loads(FIXTURES.read_text(encoding="utf-8"))["s1_t31"]
    scan = _fixture_scan(entry)
    path = tuple((float(x), float(y)) for x, y in entry["planned_local_path_m"])
    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M,
                                       margin_m=0.35, slow_distance_m=10.0)
    obstacles = extractor.extract(scan, path)
    parked = max(obstacles, key=lambda item: item.point_count)
    assert parked.in_corridor is False
    columns = pixel_column_range(parked.points_m, CAMERA_INFO)
    # The camera box of that car at that range is about as wide as the car: the
    # recorded 1.7-2.4 m ground-range bias is applied to the distance only.
    bbox = (columns[0] - 5.0, 60.0, columns[1] + 5.0, 170.0)
    detection = _detection(bbox, distance_m=parked.forward_m + 1.94)

    fused, diagnostics = _fuse(scan, (detection,), path)

    assert diagnostics["dropped_detections"] == 1
    assert diagnostics["associated_detections"] == 1
    assert fused == ()

    # The same car with a box three times wider is no longer explained by the
    # cluster, so the detection must survive.
    wide = (columns[0] - 90.0, 60.0, columns[1] + 90.0, 170.0)
    fused_wide, diagnostics_wide = _fuse(scan, (_detection(wide, parked.forward_m + 1.94),), path)
    assert diagnostics_wide["dropped_detections"] == 0
    assert len(fused_wide) == 1 and fused_wide[0].geometry_source == "camera"


# ------------------------------------------------------------- the scan age gate


def test_a_stale_scan_is_skipped_and_keeps_every_camera_detection() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 6.0, 0.0, 9)          # an in-corridor stop if it were used
    scan = _scan(ranges, timestamp=9.0)
    path = ((0.0, 0.0), (20.0, 0.0))
    # Far enough that the kept camera detection alone would not slow the car:
    # any deceleration could then only come from the stale lidar cluster.
    detection = _detection((140.0, 80.0, 180.0, 170.0), distance_m=14.0)
    perception = PerceptionResult(timestamp=10.0, detections=(detection,),
                                  hazard_detections=(detection,), range_scan=scan,
                                  camera_info=CAMERA_INFO)
    instance = _planner(max_perception_age_s=0.30)

    speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))

    fusion = instance.last_range_fusion
    assert fusion["skipped_reason"] == "scan_age_exceeded"
    assert fusion["scan_age_s"] == pytest.approx(1.0)
    assert fusion["max_perception_age_s"] == pytest.approx(0.30)
    # No lidar-only obstacle: the 6 m cluster must not stop the car.
    assert speed == pytest.approx(CRUISE_MPS)
    assert instance.last_obstacle_nearest is None or \
        instance.last_obstacle_nearest["geometry_source"] == "camera"


def test_a_scan_from_the_future_is_skipped() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 6.0, 0.0, 9)
    scan = _scan(ranges, timestamp=10.5)
    path = ((0.0, 0.0), (20.0, 0.0))
    perception = PerceptionResult(timestamp=10.0, detections=(), range_scan=scan,
                                  camera_info=CAMERA_INFO)
    instance = _planner(max_perception_age_s=0.30)

    speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))

    assert instance.last_range_fusion["skipped_reason"] == "scan_timestamp_in_future"
    assert speed == pytest.approx(CRUISE_MPS)


def test_a_fresh_scan_is_still_fused() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 6.0, 0.0, 9)
    scan = _scan(ranges, timestamp=9.9)
    path = ((0.0, 0.0), (20.0, 0.0))
    perception = PerceptionResult(timestamp=10.0, detections=(), range_scan=scan,
                                  camera_info=CAMERA_INFO)
    instance = _planner(max_perception_age_s=0.30)

    speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))

    assert instance.last_range_fusion.get("skipped_reason") is None
    assert instance.last_range_fusion["lidar_only_count"] == 1
    assert speed == 0.0


def test_the_age_gate_is_off_by_default_and_scan_free_cycles_are_unchanged() -> None:
    ranges = _empty_ranges()
    _add_surface(ranges, 6.0, 0.0, 9)
    scan = _scan(ranges, timestamp=1.0)
    path = ((0.0, 0.0), (20.0, 0.0))
    stale = PerceptionResult(timestamp=1000.0, detections=(), range_scan=scan,
                             camera_info=CAMERA_INFO)
    default_planner = _planner()

    assert default_planner.max_perception_age_s is None
    assert float(default_planner._speed_from_obstacles(stale, path, corridor_path=path)) == 0.0
    assert default_planner.last_range_fusion["lidar_only_count"] == 1
    assert "skipped_reason" not in default_planner.last_range_fusion

    no_scan = PerceptionResult(timestamp=1.0, detections=(_detection(
        (140.0, 80.0, 180.0, 170.0), distance_m=12.5),))
    plain = _planner(max_perception_age_s=0.30)
    plain._speed_from_obstacles(no_scan, path, corridor_path=path)
    assert plain.last_range_fusion is None
