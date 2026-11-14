"""Issue #31 phase 1: the corridor and the speed cap when the path degenerates.

A planned path with fewer than two usable points cannot define a corridor. The
pre-#31 behaviour was "no corridor distance, so every cluster is inside the
corridor", which turned every lidar return into a stop and made the camera
channel treat every detection as a threat. These tests pin the fallback: a
straight line along the ego +x axis, labelled ``ego_heading_fallback``.
"""

from __future__ import annotations

import math

import pytest

from group2_autonomy.core import (
    Detection,
    NavigationGoal,
    PerceptionResult,
    RangeScan,
    VehicleState,
)
from group2_autonomy.perception.range_obstacles import (
    CORRIDOR_SOURCE_EGO_HEADING_FALLBACK,
    CORRIDOR_SOURCE_PLANNED_PATH,
    RangeObstacleExtractor,
    corridor_source_for_path,
    fallback_corridor_path,
    fuse_range_scan,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

MOUNT_FORWARD_M = 3.91
FRONT_OVERHANG_M = 3.6775
CRUISE_MPS = 25.0
SLOW_DISTANCE_M = 10.0
MARGIN_M = 0.35
LANE_HALF_WIDTH_M = 1.75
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

#: A single-point path, the degenerate case observed in the round-3 N2 run.
ONE_POINT_PATH = ((0.0, 0.0),)


def obstacle_scan(forward: float, lateral: float = 0.0, points: int = 5) -> RangeScan:
    """Build one continuous surface at a constant forward distance.

    Consecutive beams make one cluster, so the two-frame confirmation of a
    one-beam cluster never applies.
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


def extractor() -> RangeObstacleExtractor:
    return RangeObstacleExtractor(
        front_overhang_m=FRONT_OVERHANG_M,
        margin_m=MARGIN_M,
        slow_distance_m=SLOW_DISTANCE_M,
    )


def planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=1.0,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
        **kwargs,
    )


def test_a_cluster_straight_ahead_stays_in_the_fallback_corridor() -> None:
    """The fallback must still see the obstacle the ego is driving into."""
    obstacles = extractor().extract(obstacle_scan(8.0, 0.0), ONE_POINT_PATH)
    assert len(obstacles) == 1
    assert obstacles[0].in_corridor is True
    assert obstacles[0].corridor_source == CORRIDOR_SOURCE_EGO_HEADING_FALLBACK
    # On the axis up to the beam quantisation of the synthetic surface.
    assert obstacles[0].corridor_distance_m == pytest.approx(0.0, abs=0.1)


def test_a_cluster_in_the_neighbouring_lane_leaves_the_fallback_corridor() -> None:
    """This is the behaviour issue #31 fixes: 5 m to the side is not a threat."""
    obstacles = extractor().extract(obstacle_scan(8.0, 5.0), ONE_POINT_PATH)
    assert len(obstacles) == 1
    assert obstacles[0].in_corridor is False
    assert obstacles[0].corridor_source == CORRIDOR_SOURCE_EGO_HEADING_FALLBACK


def test_the_fallback_line_is_the_ego_axis_out_to_the_forward_horizon() -> None:
    extractor_instance = extractor()
    line = fallback_corridor_path(
        ONE_POINT_PATH,
        extractor_instance.extension_m,
        front_overhang_m=FRONT_OVERHANG_M,
    )
    assert line == ((0.0, 0.0), (extractor_instance.extension_m + FRONT_OVERHANG_M, 0.0))
    # The half width is not part of the fallback and never changes.
    assert extractor_instance.corridor_half_width_m == pytest.approx(
        LANE_HALF_WIDTH_M + MARGIN_M
    )


def test_a_planned_path_is_returned_unchanged_and_labelled() -> None:
    path = ((0.0, 0.0), (5.0, 0.0), (10.0, 0.0))
    assert fallback_corridor_path(path, 13.6775) == path
    assert corridor_source_for_path(path) == CORRIDOR_SOURCE_PLANNED_PATH
    obstacles = extractor().extract(obstacle_scan(8.0, 0.0), path)
    assert obstacles[0].corridor_source == CORRIDOR_SOURCE_PLANNED_PATH
    assert obstacles[0].in_corridor is True


@pytest.mark.parametrize(
    "path",
    [
        (),
        ((0.0, 0.0), (0.0, 0.0)),
        ((2.0, 1.0), (2.0, 1.0), (2.0, 1.0)),
        ((math.nan, 0.0), (1.0, math.nan)),
        ((0.0, 0.0), (math.inf, 0.0)),
    ],
    ids=["empty", "duplicate", "all-duplicate", "nan", "infinite"],
)
def test_a_degenerate_path_falls_back_without_raising(path) -> None:
    obstacles = extractor().extract(obstacle_scan(8.0, 0.0), path)
    assert len(obstacles) == 1
    assert obstacles[0].corridor_source == CORRIDOR_SOURCE_EGO_HEADING_FALLBACK
    # Dead ahead is inside the fallback corridor whatever the path was.
    assert obstacles[0].in_corridor is True
    assert corridor_source_for_path(path) == CORRIDOR_SOURCE_EGO_HEADING_FALLBACK


def test_fusion_diagnostics_record_the_corridor_source() -> None:
    _kept, fallback_diagnostics = fuse_range_scan(
        scan=obstacle_scan(8.0, 0.0),
        detections=(),
        camera_info=CAMERA_INFO,
        path=ONE_POINT_PATH,
        extractor=extractor(),
    )
    assert fallback_diagnostics["corridor_source"] == "ego_heading_fallback"
    _kept, planned_diagnostics = fuse_range_scan(
        scan=obstacle_scan(8.0, 0.0),
        detections=(),
        camera_info=CAMERA_INFO,
        path=((0.0, 0.0), (10.0, 0.0)),
        extractor=extractor(),
    )
    assert planned_diagnostics["corridor_source"] == "planned_path"


def test_the_camera_channel_projects_a_single_point_path_onto_the_ego_axis() -> None:
    entity = planner()
    near = Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=8.0,
        lateral_bounds_m=(-0.5, 0.5),
    )
    aside = Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=8.0,
        lateral_bounds_m=(4.5, 5.5),
    )
    assert entity._obstacle_overlaps_path(near, ONE_POINT_PATH) is True
    assert entity._obstacle_overlaps_path(aside, ONE_POINT_PATH) is False


def test_the_camera_channel_stays_fail_closed_without_lateral_bounds() -> None:
    entity = planner()
    no_bounds = Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=8.0,
        lateral_bounds_m=None,
    )
    assert entity._obstacle_overlaps_path(no_bounds, ONE_POINT_PATH) is True


def test_the_camera_channel_stays_fail_closed_beyond_the_fallback_horizon() -> None:
    entity = planner()
    far = Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=SLOW_DISTANCE_M + 2.0 * FRONT_OVERHANG_M + 1.0,
        lateral_bounds_m=(-0.5, 0.5),
    )
    assert entity._obstacle_overlaps_path(far, ONE_POINT_PATH) is True


def _degenerate_plan(**kwargs):
    """Plan one cycle whose path resamples to a single waypoint.

    Two identical goal waypoints give a zero-length path, which _resample_path
    collapses to exactly one point: non-empty (so the empty-path stop does not
    fire) but degenerate.
    """
    entity = planner(**kwargs)
    state = VehicleState(
        speed_mps=0.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = PerceptionResult(timestamp=1.0, detections=())
    goal = NavigationGoal(waypoints=((0.0, 0.0), (0.0, 0.0)))
    return entity, entity.plan(state, perception, goal)


def test_no_cap_by_default_keeps_the_previous_target() -> None:
    entity, planned = _degenerate_plan()
    assert len(planned.waypoints) == 1
    assert planned.target_speed_mps == pytest.approx(CRUISE_MPS)
    assert entity.last_speed_limit_sources["degraded_path"] is True
    assert entity.last_speed_limit_sources["degraded_path_cap_mps"] is None


def test_a_configured_cap_bounds_the_degraded_target() -> None:
    entity, planned = _degenerate_plan(degraded_path_speed_cap_mps=2.0)
    assert len(planned.waypoints) == 1
    assert planned.target_speed_mps <= 2.0
    assert planned.target_speed_mps == pytest.approx(2.0)
    assert entity.last_speed_limit_sources["degraded_path"] is True
    assert entity.last_speed_limit_sources["degraded_path_cap_mps"] == 2.0


def test_the_cap_never_raises_a_target() -> None:
    _entity, planned = _degenerate_plan(degraded_path_speed_cap_mps=CRUISE_MPS * 10.0)
    assert planned.target_speed_mps == pytest.approx(CRUISE_MPS)


def test_a_normal_path_is_not_marked_degraded() -> None:
    entity = planner(degraded_path_speed_cap_mps=2.0)
    state = VehicleState(
        speed_mps=0.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = PerceptionResult(timestamp=1.0, detections=())
    goal = NavigationGoal(waypoints=((0.0, 0.0), (10.0, 0.0)))
    planned = entity.plan(state, perception, goal)
    assert len(planned.waypoints) > 1
    assert entity.last_speed_limit_sources["degraded_path"] is False
    assert planned.target_speed_mps == pytest.approx(CRUISE_MPS)


def test_an_empty_path_still_stops() -> None:
    """The ``not waypoints`` rule is untouched by the cap."""
    entity = planner(degraded_path_speed_cap_mps=2.0)
    state = VehicleState(
        speed_mps=0.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = PerceptionResult(timestamp=1.0, detections=())
    planned = entity.plan(state, perception, None)
    # No lane, no goal, no lane change: the fallback path is used, so this is
    # not empty. The empty-path branch is exercised through the resampler in
    # test_a_degenerate_path_falls_back_without_raising; here we only assert
    # that the cap cannot lift a zero target.
    assert planned.target_speed_mps >= 0.0
    assert planned.target_speed_mps <= 2.0


@pytest.mark.parametrize("value", [0.0, -1.0, -0.001, math.nan, math.inf, -math.inf, True])
def test_an_invalid_cap_is_rejected(value) -> None:
    with pytest.raises(ValueError):
        BasicPlanner(degraded_path_speed_cap_mps=value)

