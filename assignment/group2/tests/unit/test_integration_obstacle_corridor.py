"""Issue #49 item 5: the obstacle rule follows the executed path, not a goal.

These tests use the real BasicPlanner. They check the decision function only:
which corridor the camera detections are projected onto, whether an obstacle on a
turning visual path is discarded by the straight lane filter, and whether a hold
is reported as a legal traffic wait only while its evidence is fresh.
"""

from __future__ import annotations

from group2_autonomy.core import (
    Detection,
    LaneResult,
    PerceptionResult,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

STRAIGHT_LANE_HALF_WIDTH_M = 1.75


def _state(timestamp: float, speed: float = 4.0, x: float = 0.0) -> VehicleState:
    return VehicleState(
        speed_mps=speed,
        position=(x, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def _curve_lane(confidence: float = 0.95) -> LaneResult:
    """A left-curving executed centreline with the incoming straight lane boundaries.

    The centreline is valid under the 0.5 m step bound. The boundaries deliberately
    stay on the straight incoming lane: that is the state the old camera filter used,
    and it is why a real obstacle on the turning path was discarded.
    """
    points = tuple((float(index), 0.01 * float(index) ** 2) for index in range(25))
    return LaneResult(
        centreline=points,
        confidence=confidence,
        lateral_offset_m=0.0,
        heading_error_rad=0.0,
        left_boundary=tuple((x, STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
        right_boundary=tuple((x, -STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
    )


def _straight_lane(confidence: float = 0.95) -> LaneResult:
    points = tuple((index * 2.0, 0.0) for index in range(11))
    return LaneResult(
        centreline=points,
        confidence=confidence,
        lateral_offset_m=0.0,
        heading_error_rad=0.0,
        left_boundary=tuple((x, STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
        right_boundary=tuple((x, -STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
    )


def _detection(distance, lateral_bounds, *, fresh=True, observed_at=None):
    return Detection(
        bounding_box=(100.0, 100.0, 140.0, 160.0),
        class_name="vehicle",
        confidence=0.9,
        tracking_id=1,
        distance_m=distance,
        lateral_bounds_m=lateral_bounds,
        observed_at=observed_at,
        is_fresh=fresh,
    )


def _road_only(**kwargs) -> BasicPlanner:
    options = {
        "cruise_speed_mps": 8.0,
        "minimum_speed_mps": 1.0,
        "smoothing_window": 1,
        "slow_distance_m": 10.0,
        "obstacle_lane_margin_m": 0.35,
        "front_overhang_m": 3.6775,
        "road_only_vision": True,
    }
    options.update(kwargs)
    return BasicPlanner(**options)


def _warm(planner: BasicPlanner, lane, frames: int = 8):
    for index in range(frames):
        timestamp = 0.1 * index
        planner.plan(_state(timestamp), PerceptionResult(timestamp=timestamp, lane_result=lane))


def _perception(timestamp, lane, detections=()):
    return PerceptionResult(
        timestamp=timestamp,
        lane_result=lane,
        detections=tuple(detections),
    )


def test_turning_path_obstacle_is_not_discarded_by_the_straight_lane_filter():
    lane = _curve_lane()
    planner = _road_only()
    path = lane.centreline
    # The object sits on the turning path but outside the straight lane band.
    detection = _detection(8.0, (2.5, 3.5))
    assert planner._obstacle_overlaps_lane(detection, lane) is False
    overlaps, reason = planner._obstacle_overlaps_path_detail(detection, path)
    assert overlaps is True
    assert reason == "path_projection"

    _warm(planner, lane)
    result = planner.plan(_state(0.8), _perception(0.8, lane, (detection,)))
    assert result.target_speed_mps == 0.0
    assert planner.last_obstacle_nearest["overlap_reason"] == "path_projection"


def test_adjacent_lane_object_does_not_stop_a_visual_run():
    lane = _straight_lane()
    planner = _road_only()
    _warm(planner, lane)
    adjacent = _detection(8.0, (2.5, 4.0))
    result = planner.plan(_state(0.8), _perception(0.8, lane, (adjacent,)))
    assert result.target_speed_mps > 0.0
    assert planner.last_obstacle_nearest is None


def test_object_in_path_stops_without_any_navigation_goal():
    lane = _straight_lane()
    planner = _road_only()
    _warm(planner, lane)
    ahead = _detection(8.0, (-0.9, 0.9))
    result = planner.plan(_state(0.8), _perception(0.8, lane, (ahead,)))
    assert result.target_speed_mps == 0.0
    assert planner.last_obstacle_nearest["overlap_reason"] == "path_projection"
    nearest = planner.last_obstacle_nearest
    # Distance is from the vehicle origin; clearance subtracts the front extent once.
    assert nearest["forward_m"] == 8.0
    assert nearest["clearance_m"] == 8.0 - 3.6775


def test_obstacle_release_after_the_missed_frame_allowance():
    lane = _straight_lane()
    planner = _road_only(max_obstacle_missed_frames=2)
    _warm(planner, lane)
    ahead = _detection(8.0, (-0.9, 0.9))
    stopped = planner.plan(_state(0.8), _perception(0.8, lane, (ahead,)))
    assert stopped.target_speed_mps == 0.0
    # The first two clear cycles retain the stop, then the road is accepted as clear.
    retained = planner.plan(_state(0.9), _perception(0.9, lane))
    assert retained.target_speed_mps == 0.0
    planner.plan(_state(1.0), _perception(1.0, lane))
    released = planner.plan(_state(1.1), _perception(1.1, lane))
    assert released.target_speed_mps > 0.0


def test_legal_wait_requires_fresh_obstacle_evidence():
    lane = _straight_lane()
    planner = _road_only()
    _warm(planner, lane)
    fresh = _detection(8.0, (-0.9, 0.9), observed_at=0.8)
    planner.plan(_state(0.8), _perception(0.8, lane, (fresh,)))
    assert planner.last_hold["obstacle"] is True
    assert planner.last_hold["legal_wait"] is True

    stale = _detection(8.0, (-0.9, 0.9), fresh=False, observed_at=0.8)
    planner.plan(_state(2.0), _perception(2.0, lane, (stale,)))
    assert planner.last_hold["obstacle"] is False
    assert planner.last_hold["legal_wait"] is False

def _short_lane() -> LaneResult:
    """The model's usable output ends at 12 m, i.e. a span shorter than 10 m."""
    points = tuple((7.3 + index * 1.0, 0.0) for index in range(6))
    return LaneResult(
        centreline=points,
        confidence=0.95,
        lateral_offset_m=0.0,
        heading_error_rad=0.0,
        left_boundary=tuple((x, STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
        right_boundary=tuple((x, -STRAIGHT_LANE_HALF_WIDTH_M) for x, _ in points),
    )


def test_short_path_explained_by_a_fresh_in_path_obstacle():
    lane = _short_lane()
    planner = _road_only(max_perception_age_s=0.2)
    for index in range(8):
        timestamp = 0.1 * index
        obstacle = _detection(8.5, (-0.9, 0.9), observed_at=timestamp)
        result = planner.plan(
            _state(timestamp), _perception(timestamp, lane, (obstacle,)))
    assert planner.last_road_only_validity == "forward_extent_short_obstacle"
    assert planner.last_path_source == "ego_corridor"
    assert result.target_speed_mps == 0.0
    assert planner.last_hold["obstacle"] is True

    # The same camera observation consumed on a later control cycle keeps its
    # detections (is_fresh False) but is the same evidence: the path stays valid.
    reused = _detection(8.5, (-0.9, 0.9), fresh=False, observed_at=0.7)
    planner.plan(_state(0.75), _perception(0.7, lane, (reused,)))
    assert planner.last_road_only_validity == "forward_extent_short_obstacle"
    assert planner.last_path_source == "ego_corridor"

    # A detection from an older image within the perception-age budget is still
    # the same scene (the object detector runs at its own interval).
    older = _detection(8.5, (-0.9, 0.9), fresh=False, observed_at=0.62)
    planner.plan(_state(0.85), _perception(0.8, lane, (older,)))
    assert planner.last_road_only_validity == "forward_extent_short_obstacle"

    # A single missed detection frame keeps the explanation (0.5 s memory), so a
    # dropout cannot turn the obstacle stop into a vision-loss stop.
    planner.plan(_state(0.85), _perception(0.8, lane, ()))
    assert planner.last_road_only_validity == "forward_extent_short_obstacle"

    # Outside both the age budget and the memory it is stale evidence: the short
    # path is not excused and the fail-closed stop applies.
    stale = _detection(8.5, (-0.9, 0.9), fresh=False, observed_at=0.1)
    planner.plan(_state(2.0), _perception(1.95, lane, (stale,)))
    assert planner.last_road_only_validity == "forward_extent_short"

def test_low_confidence_short_path_is_explained_by_the_obstacle():
    lane = _short_lane()
    lane = LaneResult(
        centreline=lane.centreline,
        confidence=0.2,  # below min_lane_confidence (0.30)
        lateral_offset_m=0.0,
        heading_error_rad=0.0,
        left_boundary=lane.left_boundary,
        right_boundary=lane.right_boundary,
    )
    planner = _road_only(max_perception_age_s=0.2)
    for index in range(8):
        timestamp = 0.1 * index
        obstacle = _detection(8.5, (-0.9, 0.9), observed_at=timestamp)
        result = planner.plan(_state(timestamp), _perception(timestamp, lane, (obstacle,)))
    assert planner.last_road_only_validity == "low_confidence_obstacle"
    assert planner.last_path_source == "ego_corridor"
    assert result.target_speed_mps == 0.0


def test_low_confidence_long_path_is_not_explained():
    points = tuple((7.3 + index * 2.0, 0.0) for index in range(10))  # ~18 m span
    lane = LaneResult(centreline=points, confidence=0.2, lateral_offset_m=0.0,
                      heading_error_rad=0.0)
    planner = _road_only(max_perception_age_s=0.2)
    for index in range(8):
        timestamp = 0.1 * index
        obstacle = _detection(8.5, (-0.9, 0.9), observed_at=timestamp)
        planner.plan(_state(timestamp), _perception(timestamp, lane, (obstacle,)))
    assert planner.last_road_only_validity == "low_confidence"
    assert planner.last_path_source == "none"

def test_stop_at_the_obstacle_threshold_is_attributed_to_the_obstacle():
    """The fail-closed zero may land 0.3 m short of the rule; the cause is the obstacle."""
    lane = _short_lane()
    planner = _road_only(max_perception_age_s=0.2)
    for index in range(8):
        timestamp = 0.1 * index
        obstacle = _detection(8.5, (-0.9, 0.9), observed_at=timestamp)
        planner.plan(_state(timestamp), _perception(timestamp, lane, (obstacle,)))
    # 9.0 m forward = 5.32 m clearance: still in the rule's slow band, while the
    # short stop path already forces zero. The cause is the obstacle.
    near = _detection(9.0, (-0.9, 0.9), observed_at=0.8)
    result = planner.plan(_state(0.8), _perception(
        0.8, LaneResult(centreline=(), confidence=0.0), (near,)))
    assert result.target_speed_mps == 0.0
    assert planner.last_hold["obstacle"] is True
    assert planner.last_hold["obstacle_stop_mechanism"] in (
        "obstacle_rule", "vision_loss_at_obstacle")
    # The held clearance is above the raw rule threshold but inside the
    # documented attribution tolerance.
    assert planner.last_obstacle_nearest["clearance_m"] == 9.0 - 3.6775
    assert planner.last_obstacle_nearest["clearance_m"] > planner.stop_distance_m




def test_short_path_without_an_in_path_obstacle_stays_a_stop():
    lane = _short_lane()
    planner = _road_only()
    adjacent = _detection(8.5, (2.5, 4.0))
    for index in range(8):
        timestamp = 0.1 * index
        result = planner.plan(
            _state(timestamp), _perception(timestamp, lane, (adjacent,)))
    assert planner.last_road_only_validity == "forward_extent_short"
    assert planner.last_path_source == "none"
    assert result.target_speed_mps == 0.0

