"""Issue #31 phase 2: the overlap reason, and the guarantee that it changes nothing."""

from __future__ import annotations

import itertools

import pytest

from group2_autonomy.core import Detection, PerceptionResult
from group2_autonomy.planning.basic_planner import (
    OVERLAP_REASON_BEYOND_PATH_END,
    OVERLAP_REASON_CORRIDOR_CONFIRMED,
    OVERLAP_REASON_LANE_FILTER,
    OVERLAP_REASON_NO_BOUNDS,
    OVERLAP_REASON_PATH_PROJECTION,
    OVERLAP_REASON_PATH_PROJECTION_EXTENDED,
    OVERLAP_REASON_SHORT_PATH,
    BasicPlanner,
)

FRONT_OVERHANG_M = 3.6775
SLOW_DISTANCE_M = 10.0
MARGIN_M = 0.35
CRUISE_MPS = 25.0

#: A real planned path: 10 m along the ego axis.
PLANNED_PATH = ((0.0, 0.0), (5.0, 0.0), (10.0, 0.0))
ONE_POINT_PATH = ((0.0, 0.0),)


def planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=1.0,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
        **kwargs,
    )


def detection(
    distance_m,
    lateral_bounds_m=(-0.5, 0.5),
    corridor_confirmed: bool = False,
) -> Detection:
    return Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name="vehicle",
        confidence=0.9,
        distance_m=distance_m,
        lateral_bounds_m=lateral_bounds_m,
        corridor_confirmed=corridor_confirmed,
    )


def pre_issue31_overlaps_path(
    instance: BasicPlanner,
    item: Detection,
    path,
    half_width_m: float = 1.75,
) -> bool:
    """The overlap predicate exactly as it was before issue #31.

    Copied verbatim from the base revision (5a901d1) so the comparison below is
    against the shipped rule, not against a paraphrase of it. It is the
    reference implementation for "the reason must not change the answer".
    """
    if getattr(item, "corridor_confirmed", False):
        return True

    if item.lateral_bounds_m is None or item.distance_m is None:
        return True

    if len(path) < 2:
        return True

    x = float(item.distance_m)

    segments = [
        (a, b)
        for a, b in itertools.pairwise(path)
        if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]
    ]

    if not segments:
        return True

    a, b = segments[0]

    y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])

    left, right = item.lateral_bounds_m

    width = half_width_m + instance.obstacle_lane_margin_m

    return right >= y - width and left <= y + width


class _PreIssue31Planner(BasicPlanner):
    """A planner whose overlap predicate is the pre-#31 one.

    It overrides the detail function, so every caller -- including
    _speed_from_obstacles -- sees the old answer while the new reason field is
    carried along unused.
    """

    def _obstacle_overlaps_path_detail(self, item, path, half_width_m=1.75):
        return (
            pre_issue31_overlaps_path(self, item, path, half_width_m),
            OVERLAP_REASON_LANE_FILTER,
        )


@pytest.mark.parametrize(
    ("distance_m", "lateral_bounds_m"),
    [
        (30.0, (-0.5, 0.5)),
        (30.0, (5.0, 6.0)),
        (12.0, (-0.5, 0.5)),
        (8.0, (-0.5, 0.5)),
        (8.0, (4.5, 5.5)),
        (3.0, (-0.5, 0.5)),
        (0.0, (-0.5, 0.5)),
    ],
)
def test_a_detection_beyond_the_path_end_is_reported(
    distance_m, lateral_bounds_m
) -> None:
    """Past the end of the path the reason names how it was placed.

    A detection inside the tangent extension is projected onto it (issue 31
    item A); only one past the end of the extension stays fail-closed.
    """
    instance = planner()
    item = detection(distance_m, lateral_bounds_m)
    overlaps, reason = instance._obstacle_overlaps_path_detail(item, PLANNED_PATH)
    assert overlaps is pre_issue31_overlaps_path(instance, item, PLANNED_PATH)
    if distance_m > PLANNED_PATH[-1][0]:
        extension_end_m = PLANNED_PATH[-1][0] + SLOW_DISTANCE_M + FRONT_OVERHANG_M
        if distance_m > extension_end_m:
            assert overlaps is True
            assert reason == OVERLAP_REASON_BEYOND_PATH_END
        else:
            assert reason == OVERLAP_REASON_PATH_PROJECTION_EXTENDED


def test_a_detection_behind_the_path_start_is_also_beyond_the_end() -> None:
    # Detection forbids a negative distance, so the case is built with a path
    # that starts 5 m ahead of the ego.
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(2.0), ((5.0, 0.0), (10.0, 0.0))
    )
    assert overlaps is True
    assert reason == OVERLAP_REASON_BEYOND_PATH_END


@pytest.mark.parametrize(
    ("distance_m", "lateral_bounds_m", "expected_reason"),
    [
        (8.0, (-0.5, 0.5), OVERLAP_REASON_PATH_PROJECTION),
        (8.0, (4.5, 5.5), OVERLAP_REASON_PATH_PROJECTION),
        (8.0, None, OVERLAP_REASON_NO_BOUNDS),
        (None, (-0.5, 0.5), OVERLAP_REASON_NO_BOUNDS),
    ],
)
def test_every_reason_is_reported_for_a_real_path(
    distance_m, lateral_bounds_m, expected_reason
) -> None:
    instance = planner()
    _overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(distance_m, lateral_bounds_m), PLANNED_PATH
    )
    assert reason == expected_reason


def test_the_corridor_confirmed_flag_is_reported_first() -> None:
    instance = planner()
    overlaps, reason = instance._obstacle_overlaps_path_detail(
        detection(30.0, None, corridor_confirmed=True), PLANNED_PATH
    )
    assert overlaps is True
    assert reason == OVERLAP_REASON_CORRIDOR_CONFIRMED


def test_a_degenerate_path_reports_the_short_path_reason() -> None:
    """The fallback line starts at the ego, so it cannot place a NaN distance.

    Detection rejects a negative distance, so a non-finite one is the only
    reachable way to make the short-path fallback fail closed.
    """
    instance = planner()
    _overlaps, nan = instance._obstacle_overlaps_path_detail(
        detection(float("nan")), ONE_POINT_PATH
    )
    assert nan == OVERLAP_REASON_SHORT_PATH
    _overlaps, ahead = instance._obstacle_overlaps_path_detail(
        detection(8.0), ONE_POINT_PATH
    )
    assert ahead == OVERLAP_REASON_PATH_PROJECTION


def test_the_reason_reaches_last_obstacle_nearest() -> None:
    instance = planner()
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(detection(30.0),),
    )
    instance._speed_from_obstacles(perception, PLANNED_PATH, corridor_path=PLANNED_PATH)
    assert instance.last_obstacle_nearest["overlap_reason"] == (
        OVERLAP_REASON_BEYOND_PATH_END
    )
    assert instance.last_fail_closed_overlap_count == 1


def test_the_fail_closed_count_is_exposed_by_the_planner() -> None:
    from group2_autonomy.core import NavigationGoal, VehicleState

    # prefer_navigation_route makes the planner project the camera detections
    # onto the planned path instead of the lane channel.
    instance = planner(prefer_navigation_route=True)
    state = VehicleState(
        speed_mps=0.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )
    perception = PerceptionResult(timestamp=1.0, detections=(detection(30.0),))
    goal = NavigationGoal(waypoints=PLANNED_PATH)
    instance.plan(state, perception, goal)
    assert instance.last_speed_limit_sources["fail_closed_overlap_count"] == 1
    assert instance.last_obstacle_nearest["overlap_reason"] == (
        OVERLAP_REASON_BEYOND_PATH_END
    )


def test_the_fail_closed_count_is_zero_for_a_confirmed_overlap() -> None:
    instance = planner()
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(detection(8.0),),
    )
    instance._speed_from_obstacles(perception, PLANNED_PATH, corridor_path=PLANNED_PATH)
    assert instance.last_fail_closed_overlap_count == 0


def test_the_camera_channel_without_a_path_reports_lane_filter() -> None:
    instance = planner()
    perception = PerceptionResult(timestamp=1.0, detections=(detection(8.0),))
    instance._speed_from_obstacles(perception, None)
    assert instance.last_obstacle_nearest["overlap_reason"] == OVERLAP_REASON_LANE_FILTER


@pytest.mark.parametrize(
    ("distance_m", "lateral_bounds_m"),
    [
        (0.0, (-0.5, 0.5)),
        (2.0, (-0.5, 0.5)),
        (4.0, (-0.5, 0.5)),
        (6.0, (1.0, 2.0)),
        (8.0, (2.5, 3.5)),
        (10.0, (-0.5, 0.5)),
        (15.0, (-0.5, 0.5)),
        (30.0, (-0.5, 0.5)),
        (60.0, (-3.0, -2.0)),
    ],
)
def test_the_target_speed_is_bit_identical_to_the_pre_issue31_rule(
    distance_m, lateral_bounds_m
) -> None:
    """The reason is diagnostic: it must not move the target by one bit.

    Only real multi-point paths are compared. A degenerate path is where phase 1
    deliberately changed the answer, and a detection laterally outside the
    tangent extension is where item A did, so those live in their own tests.
    """
    item = detection(distance_m, lateral_bounds_m)
    perception = PerceptionResult(timestamp=1.0, detections=(item,))
    old = _PreIssue31Planner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=1.0,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
    )
    new = planner()
    old_overlaps = pre_issue31_overlaps_path(old, item, PLANNED_PATH)
    new_overlaps, _reason = new._obstacle_overlaps_path_detail(item, PLANNED_PATH)
    assert new_overlaps is old_overlaps
    assert old._speed_from_obstacles(
        perception, PLANNED_PATH, corridor_path=PLANNED_PATH
    ) == new._speed_from_obstacles(
        perception, PLANNED_PATH, corridor_path=PLANNED_PATH
    )


def test_the_envelope_still_applies_to_a_beyond_end_overlap() -> None:
    """Phase 2 only names the reason; the envelope still acts on the overlap."""
    instance = planner(obstacle_envelope_decel_mps2=2.5)
    perception = PerceptionResult(timestamp=1.0, detections=(detection(12.0),))
    speed = instance._speed_from_obstacles(
        perception, PLANNED_PATH, corridor_path=PLANNED_PATH
    )
    assert instance.last_obstacle_nearest["overlap_reason"] == (
        OVERLAP_REASON_PATH_PROJECTION_EXTENDED
    )
    clearance = 12.0 - FRONT_OVERHANG_M
    expected = (2.0 * 2.5 * (clearance - 5.0)) ** 0.5
    assert speed == pytest.approx(expected)

