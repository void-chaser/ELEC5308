"""Tests for the basic planning module."""

import math
from dataclasses import replace

import pytest

from group2_autonomy.core import (
    Detection,
    LaneResult,
    NavigationGoal,
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner


def make_vehicle_state() -> VehicleState:
    """Create a simple vehicle state for testing."""

    return VehicleState(
        speed_mps=4.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )


def make_straight_lane() -> LaneResult:
    """Create a reliable straight lane for testing."""

    return LaneResult(
        centreline=(
            (0.0, 0.0),
            (2.0, 0.0),
            (4.0, 0.0),
            (6.0, 0.0),
        ),
        confidence=0.9,
    )


def make_bounded_straight_lane() -> LaneResult:
    """Create a straight ego corridor with explicit lane boundaries."""

    return LaneResult(
        left_boundary=((0.0, 1.75), (10.0, 1.75)),
        right_boundary=((0.0, -1.75), (10.0, -1.75)),
        centreline=((0.0, 0.0), (10.0, 0.0)),
        confidence=0.9,
    )


def make_obstacle(
    distance_m: float | None,
    lateral_bounds_m: tuple[float, float] | None = None,
) -> Detection:
    """Create a detected obstacle at a specified distance."""

    return Detection(
        bounding_box=(100.0, 100.0, 200.0, 200.0),
        class_name="car",
        confidence=0.9,
        distance_m=distance_m,
        lateral_bounds_m=lateral_bounds_m,
    )


def make_perception_with_distance(
    distance_m: float | None,
    timestamp: float = 1.0,
) -> PerceptionResult:
    """Create perception with a straight lane and optional obstacle."""

    detections = (
        ()
        if distance_m is None
        else (make_obstacle(distance_m),)
    )

    return PerceptionResult(
        timestamp=timestamp,
        detections=detections,
        lane_result=make_straight_lane(),
    )


def make_constant_turn_path(
    angle_degrees: float,
) -> tuple[tuple[float, float], ...]:
    """Create a short path containing one genuine turn."""

    angle = math.radians(angle_degrees)

    return (
        (0.0, 0.0),
        (1.0, 0.0),
        (
            1.0 + math.cos(angle),
            math.sin(angle),
        ),
        (
            1.0 + 2.0 * math.cos(angle),
            2.0 * math.sin(angle),
        ),
    )


def test_planner_uses_lane_centreline() -> None:
    planner = BasicPlanner()

    lane = LaneResult(
        centreline=(
            (0.0, 0.0),
            (2.0, 0.1),
            (4.0, 0.2),
            (6.0, 0.3),
        ),
        confidence=0.9,
    )

    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=lane,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )

    assert len(path.waypoints) >= 2
    assert path.waypoints[0] == lane.centreline[0]
    assert path.waypoints[-1] == lane.centreline[-1]
    assert path.target_speed_mps > 0.0


def test_planner_uses_goal_when_lane_confidence_is_low() -> None:
    planner = BasicPlanner(
        min_lane_confidence=0.5,
    )

    lane = LaneResult(
        centreline=(
            (0.0, 0.0),
            (2.0, 0.0),
        ),
        confidence=0.2,
    )

    goal = NavigationGoal(
        waypoints=(
            (0.0, 0.0),
            (3.0, 1.0),
            (6.0, 2.0),
        )
    )

    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=lane,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
        goal=goal,
    )

    assert path.waypoints[0] == goal.waypoints[0]
    assert path.waypoints[-1] == goal.waypoints[-1]


def test_planner_uses_fallback_without_lane_or_goal() -> None:
    planner = BasicPlanner(
        fallback_distance_m=10.0,
    )

    perception = PerceptionResult(
        timestamp=1.0,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )

    assert path.waypoints[0] == (0.0, 0.0)
    assert path.waypoints[-1] == (10.0, 0.0)


def test_planner_uses_fallback_speed_without_lane_or_goal() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        fallback_speed_mps=0.0,
    )

    perception = PerceptionResult(
        timestamp=1.0,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )

    assert path.target_speed_mps == 0.0


def test_planner_keeps_cruise_speed_without_obstacles() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
    )

    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=make_straight_lane(),
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )

    assert path.target_speed_mps == 5.0


def test_planner_slows_for_near_object() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=make_perception_with_distance(8.0),
    )

    assert path.target_speed_mps == pytest.approx(3.0)


def test_planner_stops_for_close_object() -> None:
    planner = BasicPlanner(
        stop_distance_m=5.0,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=make_perception_with_distance(3.0),
    )

    assert path.target_speed_mps == 0.0
    assert planner._obstacle_stop_active


def test_planner_still_brakes_for_a_reused_obstacle() -> None:
    """A cached obstacle is still physically there, so it must still brake.

    ``is_fresh`` gates authorisation of new manoeuvres (lane-change visual
    evidence); it is not a reason to stop braking for an object that was seen
    in a slightly older frame.
    """
    planner = BasicPlanner(stop_distance_m=5.0)
    stale_obstacle = replace(make_obstacle(3.0), is_fresh=False, observed_at=0.8)
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(stale_obstacle,),
        lane_result=make_straight_lane(),
        is_fresh=False,
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0
    assert planner._obstacle_stop_active


def test_planner_ignores_close_object_outside_ego_corridor() -> None:
    """A close vehicle wholly in an adjacent lane must not trigger a stop."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        minimum_speed_mps=1.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        obstacle_lane_margin_m=0.35,
    )
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(
            make_obstacle(
                4.6,
                lateral_bounds_m=(2.3, 4.1),
            ),
        ),
        lane_result=make_bounded_straight_lane(),
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(10.0)
    assert not planner._obstacle_stop_active


def test_planner_stops_for_close_object_overlapping_ego_corridor() -> None:
    """Lateral filtering must preserve braking for a real in-lane obstacle."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        obstacle_lane_margin_m=0.35,
    )
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(
            make_obstacle(
                4.6,
                lateral_bounds_m=(-0.9, 0.9),
            ),
        ),
        lane_result=make_bounded_straight_lane(),
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0
    assert planner._obstacle_stop_active


def plan_lane_path(
    planner: BasicPlanner,
    waypoints: tuple[tuple[float, float], ...],
):
    """Run lane waypoints through the public planner interface."""

    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=LaneResult(
            centreline=waypoints,
            confidence=0.9,
        ),
    )

    return planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )


@pytest.mark.parametrize(
    "waypoint_count",
    [5, 9, 15, 21, 31, 41],
)
@pytest.mark.parametrize(
    "position_name",
    ["near_start", "middle", "near_end"],
)
def test_public_plan_ignores_isolated_raw_curvature_outlier(
    waypoint_count: int,
    position_name: str,
) -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    if position_name == "near_start":
        outlier_index = 1
    elif position_name == "middle":
        outlier_index = waypoint_count // 2
    else:
        outlier_index = waypoint_count - 2

    waypoints = tuple(
        (
            float(index),
            2.0 if index == outlier_index else 0.0,
        )
        for index in range(waypoint_count)
    )

    path = plan_lane_path(planner, waypoints)

    assert path.target_speed_mps == pytest.approx(5.0)


def test_public_plan_removes_dense_point_nine_metre_spike() -> None:
    """A dense 0.9 m one-point spike should be treated as perception noise."""

    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=0.1,
        lane_outlier_residual_ratio=0.5,
    )

    waypoints = (
        (0.0, 0.0),
        (0.2, 0.0),
        (0.4, 0.9),
        (0.6, 0.0),
        (0.8, 0.0),
    )

    path = plan_lane_path(planner, waypoints)
    lateral_values = [point[1] for point in path.waypoints]

    assert max(abs(value) for value in lateral_values) < 1e-9
    assert path.target_speed_mps == pytest.approx(5.0)


def test_public_plan_preserves_sparse_gentle_s_curve() -> None:
    """A sparse +/-1.1 m S-curve is valid geometry, not a one-point spike."""

    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=1.0,
        lane_outlier_residual_ratio=0.5,
    )

    waypoints = (
        (0.0, 0.0),
        (10.0, 1.1),
        (20.0, 0.0),
        (30.0, -1.1),
        (40.0, 0.0),
    )

    path = plan_lane_path(planner, waypoints)
    lateral_values = [point[1] for point in path.waypoints]

    assert max(lateral_values) > 1.0
    assert min(lateral_values) < -1.0
    assert 1.5 <= path.target_speed_mps < 5.0
    assert math.isfinite(path.target_speed_mps)


def test_public_plan_sparse_gentle_s_curve_keeps_reduced_speed_with_default_smoothing() -> None:
    """Smoothing must not hide the source curvature used for speed selection."""

    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        waypoint_spacing_m=1.0,
        lane_outlier_residual_ratio=0.5,
    )

    waypoints = (
        (0.0, 0.0),
        (10.0, 1.1),
        (20.0, 0.0),
        (30.0, -1.1),
        (40.0, 0.0),
    )

    path = plan_lane_path(planner, waypoints)
    lateral_values = [point[1] for point in path.waypoints]

    assert max(lateral_values) > 0.3
    assert min(lateral_values) < -0.3
    assert path.target_speed_mps == pytest.approx(4.0)


@pytest.mark.parametrize(
    ("angle_degrees", "expected_speed"),
    [
        (10.0, 4.0),
        (20.0, 3.0),
        (45.0, 1.5),
    ],
)
def test_public_plan_preserves_genuine_curve_speed_categories(
    angle_degrees: float,
    expected_speed: float,
) -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=1.0,
    )

    path = plan_lane_path(
        planner,
        make_constant_turn_path(angle_degrees),
    )

    assert path.target_speed_mps == pytest.approx(expected_speed)


def test_public_plan_preserves_valid_s_shaped_path() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=1.0,
    )

    waypoints = (
        (0.0, 0.0),
        (1.0, 0.2),
        (2.0, 0.6),
        (3.0, 0.8),
        (4.0, 0.5),
        (5.0, 0.0),
        (6.0, -0.4),
    )

    path = plan_lane_path(planner, waypoints)
    lateral_values = [point[1] for point in path.waypoints]

    assert max(lateral_values) > 0.5
    assert lateral_values[-1] < 0.0
    assert path.target_speed_mps < planner.cruise_speed_mps
    assert math.isfinite(path.target_speed_mps)


def test_public_plan_preserves_short_s_shaped_lane_geometry() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=0.25,
        lane_outlier_residual_ratio=0.5,
    )

    waypoints = (
        (0.0, 0.0),
        (1.0, 0.5),
        (2.0, 0.0),
        (3.0, -0.5),
        (4.0, 0.0),
    )

    path = plan_lane_path(planner, waypoints)
    lateral_values = [point[1] for point in path.waypoints]

    assert max(lateral_values) > 0.4
    assert min(lateral_values) < -0.4
    assert path.target_speed_mps < planner.cruise_speed_mps


def test_navigation_goal_waypoints_bypass_lane_despiking() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        waypoint_spacing_m=0.25,
        lane_outlier_residual_ratio=0.1,
    )

    goal_waypoints = (
        (0.0, 0.0),
        (1.0, 0.5),
        (2.0, 0.0),
        (3.0, -0.5),
        (4.0, 0.0),
    )

    perception = PerceptionResult(timestamp=1.0)
    goal = NavigationGoal(waypoints=goal_waypoints)

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
        goal=goal,
    )
    lateral_values = [point[1] for point in path.waypoints]

    # A very strict lane outlier ratio would alter these extrema if
    # lane-specific despiking were incorrectly applied to navigation goals.
    assert max(lateral_values) > 0.4
    assert min(lateral_values) < -0.4
    assert path.target_speed_mps < planner.cruise_speed_mps




@pytest.mark.parametrize(
    ("angle_degrees", "expected_speed"),
    [
        (10.0, 4.0),
        (20.0, 3.0),
        (45.0, 1.5),
    ],
)
def test_genuine_curves_keep_expected_speed_category(
    angle_degrees: float,
    expected_speed: float,
) -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    speed = planner._speed_from_path_curvature(
        make_constant_turn_path(angle_degrees)
    )

    assert speed == pytest.approx(expected_speed)


def test_curvature_decision_is_independent_of_straight_padding() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    base = make_constant_turn_path(20.0)

    padded = (
        (-3.0, 0.0),
        (-2.0, 0.0),
        (-1.0, 0.0),
        *base,
        (
            base[-1][0] + math.cos(math.radians(20.0)),
            base[-1][1] + math.sin(math.radians(20.0)),
        ),
        (
            base[-1][0] + 2.0 * math.cos(math.radians(20.0)),
            base[-1][1] + 2.0 * math.sin(math.radians(20.0)),
        ),
    )

    base_speed = planner._speed_from_path_curvature(base)
    padded_speed = planner._speed_from_path_curvature(padded)

    assert base_speed == pytest.approx(3.0)
    assert padded_speed == pytest.approx(base_speed)


def test_repeated_waypoints_produce_finite_speed() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    waypoints = (
        (0.0, 0.0),
        (1.0, 0.0),
        (1.0, 0.0),
        (2.0, 0.0),
        (3.0, 0.0),
    )

    speed = planner._speed_from_path_curvature(waypoints)

    assert math.isfinite(speed)
    assert speed == pytest.approx(5.0)


def test_high_speed_is_reduced_for_approximately_40_m_radius_curve() -> None:
    """A high cruise speed should be capped before a roughly 40 m radius bend."""

    radius_m = 40.0
    waypoints = (
        (0.0, 0.0),
        (10.0, radius_m - math.sqrt(radius_m**2 - 10.0**2)),
        (20.0, radius_m - math.sqrt(radius_m**2 - 20.0**2)),
    )
    planner = BasicPlanner(
        cruise_speed_mps=22.22,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    speed = planner._speed_from_path_curvature(waypoints)
    physical_limit = math.sqrt(
        planner.max_lateral_acceleration_mps2 * radius_m
    )

    assert speed < 20.9
    assert speed == pytest.approx(physical_limit, rel=0.03)


def test_stop_remains_active_inside_stop_region() -> None:
    planner = BasicPlanner(
        stop_distance_m=5.0,
        stop_hysteresis_m=1.0,
    )

    first = planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    )
    second = planner._speed_from_obstacles(
        make_perception_with_distance(4.8, timestamp=2.0)
    )

    assert first == 0.0
    assert second == 0.0
    assert planner._obstacle_stop_active


def test_stop_holds_inside_hysteresis_region() -> None:
    planner = BasicPlanner(
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=1.0,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    held = planner._speed_from_obstacles(
        make_perception_with_distance(5.5, timestamp=2.0)
    )

    assert held == 0.0
    assert planner._obstacle_stop_active


def test_stop_releases_at_exact_release_threshold() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=1.0,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    released = planner._speed_from_obstacles(
        make_perception_with_distance(6.0, timestamp=2.0)
    )

    assert released == pytest.approx(1.5)
    assert not planner._obstacle_stop_active


def test_stop_releases_beyond_release_threshold() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=1.0,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    released = planner._speed_from_obstacles(
        make_perception_with_distance(7.0, timestamp=2.0)
    )

    assert released == pytest.approx(2.0)
    assert not planner._obstacle_stop_active


def test_one_missed_frame_keeps_active_stop() -> None:
    planner = BasicPlanner(
        stop_distance_m=5.0,
        stop_hysteresis_m=1.0,
        max_obstacle_missed_frames=1,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    missed = planner._speed_from_obstacles(
        make_perception_with_distance(None, timestamp=2.0)
    )

    assert missed == 0.0
    assert planner._obstacle_stop_active

    reappeared = planner._speed_from_obstacles(
        make_perception_with_distance(5.5, timestamp=3.0)
    )

    assert reappeared == 0.0
    assert planner._obstacle_stop_active


def test_multiple_missed_frames_eventually_release_stop() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        stop_distance_m=5.0,
        max_obstacle_missed_frames=1,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    first_miss = planner._speed_from_obstacles(
        make_perception_with_distance(None, timestamp=2.0)
    )
    second_miss = planner._speed_from_obstacles(
        make_perception_with_distance(None, timestamp=3.0)
    )

    assert first_miss == 0.0
    assert second_miss == pytest.approx(5.0)
    assert not planner._obstacle_stop_active


def test_released_obstacle_can_reenter_stop_region() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=1.0,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.8)
    ) == 0.0

    assert planner._speed_from_obstacles(
        make_perception_with_distance(6.0, timestamp=2.0)
    ) == pytest.approx(1.5)

    assert planner._speed_from_obstacles(
        make_perception_with_distance(4.9, timestamp=3.0)
    ) == 0.0

    assert planner._obstacle_stop_active


def test_multiple_obstacles_use_current_nearest_distance() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=1.0,
    )

    perception = PerceptionResult(
        timestamp=1.0,
        detections=(
            make_obstacle(8.0),
            make_obstacle(4.5),
            make_obstacle(12.0),
        ),
        lane_result=make_straight_lane(),
    )

    assert planner._speed_from_obstacles(perception) == 0.0

    perception = PerceptionResult(
        timestamp=2.0,
        detections=(
            make_obstacle(7.0),
            make_obstacle(6.0),
        ),
        lane_result=make_straight_lane(),
    )

    assert planner._speed_from_obstacles(perception) == pytest.approx(1.5)
    assert not planner._obstacle_stop_active


def test_zero_hysteresis_keeps_stop_threshold_inclusive() -> None:
    planner = BasicPlanner(
        cruise_speed_mps=5.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_hysteresis_m=0.0,
    )

    assert planner._speed_from_obstacles(
        make_perception_with_distance(5.0)
    ) == 0.0

    released = planner._speed_from_obstacles(
        make_perception_with_distance(5.1, timestamp=2.0)
    )

    assert released == pytest.approx(1.5)
    assert not planner._obstacle_stop_active


@pytest.mark.parametrize(
    "invalid_hysteresis",
    [
        -1.0,
        float("nan"),
        float("inf"),
        float("-inf"),
    ],
)
def test_invalid_stop_hysteresis_raises_error(
    invalid_hysteresis: float,
) -> None:
    with pytest.raises(
        ValueError,
        match="finite and non-negative",
    ):
        BasicPlanner(
            stop_hysteresis_m=invalid_hysteresis,
        )


@pytest.mark.parametrize(
    "invalid_value",
    [
        -1,
        1.5,
        True,
    ],
)
def test_invalid_obstacle_missed_frames_raises_error(
    invalid_value: object,
) -> None:
    with pytest.raises(ValueError):
        BasicPlanner(
            max_obstacle_missed_frames=invalid_value,  # type: ignore[arg-type]
        )


def test_planned_path_uses_perception_timestamp() -> None:
    planner = BasicPlanner()

    perception = PerceptionResult(
        timestamp=12.5,
    )

    path = planner.plan(
        vehicle_state=make_vehicle_state(),
        perception=perception,
    )

    assert path.timestamp == 12.5


def test_invalid_cruise_speed_raises_error() -> None:
    with pytest.raises(ValueError):
        BasicPlanner(
            cruise_speed_mps=-1.0,
        )


@pytest.mark.parametrize(
    "invalid_speed",
    [float("nan"), float("inf"), float("-inf"), 25.01],
)
def test_unreasonable_cruise_speed_raises_error(
    invalid_speed: float,
) -> None:
    """Cruise speed must be finite and inside the supported planning range."""

    with pytest.raises(ValueError, match="finite and between"):
        BasicPlanner(cruise_speed_mps=invalid_speed)


def test_required_high_speed_cruise_values_are_accepted() -> None:
    """Issue #78 validation speeds must be accepted in m/s."""

    for speed_mps in (8.33, 13.89, 16.67, 22.22):
        planner = BasicPlanner(cruise_speed_mps=speed_mps)
        assert planner.cruise_speed_mps == pytest.approx(speed_mps)


def test_invalid_fallback_speed_raises_error() -> None:
    with pytest.raises(ValueError):
        BasicPlanner(
            fallback_speed_mps=-1.0,
        )


def test_invalid_lane_confidence_threshold_raises_error() -> None:
    with pytest.raises(ValueError):
        BasicPlanner(
            min_lane_confidence=1.5,
        )


def test_invalid_lane_outlier_residual_ratio_raises_error() -> None:
    with pytest.raises(
        ValueError,
        match="finite and positive",
    ):
        BasicPlanner(
            lane_outlier_residual_ratio=0.0,
        )


def test_invalid_obstacle_distances_raise_error() -> None:
    with pytest.raises(ValueError):
        BasicPlanner(
            stop_distance_m=10.0,
            slow_distance_m=5.0,
        )


def make_traffic_condition(
    condition_type: str,
    state: str,
    distance_m: float | None = None,
) -> TrafficCondition:
    """Create a traffic condition for planner testing."""

    return TrafficCondition(
        condition_type=condition_type,
        state=state,
        confidence=0.95,
        distance_m=distance_m,
    )


def make_perception_with_traffic_conditions(
    *conditions: TrafficCondition,
    timestamp: float = 1.0,
) -> PerceptionResult:
    """Create perception with a straight lane and traffic conditions."""

    return PerceptionResult(
        timestamp=timestamp,
        detections=(),
        lane_result=make_straight_lane(),
        traffic_conditions=tuple(conditions),
    )


@pytest.mark.parametrize(
    ("sign_state", "expected_speed"),
    [
        ("30", 30.0 / 3.6),
        ("50", 50.0 / 3.6),
        ("60", 60.0 / 3.6),
        ("80", 80.0 / 3.6),
    ],
)
def test_speed_limit_sign_sets_target_speed(
    sign_state: str,
    expected_speed: float,
) -> None:
    """Recognised speed-limit signs should cap the target speed."""

    planner = BasicPlanner(cruise_speed_mps=25.0)
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition("speed_limit", sign_state)
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(expected_speed)


def test_speed_limit_persists_after_sign_disappears() -> None:
    """The latest speed limit should remain active after the sign disappears."""

    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "30"),
            timestamp=1.0,
        ),
    )
    second = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(timestamp=2.0),
    )

    assert first.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert second.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def test_new_speed_limit_replaces_previous_limit() -> None:
    """A newly detected speed limit should replace the previous limit."""

    planner = BasicPlanner(cruise_speed_mps=25.0)

    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "30"),
            timestamp=1.0,
        ),
    )
    path = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "60"),
            timestamp=2.0,
        ),
    )

    assert path.target_speed_mps == pytest.approx(60.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(60.0 / 3.6)


def test_speed_limit_increase_requires_configured_confirmation() -> None:
    """A transient higher limit must not cancel a lower persistent limit."""

    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        speed_limit_increase_confirmation_s=0.5,
    )

    lower = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "30"),
            timestamp=1.0,
        ),
    )
    first_higher = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "80"),
            timestamp=2.0,
        ),
    )
    confirmed_higher = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "80"),
            timestamp=2.6,
        ),
    )

    assert lower.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert first_higher.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert confirmed_higher.target_speed_mps == pytest.approx(80.0 / 3.6)


def test_speed_limit_increase_confirmation_resets_after_detection_loss() -> None:
    """Higher-limit confirmation must be continuous across perception frames."""

    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        speed_limit_increase_confirmation_s=0.5,
    )

    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "30"),
            timestamp=1.0,
        ),
    )
    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "80"),
            timestamp=2.0,
        ),
    )
    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(timestamp=2.3),
    )
    after_gap = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "80"),
            timestamp=2.7,
        ),
    )

    assert after_gap.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def test_speed_limit_does_not_increase_lower_obstacle_speed() -> None:
    """A speed limit must not override a lower obstacle-based speed."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(make_obstacle(7.0),),
        lane_result=make_straight_lane(),
        traffic_conditions=(make_traffic_condition("speed_limit", "80"),),
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(4.0)


def test_stop_sign_stops_inside_stop_distance() -> None:
    """A nearby stop sign should request a complete stop."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition("stop_sign", "active", 4.0)
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0


def test_stop_sign_slows_vehicle_while_approaching() -> None:
    """A stop sign in the slowing region should reduce target speed."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        minimum_speed_mps=1.5,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition("stop_sign", "active", 7.0)
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(4.0)


def test_distant_stop_sign_keeps_current_speed_limit() -> None:
    """A distant stop sign should not reduce speed before the slowing region."""

    planner = BasicPlanner(cruise_speed_mps=25.0)
    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "60"),
            timestamp=1.0,
        ),
    )
    path = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 12.0),
            timestamp=2.0,
        ),
    )

    assert path.target_speed_mps == pytest.approx(60.0 / 3.6)


def test_stop_sign_without_distance_requests_safe_stop() -> None:
    """A stop sign without a reliable distance should request a safe stop."""

    planner = BasicPlanner(cruise_speed_mps=10.0)
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition("stop_sign", "active", None)
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0


def test_no_entry_requests_safe_stop() -> None:
    """An active no-entry sign should request a safe stop."""

    planner = BasicPlanner(cruise_speed_mps=10.0)
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition("no_entry", "active")
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0


@pytest.mark.parametrize(
    ("condition_type", "state"),
    [
        ("unknown_sign", "unknown"),
        ("mandatory_direction", "keep_left"),
        ("mandatory_direction", "keep_right"),
        ("mandatory_direction", "straight"),
    ],
)
def test_unsupported_route_sign_does_not_change_speed(
    condition_type: str,
    state: str,
) -> None:
    """Signs requiring unavailable route information should not alter speed."""

    planner = BasicPlanner(cruise_speed_mps=10.0)
    perception = make_perception_with_traffic_conditions(
        make_traffic_condition(condition_type, state)
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(10.0)

def test_stop_sign_does_not_clear_persistent_speed_limit() -> None:
    """A latched STOP should preserve the remembered speed limit."""

    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "50"),
            timestamp=1.0,
        ),
    )

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 4.0),
            timestamp=2.0,
        ),
    )

    held = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=3.0,
        ),
    )

    assert stopped.target_speed_mps == 0.0
    assert held.target_speed_mps == 0.0
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert planner._stop_sign_stop_active


def test_stop_sign_remains_stopped_after_detection_is_lost() -> None:
    """A latched STOP should persist after STOP-sign detection disappears."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 4.0),
            timestamp=1.0,
        ),
    )

    missed = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=2.0,
        ),
    )

    assert stopped.target_speed_mps == 0.0
    assert missed.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_stop_sign_approach_survives_detection_dropout_until_stop() -> None:
    """A STOP seen early must remain actionable after visual detection is lost."""

    planner = BasicPlanner(
        cruise_speed_mps=20.0,
        minimum_speed_mps=1.0,
        stop_distance_m=5.0,
        stop_sign_slow_distance_m=45.0,
    )
    moving_state = VehicleState(
        speed_mps=10.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )

    acquired = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 30.0),
            timestamp=1.0,
        ),
    )
    missed = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(timestamp=2.0),
    )
    stopped = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(timestamp=3.6),
    )

    assert acquired.target_speed_mps == pytest.approx(12.5)
    assert missed.target_speed_mps == pytest.approx(7.5)
    assert stopped.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_transient_stop_sign_does_not_seed_persistent_tracker() -> None:
    """A one-frame false STOP must not leave a hidden persistent stop behind."""

    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        minimum_speed_mps=1.0,
        stop_distance_m=5.0,
        stop_sign_slow_distance_m=45.0,
        stop_sign_confirmation_s=0.5,
    )

    limited = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "50"),
            timestamp=1.0,
        ),
    )
    transient = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "50"),
            make_traffic_condition("stop_sign", "active", 25.0),
            timestamp=2.0,
        ),
    )
    recovered = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "50"),
            timestamp=2.1,
        ),
    )

    assert limited.target_speed_mps == pytest.approx(50.0 / 3.6)
    assert transient.target_speed_mps < limited.target_speed_mps
    assert recovered.target_speed_mps == pytest.approx(50.0 / 3.6)
    assert planner._tracked_stop_sign_distance_m is None
    assert not planner._stop_sign_stop_active


def test_confirmed_stop_sign_survives_dropout_until_stop() -> None:
    """A temporally confirmed STOP remains tracked after visual dropout."""

    planner = BasicPlanner(
        cruise_speed_mps=20.0,
        minimum_speed_mps=1.0,
        stop_distance_m=5.0,
        stop_sign_slow_distance_m=45.0,
        stop_sign_confirmation_s=0.5,
    )
    moving_state = VehicleState(
        speed_mps=10.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )

    first_seen = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 30.0),
            timestamp=1.0,
        ),
    )
    confirmed = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 24.0),
            timestamp=1.6,
        ),
    )
    missed = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(timestamp=2.6),
    )
    stopped = planner.plan(
        moving_state,
        make_perception_with_traffic_conditions(timestamp=3.6),
    )

    assert first_seen.target_speed_mps == pytest.approx(12.5)
    assert confirmed.target_speed_mps == pytest.approx(9.5)
    assert missed.target_speed_mps == pytest.approx(4.5)
    assert stopped.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_close_stop_sign_latches_immediately_despite_confirmation_delay() -> None:
    """A STOP already inside stopping distance remains an immediate safety stop."""

    planner = BasicPlanner(
        cruise_speed_mps=20.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_sign_confirmation_s=0.5,
    )

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 4.0),
            timestamp=1.0,
        ),
    )

    assert stopped.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_stop_sign_slow_distance_does_not_change_obstacle_slowing_distance() -> None:
    """STOP lookahead tuning must not make obstacle braking start earlier."""

    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        minimum_speed_mps=1.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
        stop_sign_slow_distance_m=45.0,
    )
    perception = PerceptionResult(
        timestamp=1.0,
        detections=(make_obstacle(25.0),),
        lane_result=make_straight_lane(),
    )

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == pytest.approx(25.0)


def test_explicit_stop_release_restores_previous_speed_limit() -> None:
    """Explicit STOP release should restore the remembered speed limit."""

    planner = BasicPlanner(cruise_speed_mps=25.0)

    limited = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "50"),
            timestamp=1.0,
        ),
    )

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 4.0),
            timestamp=2.0,
        ),
    )

    held = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=3.0,
        ),
    )

    planner.release_stop_sign_stop()

    released = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=4.0,
        ),
    )

    assert limited.target_speed_mps == pytest.approx(50.0 / 3.6)
    assert stopped.target_speed_mps == 0.0
    assert held.target_speed_mps == 0.0
    assert released.target_speed_mps == pytest.approx(50.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert not planner._stop_sign_stop_active


def test_stop_sign_can_latch_again_after_explicit_release() -> None:
    """A later STOP sign should latch the planner again after release."""

    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_distance_m=5.0,
        slow_distance_m=10.0,
    )

    first_stop = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 4.0),
            timestamp=1.0,
        ),
    )

    assert first_stop.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active

    planner.release_stop_sign_stop()

    released = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=2.0,
        ),
    )

    assert released.target_speed_mps == pytest.approx(10.0)
    assert not planner._stop_sign_stop_active

    second_stop = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", 3.0),
            timestamp=3.0,
        ),
    )

    assert second_stop.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_stop_sign_without_distance_latches_safe_stop() -> None:
    """A STOP sign with unknown distance should latch the safe stop."""

    planner = BasicPlanner(cruise_speed_mps=10.0)

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", None),
            timestamp=1.0,
        ),
    )

    missed = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=2.0,
        ),
    )

    assert stopped.target_speed_mps == 0.0
    assert missed.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active



def test_stop_without_distance_does_not_skip_same_frame_speed_limit() -> None:
    """STOP processing should not make same-frame state depend on tuple order."""

    planner = BasicPlanner(cruise_speed_mps=25.0)

    stopped = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("stop_sign", "active", None),
            make_traffic_condition("speed_limit", "50"),
            timestamp=1.0,
        ),
    )

    assert stopped.target_speed_mps == 0.0
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)

    planner.release_stop_sign_stop()

    released = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            timestamp=2.0,
        ),
    )

    assert released.target_speed_mps == pytest.approx(50.0 / 3.6)


def test_multiple_speed_limits_use_most_restrictive_limit() -> None:
    """Multiple same-frame speed limits should be resolved deterministically."""

    planner = BasicPlanner(cruise_speed_mps=25.0)

    first_order = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "80"),
            make_traffic_condition("speed_limit", "30"),
            make_traffic_condition("speed_limit", "60"),
            timestamp=1.0,
        ),
    )

    assert first_order.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)

    second_order = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(
            make_traffic_condition("speed_limit", "60"),
            make_traffic_condition("speed_limit", "80"),
            make_traffic_condition("speed_limit", "30"),
            timestamp=2.0,
        ),
    )

    assert second_order.target_speed_mps == pytest.approx(30.0 / 3.6)
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def make_circular_arc(
    radius_m: float,
    start_angle_rad: float,
    end_angle_rad: float,
    sample_count: int,
) -> tuple[tuple[float, float], ...]:
    """Create points sampled from one physical circular arc."""

    return tuple(
        (
            radius_m * math.sin(angle),
            radius_m * (1.0 - math.cos(angle)),
        )
        for angle in (
            start_angle_rad
            + (end_angle_rad - start_angle_rad) * index / (sample_count - 1)
            for index in range(sample_count)
        )
    )


def test_short_genuine_tight_bend_inside_long_gentle_curve_reduces_speed() -> None:
    """A short supported tight bend must survive long gentle path sections."""

    planner = BasicPlanner(
        cruise_speed_mps=22.22,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )

    # Radius samples from a long gentle section dominate numerically, while the
    # middle contains several consecutive samples from a genuine tight bend.
    gentle_radius_m = 120.0
    tight_radius_m = 20.0
    gentle = make_circular_arc(gentle_radius_m, 0.0, 0.18, 9)

    # Continue with a short 20 m-radius bend from the end of the gentle arc.
    heading = 0.18
    start_x, start_y = gentle[-1]
    tight_local = make_circular_arc(tight_radius_m, 0.0, 0.30, 5)
    tight = tuple(
        (
            start_x + x * math.cos(heading) - y * math.sin(heading),
            start_y + x * math.sin(heading) + y * math.cos(heading),
        )
        for x, y in tight_local[1:]
    )

    path = gentle + tight
    speed = planner._speed_from_path_curvature(path)
    tight_physical_limit = math.sqrt(
        planner.max_lateral_acceleration_mps2 * tight_radius_m
    )

    assert speed < planner.cruise_speed_mps
    assert speed == pytest.approx(tight_physical_limit, rel=0.08)


@pytest.mark.parametrize("sample_count", [7, 13, 25])
def test_same_physical_curve_sampling_density_keeps_curvature_speed_limit(
    sample_count: int,
) -> None:
    """Curvature speed should depend on geometry, not waypoint density."""

    radius_m = 30.0
    planner = BasicPlanner(
        cruise_speed_mps=22.22,
        minimum_speed_mps=1.5,
        smoothing_window=1,
    )
    waypoints = make_circular_arc(radius_m, 0.0, 0.6, sample_count)

    speed = planner._speed_from_path_curvature(waypoints)
    expected = math.sqrt(planner.max_lateral_acceleration_mps2 * radius_m)

    assert speed == pytest.approx(expected, rel=0.03)


def test_radius_speed_floor_limits_only_physical_curve_cap() -> None:
    """Deployment calibration may floor a conservative radius-derived cap."""

    planner = BasicPlanner(
        cruise_speed_mps=22.22,
        minimum_speed_mps=1.5,
        smoothing_window=1,
        radius_speed_floor_mps=15.0,
    )
    waypoints = make_circular_arc(40.0, 0.0, 0.5, 13)

    speed = planner._speed_from_path_curvature(waypoints)

    assert speed == pytest.approx(15.0, rel=0.03)


def test_radius_speed_floor_must_not_exceed_cruise_speed() -> None:
    """A deployment radius floor cannot override the configured cruise cap."""

    with pytest.raises(ValueError, match="radius_speed_floor_mps"):
        BasicPlanner(
            cruise_speed_mps=10.0,
            radius_speed_floor_mps=15.0,
        )


def test_traffic_condition_confidence_is_an_upstream_interface_contract() -> None:
    """Planner acts on supplied conditions; confidence filtering is upstream."""

    planner = BasicPlanner(cruise_speed_mps=10.0)
    condition = TrafficCondition(
        condition_type="stop_sign",
        state="active",
        confidence=0.01,
        distance_m=4.0,
    )

    path = planner.plan(
        make_vehicle_state(),
        make_perception_with_traffic_conditions(condition),
    )

    # A condition present in PerceptionResult is, by contract, already accepted
    # by perception. The planner must not silently apply another confidence gate.
    assert path.target_speed_mps == 0.0
    assert planner._stop_sign_stop_active


def test_stale_perception_fails_closed_to_a_stop() -> None:
    """A reused result older than the consumer limit must stop the vehicle."""
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        fallback_speed_mps=0.0,
        max_perception_age_s=0.30,
    )
    perception = make_perception_with_distance(None, timestamp=1.0)

    fresh_state = make_vehicle_state()
    fresh_path = planner.plan(fresh_state, perception)

    assert fresh_path.target_speed_mps == pytest.approx(10.0)
    assert fresh_path.emergency_stop is False

    stale_state = VehicleState(
        speed_mps=4.0,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=1.31,
    )
    stale_path = planner.plan(stale_state, perception)

    assert planner.last_perception_age_s == pytest.approx(0.31)
    assert stale_path.target_speed_mps == 0.0
    assert stale_path.emergency_stop is True


def test_stale_perception_is_ignored_after_freshness_recovers() -> None:
    """The stop is driven by observation age, not by a latched failure."""
    planner = BasicPlanner(cruise_speed_mps=10.0, max_perception_age_s=0.30)
    perception = make_perception_with_distance(None, timestamp=1.0)

    stale = planner.plan(
        VehicleState(
            speed_mps=4.0,
            position=(0.0, 0.0),
            heading_rad=0.0,
            yaw_rate_rad_s=0.0,
            timestamp=1.5,
        ),
        perception,
    )
    recovered = planner.plan(make_vehicle_state(), perception)

    assert stale.target_speed_mps == 0.0
    assert recovered.target_speed_mps > 0.0
    assert recovered.emergency_stop is False


def test_negative_perception_age_is_treated_as_inconsistent() -> None:
    """A perception timestamp ahead of the vehicle clock cannot be trusted."""
    planner = BasicPlanner(cruise_speed_mps=10.0, max_perception_age_s=0.30)
    perception = make_perception_with_distance(None, timestamp=2.0)

    path = planner.plan(make_vehicle_state(), perception)

    assert path.target_speed_mps == 0.0
    assert path.emergency_stop is True


def test_perception_age_limit_is_opt_in() -> None:
    """Callers that do not opt in keep the pre-existing behaviour."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    perception = make_perception_with_distance(None, timestamp=0.0)

    path = planner.plan(make_vehicle_state(), perception)

    assert planner.max_perception_age_s is None
    assert path.target_speed_mps == pytest.approx(10.0)
    assert path.emergency_stop is False


def test_reused_frames_cannot_accumulate_stop_sign_confirmation() -> None:
    """Gated reuse must not confirm a STOP sign by repeating one observation."""
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_sign_confirmation_s=0.35,
        stop_sign_slow_distance_m=45.0,
    )
    perception = PerceptionResult(
        timestamp=1.0,
        lane_result=make_straight_lane(),
        detections=(),
        traffic_conditions=(
            TrafficCondition(
                condition_type="stop_sign",
                state="active",
                confidence=0.9,
                distance_m=20.0,
                observed_at=1.0,
                is_fresh=True,
            ),
        ),
    )

    for step in range(40):
        planner.plan(
            VehicleState(
                speed_mps=4.0,
                position=(0.0, 0.0),
                heading_rad=0.0,
                yaw_rate_rad_s=0.0,
                timestamp=1.0 + 0.01 * step,
            ),
            perception,
        )

    assert planner._tracked_stop_sign_distance_m is None
    assert planner._stop_sign_stop_active is False


def test_fresh_frames_still_confirm_a_stop_sign() -> None:
    """Genuinely new observations must keep the original confirmation timing."""
    planner = BasicPlanner(
        cruise_speed_mps=10.0,
        stop_sign_confirmation_s=0.35,
        stop_sign_slow_distance_m=45.0,
    )

    def observation(timestamp: float) -> PerceptionResult:
        return PerceptionResult(
            timestamp=timestamp,
            lane_result=make_straight_lane(),
            traffic_conditions=(
                TrafficCondition(
                    condition_type="stop_sign",
                    state="active",
                    confidence=0.9,
                    distance_m=20.0,
                    observed_at=timestamp,
                ),
            ),
        )

    for timestamp in (1.0, 1.2, 1.4):
        planner.plan(
            VehicleState(
                speed_mps=4.0,
                position=(0.0, 0.0),
                heading_rad=0.0,
                yaw_rate_rad_s=0.0,
                timestamp=timestamp,
            ),
            observation(timestamp),
        )

    assert planner._tracked_stop_sign_distance_m == pytest.approx(20.0)
