"""Tests for the basic control module."""

import math

import pytest

from group2_autonomy.control.basic_controller import BasicController
from group2_autonomy.core import PlannedPath, VehicleState


def make_vehicle_state(
    speed_mps: float = 4.0,
    heading_rad: float = 0.0,
) -> VehicleState:
    """Create a simple vehicle state for testing."""

    return VehicleState(
        speed_mps=speed_mps,
        position=(0.0, 0.0),
        heading_rad=heading_rad,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )


def make_path(
    target_speed_mps: float,
    waypoints: tuple[tuple[float, float], ...] = (
        (0.0, 0.0),
        (5.0, 0.0),
        (10.0, 0.0),
        (15.0, 0.0),
        (20.0, 0.0),
        (25.0, 0.0),
        (30.0, 0.0),
    ),
) -> PlannedPath:
    """Create a simple planned path for controller testing."""

    return PlannedPath(
        waypoints=waypoints,
        target_speed_mps=target_speed_mps,
        timestamp=1.0,
    )


def test_controller_accelerates_below_target_speed() -> None:
    """Controller should accelerate when speed is too low."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=3.0),
        path=make_path(target_speed_mps=6.0),
    )

    assert command.throttle > 0.0
    assert command.brake == 0.0


def test_controller_brakes_above_target_speed() -> None:
    """Controller should brake when speed is too high."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=6.0),
        path=make_path(target_speed_mps=2.0),
    )

    assert command.throttle == 0.0
    assert command.brake > 0.0


def test_controller_goes_straight_for_straight_path() -> None:
    """Controller should produce near-zero steering for a straight path."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(),
        path=make_path(target_speed_mps=5.0),
    )

    assert command.steering == pytest.approx(0.0)


def test_controller_steers_left() -> None:
    """Controller should steer left for a waypoint on the left."""

    controller = BasicController()

    path = PlannedPath(
        waypoints=(
            (0.0, 0.0),
            (10.0, 3.0),
            (20.0, 6.0),
        ),
        target_speed_mps=5.0,
        timestamp=1.0,
    )

    command = controller.compute(
        vehicle_state=make_vehicle_state(),
        path=path,
    )

    assert command.steering > 0.0


def test_controller_steers_right() -> None:
    """Controller should steer right for a waypoint on the right."""

    controller = BasicController()

    path = PlannedPath(
        waypoints=(
            (0.0, 0.0),
            (10.0, -3.0),
            (20.0, -6.0),
        ),
        target_speed_mps=5.0,
        timestamp=1.0,
    )

    command = controller.compute(
        vehicle_state=make_vehicle_state(),
        path=path,
    )

    assert command.steering < 0.0


def test_controller_stops_for_zero_target_speed() -> None:
    """Controller should brake when target speed is zero."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=4.0),
        path=make_path(target_speed_mps=0.0),
    )

    assert command.throttle == 0.0
    assert command.brake > 0.0


def test_controller_brakes_for_empty_path() -> None:
    """Controller should fail safely when no path is available."""

    controller = BasicController()

    path = PlannedPath(
        waypoints=(),
        target_speed_mps=5.0,
        timestamp=1.0,
    )

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=0.0),
        path=path,
    )

    assert command.steering == pytest.approx(0.0)
    assert command.throttle == 0.0
    assert command.brake == 1.0


def test_controller_output_is_within_valid_range() -> None:
    """Controller output should respect shared command limits."""

    controller = BasicController(
        steering_gain=10.0,
        speed_gain=10.0,
    )

    path = PlannedPath(
        waypoints=(
            (0.0, 0.0),
            (1.0, 10.0),
        ),
        target_speed_mps=20.0,
        timestamp=1.0,
    )

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=0.0),
        path=path,
    )

    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0


@pytest.mark.parametrize(
    "speed_mps",
    [
        8.33,
        13.89,
        16.67,
        22.22,
    ],
)
def test_required_validation_speeds_produce_finite_commands(
    speed_mps: float,
) -> None:
    """Required Issue #78 speeds should produce finite valid commands."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=speed_mps),
        path=make_path(target_speed_mps=speed_mps),
    )

    assert math.isfinite(command.steering)
    assert math.isfinite(command.throttle)
    assert math.isfinite(command.brake)

    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0


def test_high_speed_uses_farther_physical_lookahead_than_low_speed() -> None:
    """Higher speed should request a farther physical steering lookahead."""

    controller = BasicController(
        lookahead_distance_m=5.0,
        lookahead_speed_gain=0.25,
    )

    low_distance = controller._lookahead_distance_for_speed(2.0)
    high_distance = controller._lookahead_distance_for_speed(22.22)

    assert low_distance == pytest.approx(5.5)
    assert high_distance == pytest.approx(10.555)
    assert high_distance > low_distance


def test_physical_lookahead_is_independent_of_waypoint_spacing() -> None:
    """Equivalent paths should select the same physical lookahead target."""

    controller = BasicController(
        lookahead_distance_m=5.0,
        lookahead_speed_gain=0.25,
    )

    requested_distance = controller._lookahead_distance_for_speed(20.0)

    dense_path = make_path(
        target_speed_mps=20.0,
        waypoints=tuple((float(index), 0.0) for index in range(31)),
    )
    sparse_path = make_path(
        target_speed_mps=20.0,
        waypoints=(
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
            (15.0, 0.0),
            (20.0, 0.0),
            (25.0, 0.0),
            (30.0, 0.0),
        ),
    )

    dense_target = controller._select_lookahead_waypoint(
        dense_path,
        requested_distance,
    )
    sparse_target = controller._select_lookahead_waypoint(
        sparse_path,
        requested_distance,
    )

    assert requested_distance == pytest.approx(10.0)
    assert dense_target == pytest.approx((10.0, 0.0))
    assert sparse_target == pytest.approx((10.0, 0.0))


def test_lookahead_interpolates_to_requested_physical_distance() -> None:
    """Lookahead should interpolate inside a segment instead of using its end."""

    controller = BasicController(
        lookahead_distance_m=6.0,
        lookahead_speed_gain=0.0,
    )
    path = make_path(
        target_speed_mps=5.0,
        waypoints=(
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
        ),
    )

    target = controller._select_lookahead_waypoint(
        path,
        lookahead_distance_m=6.0,
    )

    assert target == pytest.approx((6.0, 0.0))


def test_equivalent_curve_sampling_produces_same_steering() -> None:
    """Steering should not depend materially on waypoint sampling density."""

    controller = BasicController(
        lookahead_distance_m=5.0,
        lookahead_speed_gain=0.25,
        minimum_steering_gain_scale=1.0,
    )

    dense_path = make_path(
        target_speed_mps=20.0,
        waypoints=tuple((float(x), 0.1 * float(x)) for x in range(31)),
    )
    sparse_path = make_path(
        target_speed_mps=20.0,
        waypoints=(
            (0.0, 0.0),
            (5.0, 0.5),
            (10.0, 1.0),
            (15.0, 1.5),
            (20.0, 2.0),
            (25.0, 2.5),
            (30.0, 3.0),
        ),
    )

    dense_command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=20.0),
        path=dense_path,
    )
    sparse_command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=20.0),
        path=sparse_path,
    )

    assert dense_command.steering > 0.0
    assert sparse_command.steering > 0.0
    assert dense_command.steering == pytest.approx(
        sparse_command.steering,
        abs=1e-9,
    )


def test_pure_pursuit_steering_matches_path_geometry() -> None:
    """Steering should be derived from the lookahead point curvature."""

    controller = BasicController(
        lookahead_distance_m=50.0,
        lookahead_speed_gain=0.0,
        minimum_steering_gain_scale=1.0,
        wheelbase_m=3.0,
        max_steering_angle_rad=0.5,
    )
    path = make_path(
        target_speed_mps=0.0,
        waypoints=((0.0, 0.0), (6.0, 1.5)),
    )

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=0.0),
        path=path,
    )

    curvature = 2.0 * 1.5 / (6.0**2 + 1.5**2)
    expected_angle = math.atan(3.0 * curvature)
    assert command.steering == pytest.approx(expected_angle / 0.5)


def test_pure_pursuit_is_left_right_symmetric() -> None:
    """Mirrored centreline geometry should produce mirrored steering."""

    controller = BasicController(
        lookahead_distance_m=50.0,
        lookahead_speed_gain=0.0,
        minimum_steering_gain_scale=1.0,
    )
    left = make_path(
        target_speed_mps=5.0,
        waypoints=((0.0, 0.0), (8.0, 2.0)),
    )
    right = make_path(
        target_speed_mps=5.0,
        waypoints=((0.0, 0.0), (8.0, -2.0)),
    )

    left_command = controller.compute(make_vehicle_state(), left)
    right_command = controller.compute(make_vehicle_state(), right)

    assert left_command.steering > 0.0
    assert right_command.steering < 0.0
    assert left_command.steering == pytest.approx(-right_command.steering)


def test_normal_acceleration_avoids_full_throttle_saturation() -> None:
    """Normal acceleration should not immediately request full throttle."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=8.33),
        path=make_path(target_speed_mps=13.89),
    )

    assert 0.0 < command.throttle < 1.0
    assert command.throttle <= controller.max_longitudinal_command
    assert command.brake == 0.0


def test_normal_braking_avoids_full_brake_saturation() -> None:
    """Non-emergency braking should remain below full brake."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=22.22),
        path=make_path(target_speed_mps=16.67),
    )

    assert command.throttle == 0.0
    assert 0.0 < command.brake < 1.0
    assert command.brake <= controller.max_longitudinal_command


def test_zero_target_allows_strong_braking() -> None:
    """An explicit stop request may use full braking at high speed."""

    controller = BasicController()

    command = controller.compute(
        vehicle_state=make_vehicle_state(speed_mps=22.22),
        path=make_path(target_speed_mps=0.0),
    )

    assert command.throttle == 0.0
    assert command.brake == pytest.approx(1.0)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"steering_gain": 0.0},
        {"steering_gain": float("nan")},
        {"speed_gain": 0.0},
        {"speed_gain": float("inf")},
        {"lookahead_distance_m": 0.0},
        {"lookahead_distance_m": float("nan")},
        {"lookahead_speed_gain": -0.1},
        {"minimum_steering_gain_scale": 0.0},
        {"minimum_steering_gain_scale": 1.1},
        {"steering_gain_speed_scale_mps": 0.0},
        {"wheelbase_m": 0.0},
        {"wheelbase_m": float("nan")},
        {"max_steering_angle_rad": 0.0},
        {"max_steering_angle_rad": float("inf")},
        {"max_longitudinal_command": 0.0},
        {"max_longitudinal_command": 1.1},
    ],
)
def test_invalid_controller_configuration_raises_error(
    kwargs: dict[str, float],
) -> None:
    """Controller should reject invalid configuration."""

    with pytest.raises(ValueError):
        BasicController(**kwargs)



def test_opt_in_tighter_left_turn_preview_and_smooth_exit():
    controller = BasicController(
        left_turn_lookahead_distance_m=3.8,
        left_turn_lookahead_speed_gain=0.08,
        lookahead_change_step_m=0.16,
    )
    path = make_path(
        6.0, waypoints=((0,0), (3,1), (6,4), (8,7), (8,12))
    )
    straight = controller.compute(make_vehicle_state(speed_mps=6.0), path)
    base_distance = controller.last_steering_lookahead_m
    assert base_distance == pytest.approx(5.9)
    controller.set_left_turn_tracking(True)
    controller.compute(make_vehicle_state(speed_mps=6.0), path)
    first_turn = controller.last_steering_lookahead_m
    assert first_turn == pytest.approx(base_distance - 0.16)
    for _ in range(20):
        command = controller.compute(make_vehicle_state(speed_mps=6.0), path)
    assert controller.last_steering_lookahead_m == pytest.approx(4.28)
    assert 0.0 < command.steering <= 1.0
    controller.set_left_turn_tracking(False)
    controller.compute(make_vehicle_state(speed_mps=6.0), path)
    assert controller.last_steering_lookahead_m == pytest.approx(4.44)
    for _ in range(20):
        controller.compute(make_vehicle_state(speed_mps=6.0), path)
    assert controller.last_steering_lookahead_m == pytest.approx(5.9)
    assert straight.steering > 0.0


def test_non_turning_default_controller_is_unchanged():
    controller = BasicController()
    controller.set_left_turn_tracking(True)
    command = controller.compute(make_vehicle_state(speed_mps=6.0),
                                 make_path(6.0))
    assert command.steering == pytest.approx(0.0)
    assert controller.last_steering_lookahead_m == pytest.approx(5.9)


def test_invalid_turn_preview_setting_is_rejected():
    with pytest.raises(ValueError):
        BasicController(left_turn_lookahead_distance_m=8.0)
    with pytest.raises(ValueError):
        BasicController(lookahead_change_step_m=0.0)
    with pytest.raises(TypeError):
        BasicController().set_left_turn_tracking("left")
