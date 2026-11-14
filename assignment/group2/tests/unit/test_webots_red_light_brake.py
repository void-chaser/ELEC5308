"""Pure controller assist regression tests (no Webots installation required)."""

from examples.webots_demo.controllers.group2_demo.red_light_brake import (
    assist_verified_red_stop,
)

from group2_autonomy.core import ControlCommand, PlannedPath, VehicleState


def state(speed):
    return VehicleState(speed_mps=speed, position=(0.0, 0.0),
                        heading_rad=0.0, yaw_rate_rad_s=0.0, timestamp=1.0)


def control():
    return ControlCommand(steering=0.25, throttle=0.0, brake=0.2, timestamp=1.0)


def path():
    return PlannedPath(waypoints=((0.0, 0.0), (15.0, 0.0)),
                       target_speed_mps=3.0, timestamp=1.0)


def caps(distance, *, red=True, verified=True):
    return {"red_light_latched": red, "red_light_map_verified": verified,
            "red_light_remaining_m": distance}


def test_verified_red_near_stop_line_increases_braking():
    command = assist_verified_red_stop(state(9.0), path(), control(),
                                        speed_sources=caps(12.0))
    assert command.brake > 0.2
    assert command.steering == 0.25
    assert command.throttle == 0.0


def test_high_speed_late_red_demands_full_braking():
    command = assist_verified_red_stop(state(14.0), path(), control(),
                                        speed_sources=caps(9.0))
    assert command.brake == 1.0


def test_no_extra_braking_on_green_or_unverified_or_without_distance():
    for case in (caps(8.0, red=False), caps(8.0, verified=False), caps(None)):
        original = control()
        assert assist_verified_red_stop(state(14.0), path(), original,
                                        speed_sources=case) is original


def test_distant_verified_red_avoids_unnecessary_hard_braking():
    original = control()
    result = assist_verified_red_stop(state(5.0), path(), original,
                                      speed_sources=caps(100.0))
    assert result.brake == original.brake


def test_stopped_vehicle_holds_position_at_stop_line():
    result = assist_verified_red_stop(state(0.0), path(), control(),
                                      speed_sources=caps(2.0))
    assert result.brake >= 0.15


def test_emergency_control_is_not_reduced():
    original = ControlCommand(steering=0.0, throttle=0.0, brake=1.0, timestamp=1.0)
    result = assist_verified_red_stop(state(10.0), path(), original,
                                      speed_sources=caps(8.0))
    assert result is original



def test_slow_crawl_regression_distant_red_must_not_cancel_acceleration():
    """Recorded run: actual 1.41m/s, target 9.81m/s, red ~96m away."""
    original = ControlCommand(
        steering=0.1, throttle=0.7, brake=0.0, timestamp=1.0,
    )
    result = assist_verified_red_stop(
        state(1.41), path(), original, speed_sources=caps(96.0),
    )
    assert result is original
    assert result.throttle == 0.7
    assert result.brake == 0.0


def test_red_below_safe_speed_preserves_acceleration_far_from_signal():
    original = ControlCommand(
        steering=0.0, throttle=0.5, brake=0.0, timestamp=1.0,
    )
    result = assist_verified_red_stop(
        state(13.0), path(), original, speed_sources=caps(75.0),
    )
    assert result is original


def test_red_above_safe_speed_adds_brake_and_cancels_throttle():
    original = ControlCommand(
        steering=0.1, throttle=0.3, brake=0.0, timestamp=1.0,
    )
    result = assist_verified_red_stop(
        state(11.0), path(), original, speed_sources=caps(20.0),
    )
    assert result.brake > 0.0
    assert result.throttle == 0.0
    assert result.steering == original.steering
