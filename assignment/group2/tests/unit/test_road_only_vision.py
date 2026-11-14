"""Module-level causal checks for the explicit road-only vision mode.

These tests use the real BasicPlanner and BasicController. They do not drive
Webots. Synthetic perturbations are used only to test causal ownership of the
executed path; they are not evidence of real-model performance.
"""

from __future__ import annotations

import pytest

from group2_autonomy.control.basic_controller import BasicController
from group2_autonomy.core import (
    LaneResult,
    NavigationGoal,
    PerceptionResult,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner


def _centreline(offset: float, count: int = 11, step: float = 2.0):
    return tuple((index * step, offset) for index in range(count))


def _lane(offset: float = 0.0, confidence: float = 0.95, centreline=None):
    points = _centreline(offset) if centreline is None else centreline
    return LaneResult(
        centreline=points,
        confidence=confidence,
        lateral_offset_m=offset,
        heading_error_rad=0.0,
    )


def _perception(timestamp: float, lane) -> PerceptionResult:
    return PerceptionResult(
        timestamp=timestamp,
        lane_result=lane,
        segmentation_result=None,
        detections=(),
    )


def _state(timestamp: float, speed: float = 5.0, x: float = 0.0) -> VehicleState:
    return VehicleState(
        speed_mps=speed,
        position=(x, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def _road_only(**kwargs) -> BasicPlanner:
    options = {"cruise_speed_mps": 8.0, "smoothing_window": 1, "road_only_vision": True}
    options.update(kwargs)
    return BasicPlanner(**options)


def _warm(planner: BasicPlanner, offset: float = 0.0, frames: int = 8) -> None:
    """Feed valid frames until the recovery gate has been passed."""
    for index in range(frames):
        timestamp = 0.1 * index
        planner.plan(_state(timestamp), _perception(timestamp, _lane(offset)))


# ---------------------------------------------------------------------------
# Ownership: the visual centreline controls lateral execution
# ---------------------------------------------------------------------------


def test_visual_offset_changes_steering_and_executed_path():
    controller = BasicController()
    centred = _road_only()
    _warm(centred, 0.0)
    shifted = _road_only()
    _warm(shifted, 0.0)
    steer_centred = controller.compute(_state(0.8), centred.plan(
        _state(0.8), _perception(0.8, _lane(0.0)))).steering
    path_offset = shifted.plan(_state(0.8), _perception(0.8, _lane(1.0)))
    steer_offset = controller.compute(_state(0.8), path_offset).steering
    assert centred.last_path_source == "ego_corridor"
    assert shifted.last_path_source == "ego_corridor"
    assert steer_centred == pytest.approx(0.0, abs=1e-9)
    assert steer_offset > 0.1
    assert path_offset.waypoints[-1][1] == pytest.approx(1.0)


@pytest.mark.parametrize("goal", [
    None,
    NavigationGoal(waypoints=tuple((x, -3.0) for x in (0.0, 5.0, 10.0, 15.0, 20.0))),
    NavigationGoal(waypoints=tuple((x, 3.0) for x in (0.0, 5.0, 10.0, 15.0, 20.0))),
    NavigationGoal(position=(20.0, 3.0)),
])
def test_fixed_visual_centreline_ignores_map_route_in_road_only_mode(goal):
    controller = BasicController()
    reference = _road_only()
    _warm(reference, 0.0)
    expected = controller.compute(_state(0.8), reference.plan(
        _state(0.8), _perception(0.8, _lane(0.5)))).steering
    planner = _road_only()
    _warm(planner, 0.0)
    path = planner.plan(_state(0.8), _perception(0.8, _lane(0.5)), goal)
    steering = controller.compute(_state(0.8), path).steering
    assert planner.last_path_source == "ego_corridor"
    assert steering == pytest.approx(expected)
    assert path.waypoints[-1][1] == pytest.approx(0.5)


def test_legacy_mode_still_lets_navigation_override_the_visual_centreline():
    """Default (non road-only) behaviour is unchanged: a navigation preference wins."""
    controller = BasicController()
    goal = NavigationGoal(waypoints=tuple((x, -3.0) for x in (0.0, 5.0, 10.0, 15.0, 20.0)))
    legacy = BasicPlanner(cruise_speed_mps=8.0, smoothing_window=1,
                          prefer_navigation_route=True)
    path = legacy.plan(_state(0.0), _perception(0.0, _lane(0.0)), goal)
    assert legacy.last_path_source == "navigation_waypoints"
    assert controller.compute(_state(0.0), path).steering < -0.1


# ---------------------------------------------------------------------------
# Vision loss and invalid centrelines brake to a stop, without map fallback
# ---------------------------------------------------------------------------


def _valid_then(planner: BasicPlanner, lane, timestamp: float = 0.6, x: float = 0.5):
    _warm(planner, 0.0)
    return planner.plan(_state(timestamp, x=x), _perception(timestamp, lane))


@pytest.mark.parametrize("lane", [
    None,
    _lane(0.0, confidence=0.05),
    _lane(centreline=((0.0, 0.0), (2.0, float("nan")), (4.0, 0.0), (6.0, 0.0))),
    _lane(centreline=((0.0, 0.0), (2.0, 0.0))),
    _lane(centreline=((0.0, 0.0), (2.0, 0.0), (4.0, 0.0))),
], ids=["absent", "low_confidence", "nan", "too_few_points", "forward_too_short"])
def test_invalid_visual_brakes_without_emergency_and_never_uses_map(lane):
    planner = _road_only()
    goal = NavigationGoal(waypoints=tuple((x, -3.0) for x in (0.0, 5.0, 10.0, 15.0, 20.0)))
    _warm(planner, 0.0)
    path = planner.plan(_state(0.6, x=0.5), _perception(0.6, lane), goal)
    assert planner.last_path_source == "none"
    assert path.emergency_stop is False
    assert all(point[1] != pytest.approx(-3.0) for point in path.waypoints)
    assert path.target_speed_mps <= 8.0


def test_stale_perception_keeps_fail_closed_emergency_stop():
    planner = _road_only(max_perception_age_s=0.3)
    _warm(planner, 0.0)
    path = planner.plan(_state(5.0), _perception(0.0, _lane(0.0)))
    assert path.target_speed_mps == 0.0
    assert path.emergency_stop is True


def test_loss_after_valid_driving_stops_within_the_usable_geometry():
    """Measured with the real planner and controller on an explicit actuator model.

    Assumptions of the model (not measured on the vehicle): full brake gives
    8 m/s^2, throttle gives 2 m/s^2 per unit command, control period 0.1 s.
    The invariant tested is that the vehicle stops before the usable forward
    centreline is exhausted.
    """
    planner = _road_only()
    controller = BasicController()
    speed, x, step, t = 8.0, 0.0, 0.1, 0.0
    loss_x = None
    for _ in range(400):
        lost = t >= 6.0
        if lost and loss_x is None:
            loss_x = x
        state = _state(t, speed=speed, x=x)
        lane = None if lost else _lane(0.0)
        path = planner.plan(state, _perception(t, lane))
        command = controller.compute(state, path)
        if lost:
            assert planner.last_path_source == "none"
            assert path.emergency_stop is False
            assert path.target_speed_mps <= 8.0
            assert all(abs(point[1]) < 1e-9 for point in path.waypoints)
        accel = command.throttle * 2.0 - command.brake * 8.0
        speed = max(speed + accel * step, 0.0)
        x += speed * step
        t += step
        if lost and speed <= 0.0:
            break
    assert loss_x is not None and speed == 0.0
    stop_distance = x - loss_x
    assert stop_distance < 20.0  # usable visual forward length at loss
    assert stop_distance > 0.0


# ---------------------------------------------------------------------------
# Recovery: no single-frame restart while stopped
# ---------------------------------------------------------------------------


def test_recovery_needs_consecutive_frames_and_a_hold_time():
    planner = _road_only()
    assert planner.road_only_recover_frames == 3
    assert planner.road_only_recover_hold_s == pytest.approx(0.5)
    # One valid frame alone does not restart motion. A vehicle that is standing
    # still is held at zero target until recovery; a moving vehicle decelerates.
    path = planner.plan(_state(0.0, speed=0.0), _perception(0.0, _lane(0.0)))
    assert planner.last_path_source == "none"
    assert path.target_speed_mps == 0.0
    assert path.emergency_stop is False
    moving = _road_only()
    moving_path = moving.plan(_state(0.0, speed=5.0), _perception(0.0, _lane(0.0)))
    assert moving.last_path_source == "none"
    assert 0.0 <= moving_path.target_speed_mps < 5.0
    assert not planner._road_only_recovered(0.0, True)
    # The gate opens only after the frame count and the hold time are both met.
    opened_at = None
    for index in range(1, 12):
        timestamp = 0.1 * index
        if planner._road_only_recovered(timestamp, True):
            opened_at = timestamp
            break
    assert opened_at is not None
    assert opened_at >= 0.5 - 1e-9


def test_recovery_resets_after_an_invalid_frame():
    """An invalid frame restarts the count: recovery needs a fresh run of valid frames."""
    planner = _road_only()
    # Valid run from t=0.0 to t=0.5 opens the gate on the frame at 0.5.
    opened = [planner._road_only_recovered(0.1 * index, True) for index in range(6)]
    assert opened[5] is True
    # An invalid frame resets the run.
    assert planner._road_only_recovered(0.6, False) is False
    assert planner._road_only_streak == 0
    # The next valid frames must again build a run of three frames over 0.5 s.
    reopened = [planner._road_only_recovered(0.7 + 0.1 * index, True) for index in range(6)]
    assert reopened.index(True) == 5
    assert all(not flag for flag in reopened[:5])


def test_recovery_gate_handles_a_zero_start_timestamp():
    """A start time of exactly 0.0 must not be treated as unset (falsy value bug)."""
    planner = _road_only()
    opened = [planner._road_only_recovered(0.1 * index, True) for index in range(8)]
    assert opened.index(True) == 5  # 0.5 s hold and three frames first met at t=0.5


# ---------------------------------------------------------------------------
# Speed is bounded by the usable visual length, not by the 80 m map preview
# ---------------------------------------------------------------------------


def test_visual_speed_cap_fits_the_usable_length():
    planner = _road_only()
    for usable in (10.0, 18.0, 20.0, 30.0):
        cap = planner._road_only_visual_speed_cap(usable, 8.0)
        delay = planner.road_only_control_delay_s
        decel = planner.road_only_stop_decel_mps2
        needed = cap * delay + cap * cap / (2.0 * decel) + planner.road_only_stop_margin_m
        assert needed == pytest.approx(usable, rel=1e-6)


def test_road_only_defaults_are_disabled_for_the_legacy_planner():
    legacy = BasicPlanner()
    assert legacy.road_only_vision is False
    assert legacy.last_road_only_stop is None
    assert not hasattr(BasicController(), "road_only_brake_gain")
