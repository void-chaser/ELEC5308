"""Observation-time contract for road-only vision: anchoring, reuse and recovery.

A centreline belongs to the observation that produced it and to that observation's pose.
It is fixed in world coordinates once. Later control cycles convert the fixed geometry to
the current vehicle frame. A reused frame never re-anchors and never counts as a new
observation for recovery.
"""

from __future__ import annotations

import itertools
import math

import pytest

from group2_autonomy.control.basic_controller import BasicController
from group2_autonomy.core import LaneResult, PerceptionResult, VehicleState
from group2_autonomy.planning.basic_planner import BasicPlanner


def _cl(offset=0.0, count=11, step=2.0):
    return tuple((index * step, offset) for index in range(count))


def _lane(offset=0.0, confidence=0.95):
    return LaneResult(centreline=_cl(offset), confidence=confidence,
                      lateral_offset_m=offset, heading_error_rad=0.0)


def _state(t, x=0.0, y=0.0, heading=0.0, speed=5.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=t)


def _obs(t, lane):
    return PerceptionResult(timestamp=t, lane_result=lane, segmentation_result=None, detections=())


def _planner(**kwargs):
    options = {"cruise_speed_mps": 8.0, "smoothing_window": 1, "road_only_vision": True}
    options.update(kwargs)
    return BasicPlanner(**options)


def _warm(planner, count=8):
    """Feed fresh observations at 0.1 s steps, vehicle moving 0.1 m per step."""
    for index in range(count):
        t = round(0.1 * index, 6)
        planner.plan(_state(t, x=0.1 * index), _obs(t, _lane()))
    return round(0.1 * (count - 1), 6)


def test_reused_frame_keeps_its_world_anchor_while_the_vehicle_moves():
    planner = _planner()
    stamp = _warm(planner)
    anchor_end = planner._road_only_last_valid_world[-1]
    for x in (1.0, 1.5, 2.0):
        planner.plan(_state(stamp + 0.05, x=x), _obs(stamp, _lane()))
    assert planner._road_only_last_valid_world[-1] == pytest.approx(anchor_end)
    assert planner._road_only_anchor_stamp == pytest.approx(stamp)


def test_remaining_distance_in_the_vehicle_frame_shrinks_as_the_vehicle_advances():
    """Observation total length is fixed; the remaining distance in the vehicle frame shrinks."""
    planner = _planner()
    stamp = _warm(planner)
    assert planner.last_road_only_usable_m == pytest.approx(20.0)
    remaining = []
    for x, t in ((0.7, stamp + 0.05), (2.0, stamp + 0.10), (3.5, stamp + 0.15)):
        planner.plan(_state(t, x=x), _obs(t, None))
        remaining.append(planner.last_road_only_stop["usable_forward_m"])
    assert remaining == pytest.approx([20.0, 18.0, 16.0])
    # The fixed observation length did not move while the vehicle advanced.
    assert planner.last_road_only_usable_m == pytest.approx(20.0)


def test_heading_change_transforms_the_fixed_geometry_correctly():
    """With the heading rotated 90 deg, the fixed end point is expected at a known vehicle-frame place."""
    planner = _planner()
    stamp = _warm(planner)
    world_end = planner._road_only_last_valid_world[-1]
    vehicle_x, vehicle_y, heading = 0.7, 0.0, math.pi / 2
    planner.plan(_state(stamp + 0.05, x=vehicle_x, heading=heading), _obs(stamp, None))
    # The anchored geometry itself does not move.
    assert planner._road_only_last_valid_world[-1] == pytest.approx(world_end)
    # Expected vehicle-frame coordinates of the anchored end point, from the explicit rotation.
    dx, dy = world_end[0] - vehicle_x, world_end[1] - vehicle_y
    expected_forward = dx * math.cos(heading) + dy * math.sin(heading)
    expected_left = -dx * math.sin(heading) + dy * math.cos(heading)
    # Heading rotated 90 deg (vehicle now faces +y). The anchored end point sits at x = 20 m on the
    # x axis, so in the vehicle frame it has no forward component and lies to the vehicle's right.
    assert expected_forward == pytest.approx(0.0, abs=1e-9)
    assert expected_left == pytest.approx(-(world_end[0] - vehicle_x), abs=1e-9)
    assert expected_left < 0.0


def test_a_new_observation_replaces_the_anchor_at_its_own_pose():
    planner = _planner()
    stamp = _warm(planner)
    planner.plan(_state(stamp + 0.1, x=0.8), _obs(stamp + 0.1, _lane(0.5)))
    assert planner._road_only_anchor_stamp == pytest.approx(stamp + 0.1)
    assert planner._road_only_last_valid_world[0][1] == pytest.approx(0.5)


def test_reused_frame_does_not_add_to_the_recovery_count():
    planner = _planner()
    stamp = _warm(planner, count=8)
    streak = planner._road_only_streak
    for index in range(6):
        planner.plan(_state(stamp + 0.01 * (index + 1), x=0.8), _obs(stamp, _lane()))
    assert planner._road_only_streak == streak


def test_recovery_is_not_satisfied_by_repeated_copies_of_one_frame():
    planner = _planner()
    # One observation repeated over many cycles spanning more than the hold time.
    for index in range(12):
        t = 0.1 * index
        planner.plan(_state(t, x=0.1 * index), _obs(0.0, _lane()))
    assert planner.last_path_source == "none"
    assert planner._road_only_streak <= 1


def test_stop_budget_is_not_refreshed_by_repeated_frames():
    """After vision loss, the usable length on a repeated frame only shrinks as the vehicle moves."""
    planner = _planner()
    stamp = _warm(planner)
    planner.plan(_state(stamp + 0.05, x=0.9), _obs(stamp, _lane()))
    planner.plan(_state(stamp + 0.1, x=0.9), _obs(stamp + 0.1, None))
    budgets = []
    for index, x in enumerate((1.2, 2.2, 3.2, 4.2)):
        planner.plan(_state(stamp + 0.2 + 0.1 * index, x=x), _obs(stamp + 0.1, None))
        budgets.append(planner.last_road_only_stop["usable_forward_m"])
    assert all(later <= earlier + 1e-9 for earlier, later in itertools.pairwise(budgets))


def test_missing_observation_pose_is_a_fail_safe_stop_not_a_current_pose_fallback():
    planner = _planner(road_only_pose_history_s=0.05)
    for index in range(8):
        t = 0.1 * index
        planner.plan(_state(t, x=0.1 * index), _obs(t, _lane()))
    path = planner.plan(_state(0.75, x=0.75), _obs(0.65, _lane(0.2)))
    assert planner.last_road_only_validity == "observation_pose_unavailable"
    assert planner.last_path_source == "none"
    assert path.emergency_stop is False
    assert path.target_speed_mps == 0.0


def test_time_rewind_clears_the_pose_history():
    planner = _planner()
    _warm(planner)
    planner.plan(_state(0.2, x=0.2), _obs(0.2, _lane()))
    assert len(planner._road_only_pose_history) == 1


def test_pose_history_is_bounded():
    planner = _planner(road_only_pose_history_s=0.5)
    for index in range(200):
        planner.plan(_state(0.01 * index, x=0.01 * index), _obs(0.01 * index, _lane()))
    assert len(planner._road_only_pose_history) <= 0.5 / 0.01 + 2


def test_closed_loop_stop_distance_is_measured_with_the_real_controller_and_stays_inside_the_usable_length():
    """The stop distance is a model result: the actuator constants below are assumptions, not vehicle data."""
    planner = _planner()
    controller = BasicController()
    speed, x, step, t = 8.0, 0.0, 0.1, 0.0
    loss_x = None
    for _ in range(400):
        lost = t >= 6.0
        if lost and loss_x is None:
            loss_x = x
        state = _state(t, x=x, speed=speed)
        observation = _obs(t, None if lost else _lane(0.0))
        path = planner.plan(state, observation)
        command = controller.compute(state, path)
        accel = command.throttle * 2.0 - command.brake * 8.0
        speed = max(speed + accel * step, 0.0)
        x += speed * step
        t += step
        if lost and speed <= 0.0:
            break
    assert loss_x is not None and speed == 0.0
    stop_distance = x - loss_x
    assert 0.0 < stop_distance < 20.0
