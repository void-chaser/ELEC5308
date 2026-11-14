"""A2 synthetic Planning + Control lane-change integration tests.

These tests inspect commands only; they do not simulate vehicle dynamics
or establish real-world lane-change safety.
"""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from group2_autonomy.control import BasicController
from group2_autonomy.core import NavigationGoal, VehicleState
from group2_autonomy.planning import BasicPlanner, LaneChangePlanner, TargetLaneObservation

GOAL = NavigationGoal(waypoints=((0.0, 0.0), (30.0, 0.0)))


def state(x=0.0, y=0.0, speed=5.0, timestamp=1.0):
    return VehicleState(
        speed_mps=speed,
        position=(x, y),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def perception(timestamp=1.0):
    return SimpleNamespace(
        lane_result=None,
        detections=(),
        hazard_detections=None,
        traffic_conditions=(),
        timestamp=timestamp,
    )


def observation(offset=3.5, rear=30.0, front=30.0, timestamp=1.0):
    return TargetLaneObservation(
        lateral_offset_m=offset,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=front,
        nearest_rear_gap_m=rear,
        lane_geometry_valid=True,
        observation_timestamp_s=timestamp,
        from_lane_id="source",
        to_lane_id="target",
        change_side="left" if offset >= 0 else "right",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=False,
        rear_clear=False,
        front_closing_speed_mps=0.0 if front is not None else None,
        rear_closing_speed_mps=0.0 if rear is not None else None,
    )


def source_observation():
    """An observation whose source lane is clear and freshly measured."""
    return replace(
        observation(),
        source_front_gap_m=30.0,
        source_rear_gap_m=30.0,
        source_front_coverage_valid=True,
        source_rear_coverage_valid=True,
        source_front_closing_speed_mps=0.0,
        source_rear_closing_speed_mps=0.0,
    )


@pytest.mark.parametrize("max_age_s", [math.inf, math.nan, -1.0])
def test_return_is_safe_rejects_unusable_age_budget(max_age_s):
    """An unusable age budget must deny the return, never allow everything."""
    planner = LaneChangePlanner()

    assert planner.return_is_safe(
        source_observation(), current_time_s=1.0, max_age_s=max_age_s
    ) is False
    assert planner.denial_reason(
        source_observation(), current_time_s=1.0, max_age_s=max_age_s
    ) == "observation_timestamp_invalid"


def test_return_is_safe_accepts_fresh_source_clearance():
    """The ordinary path is unchanged: fresh source clearance allows return."""
    planner = LaneChangePlanner()

    assert planner.return_is_safe(source_observation(), current_time_s=1.0) is True
    assert planner.denial_reason(source_observation(), current_time_s=1.0) is None
    # Older than the age limit is still stale: not safe.
    assert planner.return_is_safe(source_observation(), current_time_s=1.5) is False


def test_no_lane_change_gives_neutral_steering():
    planned = BasicPlanner().plan(
        state(),
        perception(),
        GOAL,
    )

    command = BasicController().compute(
        state(),
        planned,
    )

    assert command.steering == pytest.approx(
        0.0,
        abs=1e-6,
    )
    assert 0.0 <= command.throttle <= 1.0
    assert command.brake == 0.0


@pytest.mark.parametrize(
    "offset,expected_sign",
    [
        (3.5, 1),
        (-3.5, -1),
    ],
)
def test_lane_change_steers_in_requested_direction(
    offset,
    expected_sign,
):
    vehicle = state()

    planned = BasicPlanner().plan(
        vehicle,
        perception(),
        GOAL,
        lane_change_observation=observation(offset=offset),
    )

    command = BasicController().compute(
        vehicle,
        planned,
    )

    assert command.steering * expected_sign > 0
    assert -1.0 <= command.steering <= 1.0
    assert 0.0 <= command.throttle <= 1.0
    assert 0.0 <= command.brake <= 1.0
    assert command.throttle * command.brake == 0.0


def test_unsafe_request_does_not_initiate_lane_change():
    vehicle = state()
    planner = BasicPlanner()

    planned = planner.plan(
        vehicle,
        perception(),
        GOAL,
        lane_change_observation=observation(rear=2.0, timestamp=2.0),
    )

    command = BasicController().compute(
        vehicle,
        planned,
    )

    assert planner.lane_change_state == "IDLE"
    assert command.steering == pytest.approx(
        0.0,
        abs=1e-6,
    )


def test_missing_rear_clearance_does_not_initiate_lane_change():
    vehicle = state()
    planner = BasicPlanner()

    planned = planner.plan(
        vehicle,
        perception(),
        GOAL,
        lane_change_observation=observation(rear=None),
    )

    assert planner.lane_change_state == "IDLE"
    assert all(abs(y) < 1e-6 for _, y in planned.waypoints)


@pytest.mark.parametrize(("front", "rear", "expected_reason"), [
    (15.0, 30.0, None),
    (14.999, 30.0, "front_gap_below_minimum"),
    (30.0, 15.0, None),
    (30.0, 14.999, "rear_gap_below_minimum"),
])
def test_center_gap_threshold_is_15m_for_both_directions(front, rear, expected_reason):
    observation_value = observation(front=front, rear=rear)
    assert LaneChangePlanner().denial_reason(
        observation_value, current_time_s=1.0
    ) == expected_reason


@pytest.mark.parametrize(("front", "rear", "front_closing", "rear_closing"), [
    (30.0, 30.0, 10.0, 0.0),
    (30.0, 30.0, 0.0, 10.0),
])
def test_exactly_three_second_ttc_does_not_trigger_below_threshold(
        front, rear, front_closing, rear_closing):
    from dataclasses import replace

    observation_value = replace(
        observation(front=front, rear=rear),
        front_closing_speed_mps=front_closing,
        rear_closing_speed_mps=rear_closing,
    )
    assert LaneChangePlanner().denial_reason(
        observation_value, current_time_s=1.0
    ) is None


def test_clearance_loss_during_lane_change_commands_braking():
    planner = BasicPlanner()
    controller = BasicController()

    planner.plan(
        state(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    moving_vehicle = state(
        x=5.0,
        y=0.2,
        speed=5.0,
        timestamp=2.0,
    )

    planned = planner.plan(
        moving_vehicle,
        perception(2.0),
        GOAL,
        lane_change_observation=observation(rear=2.0),
    )

    command = controller.compute(
        moving_vehicle,
        planned,
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planned.target_speed_mps == 0.0
    assert command.throttle == 0.0
    assert command.brake > 0.0


def test_missing_clearance_commands_braking():
    planner = BasicPlanner()
    controller = BasicController()

    planner.plan(
        state(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    moving_vehicle = state(
        x=5.0,
        y=0.2,
        speed=5.0,
        timestamp=2.0,
    )

    planned = planner.plan(
        moving_vehicle,
        perception(2.0),
        GOAL,
        lane_change_observation=None,
    )

    command = controller.compute(
        moving_vehicle,
        planned,
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planned.target_speed_mps == 0.0
    assert command.throttle == 0.0
    assert command.brake > 0.0


def test_geometry_denial_precedes_offset_validity_and_sign():
    """A denied observation reports its geometry cause, not a masked sign/NaN."""
    planner = LaneChangePlanner()

    bad_geometry_nan = replace(observation(), lateral_offset_m=math.nan,
                               lane_geometry_valid=False)
    assert planner.denial_reason(
        bad_geometry_nan, current_time_s=1.0
    ) == "lane_geometry_invalid"

    bad_geometry_sign = replace(observation(offset=-0.2), lane_geometry_valid=False)
    assert planner.denial_reason(
        bad_geometry_sign, current_time_s=1.0
    ) == "lane_geometry_invalid"

    nan_with_valid_geometry = replace(observation(), lateral_offset_m=math.nan)
    assert planner.denial_reason(
        nan_with_valid_geometry, current_time_s=1.0
    ) == "observation_lateral_offset_invalid"
