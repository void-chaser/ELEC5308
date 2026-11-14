"""A2 stateful lane-change tests with synthetic world-frame vehicle states."""

from types import SimpleNamespace

import pytest

from group2_autonomy.core import NavigationGoal, VehicleState
from group2_autonomy.planning import BasicPlanner, TargetLaneObservation


def vehicle(x=0.0, y=0.0, t=1.0, heading=0.0):
    return VehicleState(
        speed_mps=5.0,
        position=(x, y),
        heading_rad=heading,
        yaw_rate_rad_s=0.0,
        timestamp=t,
    )


def perception(t=1.0):
    return SimpleNamespace(
        lane_result=None,
        detections=(),
        hazard_detections=None,
        traffic_conditions=(),
        timestamp=t,
    )


def observation(timestamp=1.0, **changes):
    """Create a target-lane observation in the current ego frame."""
    values = {
        "lateral_offset_m": 3.5,
        "boundary_crossing_allowed": True,
        "nearest_front_gap_m": 30.0,
        "nearest_rear_gap_m": 30.0,
        "lane_geometry_valid": True,
        "observation_timestamp_s": timestamp,
        "from_lane_id": "source",
        "to_lane_id": "target",
        "change_side": "left",
        "front_coverage_valid": True,
        "rear_coverage_valid": True,
        "front_closing_speed_mps": 0.0,
        "rear_closing_speed_mps": 0.0,
    }
    values.update(changes)
    return TargetLaneObservation(**values)


GOAL = NavigationGoal(waypoints=((0.0, 0.0), (30.0, 0.0)))


def test_world_path_stays_fixed_across_frames():
    planner = BasicPlanner()

    first = planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    assert first.waypoints
    assert planner.lane_change_state == "EXECUTING"

    frozen = planner._lane_change_world_path

    assert frozen is not None
    assert frozen[-1] == pytest.approx((25.0, 3.5))

    second = planner.plan(
        vehicle(x=7.0, y=0.3, t=2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=3.2),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen
    assert second.waypoints
    assert second.waypoints[-1] == pytest.approx(
        (18.0, 3.2),
        abs=0.1,
    )


def test_missing_clearance_during_change_requests_stop():
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    frozen = planner._lane_change_world_path

    held = planner.plan(
        vehicle(5.0, 0.2, 2.0),
        perception(2.0),
        GOAL,
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen
    assert held.target_speed_mps == 0.0


def test_unsafe_rear_gap_during_change_requests_stop():
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    held = planner.plan(
        vehicle(5.0, 0.2, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(
            timestamp=2.0,
            lateral_offset_m=3.3,
            nearest_rear_gap_m=2.0,
        ),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert held.target_speed_mps == 0.0


def test_invalid_clearance_during_change_requests_stop():
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    held = planner.plan(
        vehicle(5.0, 0.2, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(
            timestamp=2.0,
            lateral_offset_m=3.3,
            nearest_rear_gap_m=float("nan"),
        ),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert held.target_speed_mps == 0.0


def test_change_completes_and_latched_request_does_not_restart():
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    completed = planner.plan(
        vehicle(25.0, 3.5, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=0.0),
    )

    assert planner.lane_change_state == "IDLE"
    assert planner._lane_change_world_path is None
    assert completed.waypoints

    planner.plan(
        vehicle(26.0, 3.5, 3.0),
        perception(3.0),
        GOAL,
        lane_change_observation=observation(timestamp=3.0, lateral_offset_m=0.0),
    )

    assert planner.lane_change_state == "IDLE"


def test_new_request_requires_release_after_completion():
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    planner.plan(
        vehicle(25.0, 3.5, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(lateral_offset_m=0.0),
    )

    planner.plan(
        vehicle(26.0, 3.5, 3.0),
        perception(3.0),
        GOAL,
    )

    planner.plan(
        vehicle(26.0, 3.5, 4.0),
        perception(4.0),
        GOAL,
        lane_change_observation=observation(timestamp=4.0, lateral_offset_m=-3.5, change_side="right"),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path is not None
    assert planner._lane_change_world_path[-1] == pytest.approx((51.0, 0.0))


# ============================================================
# Regression tests: endpoint overshoot
# ============================================================


def test_lane_change_completes_after_endpoint_overshoot():
    """Overshooting the endpoint must not prevent completion."""
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    completed = planner.plan(
        vehicle(27.0, 3.5, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=0.0),
    )

    assert planner.lane_change_state == "IDLE"
    assert planner._lane_change_world_path is None
    assert completed.waypoints


def test_endpoint_overshoot_with_lateral_error_does_not_complete():
    """Longitudinal overshoot alone is insufficient for completion."""
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    result = planner.plan(
        vehicle(27.0, 0.0, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=3.5),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path is not None
    assert result.target_speed_mps == 0.0


def test_endpoint_overshoot_never_returns_backward_path():
    """An overshot trajectory must not command backward following."""
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    result = planner.plan(
        vehicle(27.0, 0.0, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=3.5),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert result.waypoints

    assert all(point[0] >= -1e-6 for point in result.waypoints)


# ============================================================
# Regression tests: ego-relative lateral offset
# ============================================================


def test_ego_relative_offset_decreases_during_lane_change():
    """Normal ego-relative offset changes must not trigger a stop."""
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    frozen = planner._lane_change_world_path

    result = planner.plan(
        vehicle(12.0, 1.5, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=2.0),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen
    assert result.waypoints
    assert result.target_speed_mps > 0.0


def test_inconsistent_target_lane_offset_requests_stop():
    """A genuinely inconsistent target observation must be rejected."""
    planner = BasicPlanner()

    planner.plan(
        vehicle(),
        perception(),
        GOAL,
        lane_change_observation=observation(),
    )

    frozen = planner._lane_change_world_path

    result = planner.plan(
        vehicle(12.0, 1.5, 2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(timestamp=2.0, lateral_offset_m=-3.5, change_side="right"),
    )

    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen
    assert result.target_speed_mps == 0.0



def test_lane_change_offset_does_not_create_false_one_mps_curvature_brake():
    """Regression: cropped frozen 25m path can join ego with a fake 76 deg bend.

    NavigationBridge still supplies the separate 8 m/s execution cap; the
    BasicPlanner must not invent a 1 m/s corner from the synthetic ego point.
    """
    planner = BasicPlanner(
        cruise_speed_mps=8.0,
        minimum_speed_mps=1.0,
        prefer_navigation_route=True,
    )
    planner.plan(
        vehicle(), perception(), GOAL,
        lane_change_observation=observation(),
    )
    frozen = planner._lane_change_world_path
    assert planner.lane_change_state == "EXECUTING"
    assert frozen is not None

    # A manoeuvre temporarily lags behind the nominal quintic lateral
    # reference; the shortest surviving waypoint is at (10, ~1.1) although
    # the ego remains at y=0. The prepended ego origin makes a false sharp
    # connector even though the frozen world-frame trajectory is smooth.
    result = planner.plan(
        vehicle(x=10.0, y=0.0, t=2.0),
        perception(2.0),
        GOAL,
        lane_change_observation=observation(
            timestamp=2.0, lateral_offset_m=3.5,
        ),
    )
    assert planner.lane_change_state == "EXECUTING"
    assert planner._lane_change_world_path == frozen
    # The output path still has its original ego-attachment geometry for
    # the steering controller. Only the curvature reference has changed.
    assert result.waypoints[0] == pytest.approx((0.0, 0.0))
    assert planner._speed_from_path_curvature(result.waypoints) == pytest.approx(1.0)
    assert planner.last_speed_limit_sources["curvature_reference"] == "frozen_lane_change_world"
    assert planner.last_speed_limit_sources["curvature_mps"] > 5.0
    assert result.target_speed_mps > 5.0
    assert result.emergency_stop is False


def test_normal_navigation_still_respects_real_tight_curvature():
    planner = BasicPlanner(
        cruise_speed_mps=8.0,
        minimum_speed_mps=1.0,
        prefer_navigation_route=True,
    )
    sharp = NavigationGoal(
        waypoints=((0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (5.0, 10.0))
    )
    result = planner.plan(vehicle(), perception(), sharp)
    assert planner.last_speed_limit_sources["curvature_reference"] == "current_path"
    assert planner.last_speed_limit_sources["curvature_mps"] < 8.0
    assert result.target_speed_mps < 8.0


def test_true_lane_change_safety_hold_is_not_bypassed_by_curvature_fix():
    planner = BasicPlanner(cruise_speed_mps=8.0, prefer_navigation_route=True)
    planner.plan(
        vehicle(), perception(), GOAL,
        lane_change_observation=observation(),
    )
    held = planner.plan(
        vehicle(x=10.0, y=0.0, t=2.0),
        perception(2.0), GOAL,
        lane_change_observation=None,
    )
    assert planner.lane_change_state == "EXECUTING"
    assert held.target_speed_mps == 0.0
    assert held.emergency_stop



def test_lane_change_completion_handoff_uses_target_lane_not_fallback_speed():
    """A2 Webots bridge reports completion to Advisor only on the NEXT tick.

    During that one tick it calls BasicPlanner with goal=None; previously that
    dropped the target to fallback speed (2 m/s), producing a hard brake.
    """
    planner = BasicPlanner(
        cruise_speed_mps=8.0, fallback_speed_mps=2.0,
        minimum_speed_mps=1.0, prefer_navigation_route=True,
    )
    planner.plan(vehicle(), perception(), GOAL,
                 lane_change_observation=observation())
    frozen = planner._lane_change_world_path
    assert frozen is not None
    done = planner.plan(
        vehicle(x=26.0, y=3.5, t=2.0), perception(2.0),
        goal=None,
        lane_change_observation=observation(
            timestamp=2.0, lateral_offset_m=0.0,
        ),
    )
    assert planner.lane_change_state == "IDLE"
    assert planner._lane_change_world_path is None
    assert done.waypoints[0] == pytest.approx((0.0, 0.0))
    assert done.waypoints[-1][0] > 20.0
    assert abs(done.waypoints[-1][1]) < 0.1
    assert done.target_speed_mps == pytest.approx(8.0)
    assert not done.emergency_stop
    assert planner.last_speed_limit_sources["lane_change_completion_handoff"] is True
    assert planner.last_speed_limit_sources["curvature_reference"] == "lane_change_completion_world"
    # Once navigation catches up, its own goal replaces the one-tick bridge.
    next_path = planner.plan(
        vehicle(x=26.1, y=3.5, t=2.01), perception(2.01),
        NavigationGoal(waypoints=((0.0, 0.0), (40.0, 0.0))),
    )
    assert next_path.target_speed_mps == pytest.approx(8.0)
    assert planner.last_speed_limit_sources["lane_change_completion_handoff"] is False


def test_completion_handoff_does_not_clear_red_light_stop():
    from group2_autonomy.core import PerceptionResult, TrafficCondition
    planner = BasicPlanner(cruise_speed_mps=8.0, fallback_speed_mps=2.0,
                           prefer_navigation_route=True)
    planner.plan(vehicle(), perception(), GOAL,
                 lane_change_observation=observation())
    red = PerceptionResult(timestamp=2.0, traffic_conditions=(
        TrafficCondition("traffic_light", "red", 0.9, distance_m=1.0),
    ))
    done = planner.plan(
        vehicle(x=26.0, y=3.5, t=2.0), red,
        lane_change_observation=observation(
            timestamp=2.0, lateral_offset_m=0.0,
        ),
    )
    assert done.target_speed_mps == pytest.approx(0.0)
    assert planner.last_speed_limit_sources["red_light_latched"] is True


def test_completion_handoff_never_runs_on_active_unsafe_hold():
    planner = BasicPlanner(cruise_speed_mps=8.0, prefer_navigation_route=True)
    planner.plan(vehicle(), perception(), GOAL,
                 lane_change_observation=observation())
    held = planner.plan(vehicle(x=11.0, y=0.0, t=2.0), perception(2.0),
                        goal=None, lane_change_observation=None)
    assert held.target_speed_mps == 0.0 and held.emergency_stop
    assert planner.lane_change_state == "EXECUTING"
    assert planner.last_speed_limit_sources["lane_change_completion_handoff"] is False
