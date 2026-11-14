"""Integration contract with the real lane-change safety checker.

These tests do not claim end-to-end Webots or NavigationPlannerBridge wiring.
"""

from dataclasses import replace

from group2_autonomy.planning.lane_change import TargetLaneObservation
from group2_autonomy.planning.overtaking import OvertakingInput, OvertakingPlanner


def observation(time_s):
    return TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=None,
        nearest_rear_gap_m=None,
        lane_geometry_valid=True,
        observation_timestamp_s=time_s,
        from_lane_id="lane-1",
        to_lane_id="lane-2",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=True,
        rear_clear=True,
    )


def input_at(time_s, **changes):
    data = OvertakingInput(
        time_s=time_s,
        ego_speed_mps=8.0,
        lead_distance_m=12.0,
        lead_speed_mps=4.0,
        lead_id="car-1",
        perception_valid=True,
        outbound_route_authorized=True,
        outbound_observation=observation(time_s),
    )
    return replace(data, **changes)


def test_safe_authorized_observation_requests_outbound():
    planner = OvertakingPlanner()
    planner.update(input_at(1.0))
    decision = planner.update(input_at(3.0))
    assert decision.action == "REQUEST_OUTBOUND"


def test_unauthorized_route_is_rejected_even_when_gap_clear():
    planner = OvertakingPlanner()
    planner.update(input_at(1.0))
    decision = planner.update(input_at(3.0, outbound_route_authorized=False))
    assert decision.action == "HOLD"


def test_stale_observation_is_rejected():
    planner = OvertakingPlanner()
    planner.update(input_at(1.0))
    decision = planner.update(input_at(3.0, outbound_observation=observation(1.0)))
    assert decision.reason == "outbound_gap_not_safe"


def test_return_requires_separate_authorization_and_clearance():
    planner = OvertakingPlanner()
    planner.update(input_at(1.0))
    assert planner.update(input_at(3.0)).action == "REQUEST_OUTBOUND"
    planner.update(input_at(3.1, outbound_change_completed=True))
    assert planner.update(input_at(3.2, lead_passed_with_clearance=True)).action == "HOLD"
    # A real return observation must be supplied with valid direction/lane identity.
    reverse = replace(
        observation(3.3),
        from_lane_id="lane-2",
        to_lane_id="lane-1",
        change_side="right",
        lateral_offset_m=-3.5,
    )
    assert (
        planner.update(
            input_at(
                3.3,
                lead_passed_with_clearance=True,
                return_route_authorized=True,
                return_observation=reverse,
            )
        ).action
        == "REQUEST_RETURN"
    )
    assert planner.update(input_at(3.4, return_change_completed=True)).reason == "overtake_complete"
