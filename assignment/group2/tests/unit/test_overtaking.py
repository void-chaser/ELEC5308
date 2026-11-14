
"""Tests for the overtaking decision layer (no simulator required)."""

import math
from dataclasses import replace

import pytest

from group2_autonomy.planning.overtaking import (
    OvertakingConfig,
    OvertakingInput,
    OvertakingPhase,
    OvertakingPlanner,
)


def sample(**kwargs):
    data = OvertakingInput(
        time_s=1.0,
        ego_speed_mps=8.0,
        lead_distance_m=12.0,
        lead_speed_mps=4.0,
        lead_id="car-1",
        perception_valid=True,
    )
    return replace(data, **kwargs)


def test_no_lead_does_not_trigger():
    planner = OvertakingPlanner()
    assert planner.update(sample(lead_id=None)).phase == OvertakingPhase.FOLLOWING


def test_trigger_requires_persistent_same_lead():
    planner = OvertakingPlanner()

    assert planner.update(sample()).reason == "confirming_lead"
    assert planner.update(sample(time_s=2.0, lead_id="car-2")).reason == "confirming_lead"

    decision = planner.update(sample(time_s=4.0, lead_id="car-2"))
    assert decision.phase == OvertakingPhase.WAITING
    assert decision.action == "HOLD"


def test_no_route_authorization_never_requests_change():
    planner = OvertakingPlanner()

    planner.update(sample())
    decision = planner.update(sample(time_s=4.0))

    assert decision.reason == "outbound_route_not_authorized"


def test_missing_lane_observation_fails_closed():
    planner = OvertakingPlanner()

    planner.update(sample())
    decision = planner.update(
        sample(time_s=4.0, outbound_route_authorized=True)
    )

    assert decision.reason == "outbound_gap_not_safe"


def test_lost_lead_cancels_pending_attempt():
    planner = OvertakingPlanner()

    planner.update(sample())
    planner.update(sample(time_s=4.0))

    decision = planner.update(sample(time_s=4.1, perception_valid=False))

    assert decision.phase == OvertakingPhase.FOLLOWING


def test_time_reversal_fails_closed():
    planner = OvertakingPlanner()

    planner.update(sample(time_s=3.0))

    assert planner.update(sample(time_s=2.0)).action == "HOLD"


def test_reacquiring_same_lead_after_loss_restarts_timer():
    planner = OvertakingPlanner()

    # Detect the lead vehicle and enter WAITING.
    planner.update(sample(time_s=1.0))

    decision = planner.update(sample(time_s=4.0))
    assert decision.phase == OvertakingPhase.WAITING

    # Temporarily lose the lead vehicle.
    decision = planner.update(
        sample(time_s=4.1, perception_valid=False)
    )
    assert decision.phase == OvertakingPhase.FOLLOWING

    # Reacquire the same lead vehicle.
    decision = planner.update(sample(time_s=4.2))

    # The trigger timer must restart without raising TypeError.
    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.action == "KEEP_LANE"
    assert decision.reason == "confirming_lead"

    # The lead must satisfy the trigger duration again.
    decision = planner.update(sample(time_s=6.3))
    assert decision.phase == OvertakingPhase.WAITING


def test_waiting_cancels_when_lead_no_longer_qualifies():
    planner = OvertakingPlanner()

    # Enter WAITING with a slower lead vehicle.
    planner.update(sample(time_s=1.0))

    decision = planner.update(sample(time_s=4.0))
    assert decision.phase == OvertakingPhase.WAITING

    # The same lead accelerates and moves farther away.
    decision = planner.update(
        sample(
            time_s=4.1,
            lead_speed_mps=12.0,
            lead_distance_m=40.0,
            outbound_route_authorized=True,
        )
    )

    # Cancel overtaking even when route authorization is available.
    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.action == "KEEP_LANE"
    assert decision.reason == "trigger_no_longer_valid"

    # The trigger must restart if the lead becomes slower again.
    decision = planner.update(sample(time_s=4.2))
    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.reason == "confirming_lead"


@pytest.mark.parametrize(
    ("config", "changed_values"),
    [
        (
            OvertakingConfig(trigger_distance_m=15.0),
            {"lead_distance_m": 18.0},
        ),
        (
            OvertakingConfig(min_speed_difference_mps=3.0),
            {"lead_speed_mps": 5.5},
        ),
    ],
)
def test_waiting_respects_configured_trigger_thresholds(config, changed_values):
    planner = OvertakingPlanner(config=config)

    # Enter WAITING using the initial valid lead observation.
    planner.update(sample(time_s=1.0))

    decision = planner.update(sample(time_s=4.0))
    assert decision.phase == OvertakingPhase.WAITING

    # The lead no longer satisfies the configured threshold.
    decision = planner.update(
        sample(
            time_s=4.1,
            outbound_route_authorized=True,
            **changed_values,
        )
    )

    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.action == "KEEP_LANE"
    assert decision.reason == "trigger_no_longer_valid"

    # The confirmation timer must restart after cancellation.
    decision = planner.update(sample(time_s=4.2))

    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.reason == "confirming_lead"


@pytest.mark.parametrize(
    ("config", "changed_values"),
    [
        (
            OvertakingConfig(trigger_distance_m=30.0),
            {"lead_distance_m": 25.0},
        ),
        (
            OvertakingConfig(min_speed_difference_mps=1.0),
            {"lead_speed_mps": 6.5},
        ),
    ],
)
def test_waiting_accepts_permissive_configurations(config, changed_values):
    planner = OvertakingPlanner(config=config)

    # Enter WAITING with a valid lead.
    planner.update(sample(time_s=1.0))

    decision = planner.update(sample(time_s=4.0))
    assert decision.phase == OvertakingPhase.WAITING

    # The updated lead observation still satisfies the custom configuration.
    decision = planner.update(
        sample(
            time_s=4.1,
            outbound_route_authorized=False,
            **changed_values,
        )
    )

    # WAITING should continue instead of cancelling the attempt.
    assert decision.phase == OvertakingPhase.WAITING
    assert decision.action == "HOLD"
    assert decision.reason == "outbound_route_not_authorized"


@pytest.mark.parametrize(
    ("field", "invalid_value"),
    [
        ("lead_distance_m", math.nan),
        ("lead_distance_m", math.inf),
        ("lead_distance_m", -math.inf),
        ("lead_distance_m", -1.0),
        ("lead_speed_mps", math.nan),
        ("lead_speed_mps", math.inf),
        ("lead_speed_mps", -math.inf),
        ("lead_speed_mps", -1.0),
    ],
)
def test_waiting_rejects_invalid_lead_values(field, invalid_value):
    planner = OvertakingPlanner()

    # Enter WAITING with valid lead observations.
    planner.update(sample(time_s=1.0))

    decision = planner.update(sample(time_s=4.0))
    assert decision.phase == OvertakingPhase.WAITING

    # Inject an invalid lead distance or speed.
    decision = planner.update(
        sample(
            time_s=4.1,
            outbound_route_authorized=True,
            **{field: invalid_value},
        )
    )

    # Invalid observations must cancel the pending overtaking attempt.
    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.action == "KEEP_LANE"
    assert decision.reason == "trigger_no_longer_valid"

    # A valid observation must restart the confirmation timer.
    decision = planner.update(sample(time_s=4.2))

    assert decision.phase == OvertakingPhase.FOLLOWING
    assert decision.action == "KEEP_LANE"
    assert decision.reason == "confirming_lead"
