import pytest

from group2_autonomy.planning.overtaking import OvertakingDecision, OvertakingPhase
from group2_autonomy.planning.overtaking_navigation_request import (
    build_overtaking_navigation_request,
)

OUTBOUND = {"from_waypoint_id": "lane0_start", "to_waypoint_id": "lane1_start"}
RETURN = {"from_waypoint_id": "lane1_end", "to_waypoint_id": "lane0_end"}


def make_request(action, phase, outbound=None, returning=None):
    return build_overtaking_navigation_request(
        OvertakingDecision(phase=phase, action=action, reason="test"),
        outbound_edge=OUTBOUND if outbound is None else outbound,
        return_edge=RETURN if returning is None else returning,
        goal_waypoint_id="goal",
    )


def test_outbound_request():
    result = make_request("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT)
    assert result.action == "overtake_outbound"
    assert (result.from_waypoint_id, result.to_waypoint_id) == ("lane0_start", "lane1_start")


def test_return_request():
    result = make_request("REQUEST_RETURN", OvertakingPhase.RETURNING)
    assert result.action == "overtake_return"
    assert (result.from_waypoint_id, result.to_waypoint_id) == ("lane1_end", "lane0_end")


@pytest.mark.parametrize("action", ["KEEP_LANE", "HOLD"])
def test_non_request_actions_do_not_generate_navigation_requests(action):
    assert make_request(action, OvertakingPhase.WAITING) is None


def test_mismatched_phase_rejected():
    with pytest.raises(ValueError):
        make_request("REQUEST_RETURN", OvertakingPhase.CHANGING_OUT)


def test_invalid_edge_rejected():
    with pytest.raises(ValueError):
        make_request("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT, outbound={"from_waypoint_id": "lane0_start"})


def test_identical_endpoints_rejected():
    with pytest.raises(ValueError):
        make_request("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT, outbound={"from_waypoint_id": "same", "to_waypoint_id": "same"})
