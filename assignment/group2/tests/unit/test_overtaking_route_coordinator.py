import pytest

from group2_autonomy.planning.overtaking import OvertakingDecision, OvertakingPhase
from group2_autonomy.planning.overtaking_route_coordinator import OvertakingRouteCoordinator

OUT = {"from_waypoint_id": "a", "to_waypoint_id": "b"}
BACK = {"from_waypoint_id": "c", "to_waypoint_id": "d"}
GRAPH = {"lane_change_map": {"valid": True}}


def decision(action, phase):
    return OvertakingDecision(phase=phase, action=action, reason="test")


def builder(graph, pose, source, target, goal):
    return {"edges": [{"from": source, "to": target, "type": "change_left"}], "goal_id": goal}


def prepare(coordinator, value, route_builder=builder, graph=GRAPH):
    return coordinator.prepare(
        value, graph=graph, start_pose=(0.0, 0.0, 0.0),
        outbound_edge=OUT, return_edge=BACK,
        outbound_goal_waypoint_id="b_goal", return_goal_waypoint_id="d_goal",
        route_builder=route_builder,
    )


def test_outbound_and_return_are_separate():
    c = OvertakingRouteCoordinator()
    out = prepare(c, decision("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT))
    assert out.stage == "outbound" and out.goal_waypoint_id == "b_goal"
    assert c.stage == "OUTBOUND_PROPOSED"
    with pytest.raises(ValueError):
        prepare(c, decision("REQUEST_RETURN", OvertakingPhase.RETURNING))
    c.acknowledge_outbound_completed()
    back = prepare(c, decision("REQUEST_RETURN", OvertakingPhase.RETURNING))
    assert back.stage == "return" and back.goal_waypoint_id == "d_goal"
    assert c.stage == "RETURN_PROPOSED"


def test_hold_and_keep_lane_do_not_build():
    c = OvertakingRouteCoordinator()
    assert prepare(c, decision("HOLD", OvertakingPhase.WAITING)) is None
    assert prepare(c, decision("KEEP_LANE", OvertakingPhase.FOLLOWING)) is None
    assert c.stage == "READY"


def test_return_before_outbound_rejected():
    with pytest.raises(ValueError):
        prepare(OvertakingRouteCoordinator(), decision("REQUEST_RETURN", OvertakingPhase.RETURNING))


def test_repeated_outbound_rejected():
    c = OvertakingRouteCoordinator()
    value = decision("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT)
    prepare(c, value)
    with pytest.raises(ValueError):
        prepare(c, value)


def test_invalid_map_rejected_without_state_change():
    c = OvertakingRouteCoordinator()
    with pytest.raises(ValueError):
        prepare(c, decision("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT), graph={})
    assert c.stage == "READY"


def test_wrong_route_edge_rejected():
    c = OvertakingRouteCoordinator()
    def wrong(*args):
        return {"edges": [{"from": "x", "to": "y", "type": "change_right"}], "goal_id": args[-1]}
    with pytest.raises(ValueError):
        prepare(c, decision("REQUEST_OUTBOUND", OvertakingPhase.CHANGING_OUT), route_builder=wrong)
    assert c.stage == "READY"


def test_wrong_phase_rejected():
    c = OvertakingRouteCoordinator()
    with pytest.raises(ValueError):
        prepare(c, decision("REQUEST_OUTBOUND", OvertakingPhase.WAITING))
    assert c.stage == "READY"


def test_completion_before_proposal_rejected():
    with pytest.raises(ValueError):
        OvertakingRouteCoordinator().acknowledge_outbound_completed()
