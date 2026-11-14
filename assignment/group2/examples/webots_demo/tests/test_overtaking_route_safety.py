"""Regression tests for overtaking stage and test-route safety."""
import pytest
from examples.webots_demo.controllers.group2_demo.navigation_advisor import NavigationAdvisor
from examples.webots_demo.controllers.group2_demo.overtaking_navigation_integration import (
    OvertakingNavigationHandoff,
    validate_overtaking_handoff,
)


def graph():
    return {"lane_change_map": {"valid": True}, "edges": [{
        "from": "A", "to": "B", "type": "change_left",
        "from_lane_id": "L0", "to_lane_id": "L1", "crossing_side": "left",
    }]}


def route():
    return {"goal_id": "C", "destination_id": "GOAL:C",
            "edges": [dict(graph()["edges"][0])]}


@pytest.mark.parametrize("mode", ["issue22_test_required_edge", "test_route"])
def test_diagnostic_routes_cannot_execute(mode):
    r = route()
    r["request_mode"] = mode
    with pytest.raises(ValueError, match="test-only"):
        validate_overtaking_handoff(OvertakingNavigationHandoff("outbound", r), graph=graph())


def test_warning_route_cannot_execute():
    r = route()
    r["warning"] = "test-only"
    with pytest.raises(ValueError, match="test-only"):
        validate_overtaking_handoff(OvertakingNavigationHandoff("outbound", r), graph=graph())


def test_stage_completion_rejects_wrong_epoch():
    advisor = NavigationAdvisor.__new__(NavigationAdvisor)
    advisor._overtaking_stage = "OUTBOUND_ACTIVE"
    advisor.route_epoch = 5
    advisor.route = {"edges": [{"type": "change_left", "route_epoch": 4, "edge_key": "4:0:A->B"}]}
    advisor.completed_edge_keys = {"4:0:A->B"}
    with pytest.raises(ValueError, match="not been completed"):
        advisor.acknowledge_overtaking_stage_completed(stage="outbound")
