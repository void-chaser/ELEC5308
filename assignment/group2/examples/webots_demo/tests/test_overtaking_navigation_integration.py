"""Regression tests for the in-process overtaking handoff.

These are software-level tests, not Webots closed-loop validation.
"""
import pytest
from examples.webots_demo.controllers.group2_demo.navigation_advisor import NavigationAdvisor
from examples.webots_demo.controllers.group2_demo.overtaking_navigation_integration import (
    OvertakingNavigationHandoff,
    validate_overtaking_handoff,
)


def _graph():
    return {
        "lane_change_map": {"valid": True},
        "edges": [{
            "from": "A", "to": "B", "type": "change_left",
            "from_lane_id": "L0", "to_lane_id": "L1",
            "crossing_side": "left",
        }],
    }


def _route():
    return {
        "destination_id": "ISSUE22_GOAL:C",
        "goal_id": "C",
        "edges": [dict(_graph()["edges"][0])],
        "waypoints": [{}, {}],
    }


def _handoff(stage="outbound"):
    return OvertakingNavigationHandoff(stage, _route())


def _advisor():
    obj = NavigationAdvisor.__new__(NavigationAdvisor)
    obj.graph = _graph()
    obj._pending_overtaking_handoff = None
    obj._overtaking_stage = "READY"
    obj.completed_edge_keys = set()
    obj.route = None
    return obj


def test_valid_outbound_handoff():
    assert validate_overtaking_handoff(_handoff(), graph=_graph())["goal_id"] == "C"


def test_reject_invalid_map():
    graph = _graph()
    graph["lane_change_map"]["valid"] = False
    with pytest.raises(ValueError, match="not validated"):
        validate_overtaking_handoff(_handoff(), graph=graph)


def test_reject_unrecognized_edge():
    route = _route()
    route["edges"][0]["to"] = "UNKNOWN"
    with pytest.raises(ValueError, match="absent from map"):
        validate_overtaking_handoff(
            OvertakingNavigationHandoff("outbound", route), graph=_graph()
        )


def test_reject_two_changes():
    route = _route()
    route["edges"].append(dict(route["edges"][0]))
    with pytest.raises(ValueError, match="exactly one"):
        validate_overtaking_handoff(
            OvertakingNavigationHandoff("outbound", route), graph=_graph()
        )


def test_return_cannot_be_first():
    advisor = _advisor()
    with pytest.raises(ValueError, match="before outbound"):
        advisor.submit_overtaking_handoff(_handoff("return"))


def test_duplicate_pending_handoff_rejected():
    advisor = _advisor()
    advisor.submit_overtaking_handoff(_handoff())
    with pytest.raises(ValueError, match="pending"):
        advisor.submit_overtaking_handoff(_handoff())


def test_return_requires_acknowledged_completion():
    advisor = _advisor()
    advisor._overtaking_stage = "OUTBOUND_ACTIVE"
    advisor.route = {"edges": [{"type": "change_left", "edge_key": "1:edge"}]}
    with pytest.raises(ValueError, match="not been completed"):
        advisor.acknowledge_overtaking_stage_completed(stage="outbound")
    advisor.completed_edge_keys.add("1:edge")
    advisor.acknowledge_overtaking_stage_completed(stage="outbound")
    assert advisor._overtaking_stage == "AWAITING_RETURN"


def test_return_can_be_staged_after_acknowledgement():
    advisor = _advisor()
    advisor._overtaking_stage = "AWAITING_RETURN"
    advisor.submit_overtaking_handoff(_handoff("return"))
    assert advisor._pending_overtaking_handoff.stage == "return"

from types import SimpleNamespace
from unittest.mock import Mock

from examples.webots_demo.controllers.group2_demo import navigation_advisor as advisor_module


def _running_advisor(monkeypatch, *, stage="OUTBOUND_ACTIVE", request=None):
    advisor = _advisor()
    advisor._overtaking_stage = stage
    advisor.route_epoch = 7
    advisor.catalog = {}
    advisor.route_index = 0
    advisor.route = {
        "destination_id": "ISSUE22_GOAL:C",
        "edges": [{"type": "change_left", "edge_key": "7:change", "route_epoch": 7}],
    }
    advisor.status = "NAVIGATING"
    advisor.bridge = Mock()
    advisor._get_request = lambda: request
    advisor._save_route_for_diagnostics = Mock()
    advisor._bind_route_edge_identities = Mock()
    monkeypatch.setattr(advisor_module, "make_instruction", lambda *a, **k: (
        SimpleNamespace(status="NAVIGATING", destination_id="ISSUE22_GOAL:C"), 0
    ))
    return advisor


def test_outbound_feedback_advances_to_waiting_for_return(monkeypatch):
    advisor = _running_advisor(monkeypatch)
    advisor.update(object(), completed_change_edge={
        "route_epoch": 7, "edge_key": "7:change",
    })
    assert advisor._overtaking_stage == "AWAITING_RETURN"


def test_wrong_epoch_feedback_does_not_advance(monkeypatch):
    advisor = _running_advisor(monkeypatch)
    advisor.update(object(), completed_change_edge={
        "route_epoch": 6, "edge_key": "7:change",
    })
    assert advisor._overtaking_stage == "OUTBOUND_ACTIVE"


def test_active_change_defers_stage_completion(monkeypatch):
    advisor = _running_advisor(monkeypatch)
    advisor.update(object(), completed_change_edge={
        "route_epoch": 7, "edge_key": "7:change",
    }, active_change_edge={"route_epoch": 7, "edge_key": "7:change"})
    assert advisor._overtaking_stage == "OUTBOUND_ACTIVE"
    advisor.update(object())
    assert advisor._overtaking_stage == "AWAITING_RETURN"


def test_stop_resets_overtaking_stage(monkeypatch):
    advisor = _running_advisor(monkeypatch, request={"action": "stop"})
    advisor.update(object())
    assert advisor._overtaking_stage == "READY"
    assert advisor.route is None


def test_navigate_resets_overtaking_stage(monkeypatch):
    advisor = _running_advisor(monkeypatch, request={
        "action": "navigate", "destination_id": "TEST_DEST",
    })
    monkeypatch.setattr(advisor_module, "pose_from_state", lambda state: (0, 0, 0))
    monkeypatch.setattr(advisor_module, "create_route", lambda *args: {
        "destination_id": "TEST_DEST", "edges": [],
    })
    advisor.update(object())
    assert advisor._overtaking_stage == "READY"
    assert advisor.route_epoch == 8


def test_guidance_failure_cancels_overtaking(monkeypatch):
    advisor = _running_advisor(monkeypatch)
    def broken(*args, **kwargs):
        raise ValueError("bad route")
    monkeypatch.setattr(advisor_module, "make_instruction", broken)
    advisor.update(object())
    assert advisor._overtaking_stage == "READY"
    assert advisor.route is None
