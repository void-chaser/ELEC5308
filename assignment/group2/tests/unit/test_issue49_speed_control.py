"""Speed-control explanation: units, binding reason and the actual values."""

import sys
from pathlib import Path

CONTROLLER_DIR = (Path(__file__).resolve().parents[2]
                  / "examples/webots_demo/controllers/group2_demo")
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import speed_control


def _record(**overrides):
    values = {
        "sources": {"cruise_mps": 25.0, "curvature_mps": 25.0,
                    "obstacles_mps": 25.0, "traffic_mps": 13.888,
                    "active_road_speed_limit_mps": 13.888},
        "boundary": {"planner_target_mps": 13.888, "boundary_cap_mps": 25.0,
                     "reason": "route_end_clear"},
        "stop": {"vision_target_mps": 13.888, "usable_forward_m": 40.0},
        "final_target_mps": 13.888,
        "actual_speed_mps": 13.2,
    }
    values.update(overrides)
    return speed_control.summary(**values)


def test_kmh_and_mps_are_reported_for_the_same_limit() -> None:
    record = _record()
    assert record["confirmed_road_limit_mps"] == 13.888
    assert record["confirmed_road_limit_kmh"] == 50
    assert record["final_target_mps"] == 13.888
    assert record["actual_speed_mps"] == 13.2
    assert record["above_road_limit"] is False


def test_a_speed_limit_can_be_the_binding_reason() -> None:
    record = _record()
    assert record["primary_reason"] == "road_speed_limit"
    assert record["primary_limit_mps"] == 13.888


def test_a_lower_vision_cap_replaces_the_limit_as_the_reason() -> None:
    record = _record(
        stop={"vision_target_mps": 8.0, "usable_forward_m": 22.0},
        final_target_mps=8.0)
    assert record["primary_reason"] == "vision_safety_cap"
    assert record["primary_limit_mps"] == 8.0


def test_a_lower_obstacle_cap_is_reported_before_the_road_limit() -> None:
    record = _record(
        sources={"cruise_mps": 25.0, "curvature_mps": 25.0, "obstacles_mps": 4.0,
                 "traffic_mps": 13.888, "active_road_speed_limit_mps": 13.888},
        final_target_mps=4.0)
    assert record["primary_reason"] == "obstacle"
    assert record["primary_limit_mps"] == 4.0


def test_a_zero_target_reports_the_real_safety_reason() -> None:
    assert _record(
        sources={"red_light_latched": True}, final_target_mps=0.0
    )["primary_reason"] == "red_light_wait"
    assert _record(
        sources={"stop_sign_latched": True}, final_target_mps=0.0
    )["primary_reason"] == "stop_sign"
    holding = _record(sources={}, final_target_mps=0.0)
    assert holding["primary_reason"] == "stopped"


def test_a_pending_raise_is_reported_in_both_units() -> None:
    record = _record(sources={
        "cruise_mps": 25.0, "curvature_mps": 25.0, "obstacles_mps": 25.0,
        "traffic_mps": 13.888, "active_road_speed_limit_mps": 13.888,
        "pending_speed_limit_mps": 22.222, "pending_speed_limit_since_s": 12.5,
    })
    assert record["pending_raise_mps"] == 22.222
    assert record["pending_raise_kmh"] == 80
    assert record["pending_since_s"] == 12.5
    # A pending raise is not a permission: the confirmed limit still binds.
    assert record["primary_reason"] == "road_speed_limit"


def test_a_junction_action_cap_can_be_the_binding_reason() -> None:
    record = _record(
        stop={"vision_target_mps": 5.0, "usable_forward_m": 18.0},
        final_target_mps=5.0, junction_cap_mps=5.0)
    assert record["primary_reason"] == "junction_action"
    assert record["primary_limit_mps"] == 5.0
    assert record["junction_cap_mps"] == 5.0


def test_a_route_end_curve_can_be_the_binding_reason() -> None:
    record = _record(
        boundary={"planner_target_mps": 13.888, "boundary_cap_mps": 6.0,
                  "reason": "route_end_curve"},
        final_target_mps=6.0)
    assert record["primary_reason"] == "route_end"
    assert record["primary_limit_mps"] == 6.0


def test_without_any_limit_the_explanation_is_cruise() -> None:
    record = _record(
        sources={"cruise_mps": 25.0, "curvature_mps": 25.0,
                 "obstacles_mps": 25.0, "traffic_mps": 25.0},
        stop={"vision_target_mps": 25.0, "usable_forward_m": 80.0},
        boundary={"planner_target_mps": 25.0, "boundary_cap_mps": 25.0,
                  "reason": "route_end_clear"},
        final_target_mps=25.0)
    assert record["confirmed_road_limit_mps"] is None
    assert record["confirmed_road_limit_kmh"] is None
    assert record["primary_reason"] == "cruise"


def test_missing_values_do_not_raise() -> None:
    record = speed_control.summary(
        sources=None, boundary=None, stop=None,
        final_target_mps=None, actual_speed_mps=None)
    assert record["final_target_mps"] is None
    assert record["primary_reason"] is None
