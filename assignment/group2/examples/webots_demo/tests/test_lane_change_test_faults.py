"""The Webots evidence fault injector is inert unless a test config opts in."""
import json
import sys
from pathlib import Path

CONTROLLERS = Path(__file__).resolve().parents[1] / "controllers" / "group2_demo"
sys.path.insert(0, str(CONTROLLERS))

from lane_change_test_faults import apply_lane_change_test_fault

from group2_autonomy.planning.lane_change import TargetLaneObservation


def _observation():
    return TargetLaneObservation(
        lateral_offset_m=3.5,
        boundary_crossing_allowed=True,
        nearest_front_gap_m=30.0,
        nearest_rear_gap_m=30.0,
        lane_geometry_valid=True,
        observation_timestamp_s=10.0,
        from_lane_id="A:F0",
        to_lane_id="A:F1",
        change_side="left",
        front_coverage_valid=True,
        rear_coverage_valid=True,
        front_clear=False,
        rear_clear=False,
        front_closing_speed_mps=0.0,
        rear_closing_speed_mps=0.0,
        route_epoch=2,
        edge_key="route2:4:a->b",
    )


def test_fault_injector_is_inert_without_explicit_config():
    observation = _observation()
    result, fault = apply_lane_change_test_fault(
        observation, simulation_time_s=10.0, edge_key=observation.edge_key,
        config_path=None,
    )
    assert result is observation
    assert fault is None


def test_fault_injection_windows_target_one_edge_and_restore_after_window():
    config = Path(__file__).resolve().parent / "fixtures" / "lane_change_faults_stale.example.json"
    original = _observation()

    stale, fault = apply_lane_change_test_fault(
        original, simulation_time_s=10.5, edge_key=original.edge_key,
        config_path=str(config),
    )
    wrong_edge_result, wrong_edge_fault = apply_lane_change_test_fault(
        original, simulation_time_s=10.5, edge_key="route2:8:c->d",
        config_path=str(config),
    )
    resumed, resumed_fault = apply_lane_change_test_fault(
        original, simulation_time_s=11.0, edge_key=original.edge_key,
        config_path=str(config),
    )

    assert fault == "stale_observation"
    assert stale.observation_timestamp_s == 9.5
    assert wrong_edge_result is original and wrong_edge_fault is None
    assert resumed is original and resumed_fault is None


def test_malformed_enabled_fault_profile_returns_an_error_for_fail_closed_handling():
    config = Path(__file__).resolve().parent / "fixtures" / "lane_change_faults_malformed.example.json"
    original = _observation()
    result, fault = apply_lane_change_test_fault(
        original, simulation_time_s=10.5, edge_key=original.edge_key,
        config_path=str(config),
    )
    assert result is original
    assert fault == "fault_config_windows_invalid"


def test_state_triggered_fault_begins_on_executing_and_recovers_after_duration(tmp_path):
    config = tmp_path / "execution-loss.json"
    config.write_text(json.dumps({
        "schema_version": 1,
        "test_only": True,
        "enabled": True,
        "windows": [{"fault": "drop_observation",
                     "start_condition": {"type": "planner_state", "equals": "EXECUTING"},
                     "duration_s": 0.5, "edge_key": "*"}],
    }), encoding="utf-8")
    original = _observation()

    before, before_fault = apply_lane_change_test_fault(
        original, simulation_time_s=2.0, edge_key=original.edge_key,
        config_path=str(config), planner_state="IDLE",
    )
    during, during_fault = apply_lane_change_test_fault(
        original, simulation_time_s=3.25, edge_key=original.edge_key,
        config_path=str(config), planner_state="EXECUTING",
    )
    still_during, still_fault = apply_lane_change_test_fault(
        original, simulation_time_s=3.5, edge_key=original.edge_key,
        config_path=str(config), planner_state="IDLE",
    )
    recovered, recovered_fault = apply_lane_change_test_fault(
        original, simulation_time_s=3.75, edge_key=original.edge_key,
        config_path=str(config), planner_state="EXECUTING",
    )

    assert before is original and before_fault is None
    assert during is None and during_fault == "drop_observation"
    assert still_during is None and still_fault == "drop_observation"
    assert recovered is original and recovered_fault is None
