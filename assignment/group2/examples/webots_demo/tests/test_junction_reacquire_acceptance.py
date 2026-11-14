"""Acceptance checks for the reacquire frame/time contract.

These tests use the same pure acceptance module as the run analyzer. They exercise the
decision result, not the source text: insufficient frames, insufficient hold, duplicate
observations, a reset by an invalid observation, missing evidence, a raised threshold, the
scenario verdict, and the expected-stop exemption.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
TOOLS_DIR = WEBOTS / "tools"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
for _path in (TOOLS_DIR, CONTROLLER_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analyze_junction_run as analyzer
import junction_acceptance as acceptance

CONNECTOR = "G_C2:C00073"
EXIT_LANE = "G_V_C_2_3:F0"
SEGMENT = {"connector_id": CONNECTOR, "exit_lane_id": EXIT_LANE}
CONTRACT = {"frames_min": 3, "hold_s": 0.3, "max_age_s": 0.2}


def _row(t, count, age, *, accepted=True, connector=CONNECTOR, exit_lane=EXIT_LANE,
         epoch=1, phase="LANE_REACQUIRE"):
    return {
        "t": t,
        "driving_phase": phase,
        "stability_count": count,
        "perception_age_s": age,
        "reacquire": {"accepted": accepted,
                      "reason": "aligned" if accepted else "vision_off_exit_lane_near"},
        "connector_id": connector,
        "exit_lane_id": exit_lane,
        "route_epoch": epoch,
    }


def _event(now, frames, connector=CONNECTOR, exit_lane=EXIT_LANE):
    return {"event": "handover_to_vision", "now_s": now, "stable_frames": frames,
            "connector_id": connector, "exit_lane_id": exit_lane}


def _valid_rows(start=1.0, step=0.1, count=3, age=0.05):
    return [_row(start + index * step, index + 1, age) for index in range(count)]


def _evaluate(rows, event, contract=None, segment=None):
    return acceptance.evaluate_handover(rows, event, segment or SEGMENT,
                                        contract or CONTRACT, plan_epoch=1)


def test_three_distinct_observations_over_the_hold_pass():
    rows = _valid_rows()
    result = _evaluate(rows, _event(1.35, 3))
    assert result["status"] == "verified"
    assert result["duration_s"] == pytest.approx(0.35, abs=1e-6)
    assert result["distinct_observation_times"] == 3
    assert all(result["checks"].values())


def test_enough_frames_but_short_hold_fails():
    rows = _valid_rows()
    result = _evaluate(rows, _event(1.25, 3))
    assert result["status"] == "failed"
    assert result["checks"]["frames_ok"] is True
    assert result["checks"]["duration_ok"] is False


def test_enough_hold_but_too_few_distinct_observations_fails():
    rows = [_row(1.0, 1, 0.05), _row(1.1, 2, 0.05)]
    result = _evaluate(rows, _event(1.5, 2))
    assert result["status"] == "failed"
    assert result["checks"]["frames_ok"] is False
    assert result["checks"]["duration_ok"] is True


def test_duplicate_observations_cannot_fill_the_frame_count():
    # The counter stayed at 1 because the observation timestamp never changed, but a forged
    # event claims three frames. The count and distinct-time checks must both reject it.
    rows = [_row(1.0 + index * 0.05, 1, index * 0.05) for index in range(6)]
    result = _evaluate(rows, _event(1.25, 3))
    assert result["status"] == "failed"
    assert result["checks"]["count_consistent"] is False
    assert result["checks"]["frames_ok"] is False
    assert result["checks"]["observation_times_ok"] is False


def test_invalid_observation_resets_the_hold_and_shortens_the_final_run():
    rows = [
        _row(1.0, 1, 0.05), _row(1.1, 2, 0.05),
        _row(1.15, 0, 0.05, accepted=False),
        _row(1.2, 1, 0.05), _row(1.3, 2, 0.05), _row(1.4, 3, 0.05),
    ]
    result = _evaluate(rows, _event(1.45, 3))
    assert result["stability_start_t"] == pytest.approx(1.2, abs=1e-9)
    assert result["duration_s"] == pytest.approx(0.25, abs=1e-6)
    assert result["status"] == "failed"
    assert result["checks"]["duration_ok"] is False


def test_raising_the_hold_threshold_makes_the_same_record_fail():
    rows = _valid_rows()
    passing = _evaluate(rows, _event(1.35, 3))
    assert passing["status"] == "verified"
    stricter = dict(CONTRACT, hold_s=0.4)
    failing = _evaluate(rows, _event(1.35, 3), contract=stricter)
    assert failing["status"] == "failed"
    assert failing["checks"]["duration_ok"] is False


def test_missing_observation_age_is_unverified_not_passed():
    rows = _valid_rows()
    for row in rows:
        row["perception_age_s"] = None
    result = _evaluate(rows, _event(1.35, 3))
    assert result["status"] == "unverified"
    assert "frames.perception_age_s" in result["missing_fields"]


def test_missing_handover_time_is_unverified_not_passed():
    event = _event(1.35, 3)
    event["now_s"] = None
    result = _evaluate(_valid_rows(), event)
    assert result["status"] == "unverified"
    assert "handover.now_s" in result["missing_fields"]


def test_connector_and_exit_lane_identity_must_match_the_plan():
    rows = _valid_rows()
    rows[-1]["exit_lane_id"] = "G_V_C_3_4:F0"
    result = _evaluate(rows, _event(1.35, 3))
    assert result["status"] == "failed"
    assert result["checks"]["identity_ok"] is False


def test_v1_criteria_with_only_the_ambiguous_field_are_unverified():
    contract, missing = acceptance.stability_contract(
        {"criteria": {"reacquire_hold_s": 3.0}})
    assert contract is None
    assert acceptance.STABILITY_FRAMES_KEY in missing
    assert acceptance.STABILITY_HOLD_KEY in missing
    assert "legacy_reacquire_hold_s_present_but_ambiguous" in missing
    result = acceptance.evaluate_scenario_handovers(
        _valid_rows(), [_event(1.35, 3)],
        {"scenario": "left", "segments": [SEGMENT], "route_epoch": 1},
        {"criteria": {"reacquire_hold_s": 3.0}},
    )
    assert result["status"] == "unverified"


def test_success_scenario_without_a_handback_fails():
    result = acceptance.evaluate_scenario_handovers(
        _valid_rows(), [],
        {"scenario": "left", "segments": [SEGMENT], "route_epoch": 1},
        {"criteria": {"reacquire_stable_frames_min": 3,
                      "reacquire_stable_hold_s": 0.3,
                      "reacquire_max_observation_age_s": 0.2}},
    )
    assert result["status"] == "failed"
    assert "no visual handback" in result["reason"]


def test_expected_stop_scenario_is_not_applicable_not_a_vacuous_pass():
    result = acceptance.evaluate_scenario_handovers(
        [], [],
        {"scenario": "reacquire_failure", "segments": [SEGMENT], "route_epoch": 1},
        {"criteria": {"reacquire_stable_frames_min": 3,
                      "reacquire_stable_hold_s": 0.3,
                      "reacquire_max_observation_age_s": 0.2}},
    )
    assert result["status"] == "not_applicable"
    assert result["handovers"] == []
    required = analyzer._required_keys("reacquire_failure")
    assert "reacquire_stability_ok" not in required


def test_a_failed_stability_check_fails_the_success_verdict():
    required = analyzer._required_keys("left")
    assert "reacquire_stability_ok" in required
    checks = {key: True for key in required}
    checks["reacquire_stability_ok"] = False
    failed = [key for key in required if not bool(checks.get(key))]
    assert failed == ["reacquire_stability_ok"]


def test_two_handbacks_in_one_run_do_not_share_the_first_hold():
    second_connector = "G_C3:C00102"
    second_exit = "G_H_3_C_D:F0"
    rows = _valid_rows(start=1.0, step=0.1, count=3)
    rows.append(_row(1.3, 0, 0.05, phase="ROAD_LANE_KEEP"))
    rows.append(_row(1.4, 0, 0.05, phase="ROAD_LANE_KEEP"))
    rows += [_row(2.0 + index * 0.1, index + 1, 0.05,
                  connector=second_connector, exit_lane=second_exit)
             for index in range(3)]
    second_segment = {"connector_id": second_connector, "exit_lane_id": second_exit}
    second = _evaluate(rows, _event(2.35, 3, second_connector, second_exit),
                       segment=second_segment)
    assert second["status"] == "verified"
    assert second["stability_start_t"] == pytest.approx(2.0, abs=1e-9)
    assert second["duration_s"] == pytest.approx(0.35, abs=1e-6)
    first = _evaluate(rows[:3], _event(1.35, 3))
    assert first["status"] == "verified"
    assert first["stability_start_t"] == pytest.approx(1.0, abs=1e-9)


def test_policy_counter_does_not_count_a_reused_observation():
    import junction_config
    import junction_plan
    import junction_policy

    graph, source, sha = junction_plan.load_graph()
    spec = junction_config.route_spec("j-straight")
    plan = junction_plan.build_plan(graph, spec, route_epoch=1,
                                    graph_source=source, graph_sha256=sha)
    lanes = set()
    for segment in plan.segments:
        lanes.update((segment.entry_lane_id, segment.exit_lane_id))
    policy = junction_policy.JunctionDrivePolicy(
        plan, {lane: junction_plan.lane_world_points(graph, lane) for lane in sorted(lanes)})
    policy._reset_stability()
    for index in range(10):
        policy._update_stability(1.0 + index * 0.01, True, True, 1.0)
    assert policy.stability_count == 1
    assert policy.stability_started_s == pytest.approx(1.0)
    for index in range(3):
        policy._update_stability(1.1 + index * 0.1, True, True, 1.1 + index * 0.1)
    assert policy.stability_count == 4
