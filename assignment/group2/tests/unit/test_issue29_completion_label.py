"""Issue #29 round 4 - the completion handshake is labelled "completed".

The fixture is made of real rows of the round-3 no_permission_runtime_deny run
(tests/unit/fixtures/issue29_round4_completion_rows.json). The completion row at
t = 33.67 s used to be final_gate_result = "denied" while carrying the matching
completed_lane_change_identity, so wait_before_boundary (which requires every
denied row to keep the body clear of the boundary) failed on a completed
manoeuvre.

Every test below drives the real labeler or the real analyzer with those rows;
the negative controls prove that a missing or mismatched completion identity
still produces a denial and still fails the assertion.
"""
from __future__ import annotations

import copy
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[2]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
CONTROLLER = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
for _path in (TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analyze_lane_change_trace as analyzer
import group2_demo

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "issue29_round4_completion_rows.json"
COMPLETION_TIME_S = 33.67
HANDSHAKE_REASON = "change_completed_progress_feedback_pending"


def _fixture() -> dict:
    return json.loads(FIXTURE.read_text(encoding="utf-8"))


def _row(fixture: dict, time_s: float) -> dict:
    return next(copy.deepcopy(row) for row in fixture["rows"]
                if row["simulation_time_s"] == time_s)


def _rebuild(row: dict, *, completion_identity) -> dict:
    """Drive the production record builder with the recorded row's own values."""
    gate = {
        "reason": row["final_gate_reason"],
        "route_epoch": row["route_epoch"],
        "edge_key": row["edge_key"],
        "from_waypoint_id": row.get("from_waypoint_id"),
        "to_waypoint_id": row.get("to_waypoint_id"),
        "boundary_permission_key": row.get("boundary_permission_key"),
        "permission_range_m": row.get("permission_range_m"),
        "crossing_range_m": row.get("crossing_range_m"),
        "lane_pair": row.get("lane_pair"),
    }
    lifecycle = {
        "phase": row.get("lane_change_phase"),
        "hold_elapsed_s": row.get("lane_change_hold_elapsed_s"),
        "hold_reason": row.get("lane_change_hold_reason"),
        "recovery_count": row.get("lane_change_recovery_count"),
        "exit_decision": row.get("lane_change_exit_decision"),
        "aborted_identity": row.get("lane_change_aborted_identity"),
        "speed_limit_sources": row.get("speed_limit_sources"),
    }
    return group2_demo._lane_change_trace_record(
        run_id=row.get("run_id"),
        scenario_id=row.get("scenario_id"),
        state=SimpleNamespace(
            timestamp=row["simulation_time_s"],
            position=row["ego_position_xy_m"],
            heading_rad=row["ego_heading_rad"],
            speed_mps=row["ego_speed_mps"],
        ),
        observation_diagnostics=row,
        builder_denial=row.get("builder_denial_reason"),
        gate=gate,
        path=SimpleNamespace(
            emergency_stop=row["emergency_stop"],
            waypoints=row["planned_local_path_m"],
            timestamp=row["planned_path_timestamp_s"],
            target_speed_mps=row["target_speed_mps"],
        ),
        command=SimpleNamespace(steering=row["steering"], throttle=row["throttle"],
                                brake=row["brake"]),
        planner_state=row["planner_state"],
        completion_feedback=row.get("completion_feedback"),
        planner_world_path=row.get("frozen_world_path_m"),
        planner_change_identity=row.get("active_lane_change_identity"),
        planner_lifecycle=lifecycle,
        completion_identity=completion_identity,
        route_epoch_fallback=row["route_epoch"],
    )


def test_real_completion_row_is_relabelled_completed_and_otherwise_unchanged() -> None:
    fixture = _fixture()
    recorded = _row(fixture, COMPLETION_TIME_S)
    assert recorded["final_gate_result"] == "denied"
    assert recorded["final_gate_reason"] == HANDSHAKE_REASON
    assert recorded["completed_lane_change_identity"] == [recorded["route_epoch"],
                                                          recorded["edge_key"]]

    rebuilt = _rebuild(recorded, completion_identity=recorded["completed_lane_change_identity"])

    assert rebuilt["final_gate_result"] == "completed"
    differing = {key for key in recorded
                 if key != "final_gate_result"
                 and json.dumps(rebuilt.get(key), sort_keys=True)
                 != json.dumps(recorded.get(key), sort_keys=True)}
    assert differing == set()
    # The fixture drops the two bulk fields (180-beam scan, visual band samples),
    # and was recorded before #31 added the shadow-only imu_pitch_rad field.
    assert set(rebuilt) - set(recorded) == {"lidar_scan", "visual_band_samples", "imu_pitch_rad"}
    # Shadow field: absent from the recorded row, so it must not invent a value.
    assert rebuilt["imu_pitch_rad"] is None or math.isfinite(rebuilt["imu_pitch_rad"])


def test_missing_completion_identity_keeps_the_row_denied() -> None:
    fixture = _fixture()
    recorded = _row(fixture, COMPLETION_TIME_S)

    for identity in (None, [], [recorded["route_epoch"]],
                     [recorded["route_epoch"], "another:edge"], [True, recorded["edge_key"]],
                     [str(recorded["route_epoch"]), recorded["edge_key"]]):
        rebuilt = _rebuild(recorded, completion_identity=identity)
        assert rebuilt["final_gate_result"] == "denied", identity


def test_completed_label_is_not_given_to_another_gate_reason() -> None:
    fixture = _fixture()
    recorded = _row(fixture, COMPLETION_TIME_S)
    identity = recorded["completed_lane_change_identity"]
    for reason in ("missing_evidence", "planner_did_not_take_over", None):
        row = dict(recorded, final_gate_reason=reason)
        rebuilt = _rebuild(row, completion_identity=identity)
        assert rebuilt["final_gate_result"] == "denied", reason


def _assertion(rows: list[dict], fixture: dict) -> tuple[dict, dict]:
    summary = analyzer._summarize(rows, fixture["graph"])
    report = analyzer._scenario_assertion_report(
        rows, summary, {"assertions": ["wait_before_boundary"]}, fixture["graph"],
        None, Path("actual_route.json"), [],
    )
    status = next(item for item in report if item["assertion"] == "wait_before_boundary")
    return summary, status


def _analysis_rows(fixture: dict, *, completion_result: str,
                   completion_identity) -> list[dict]:
    completion = _row(fixture, COMPLETION_TIME_S)
    completion["final_gate_result"] = completion_result
    completion["completed_lane_change_identity"] = completion_identity
    return [_row(fixture, 5.51), _row(fixture, 5.71), _row(fixture, 25.88), completion]


def test_wait_before_boundary_passes_with_the_real_completion_row() -> None:
    fixture = _fixture()
    rows = _analysis_rows(fixture, completion_result="completed",
                          completion_identity=_row(fixture, COMPLETION_TIME_S)[
                              "completed_lane_change_identity"])
    summary, status = _assertion(rows, fixture)
    assert summary["invariant_violation_count"] == 0
    assert status["status"] == "PASS"
    assert status["denied_sample_count"] == 2


def test_wait_before_boundary_still_fails_when_the_row_stays_denied() -> None:
    fixture = _fixture()
    rows = _analysis_rows(fixture, completion_result="denied",
                          completion_identity=_row(fixture, COMPLETION_TIME_S)[
                              "completed_lane_change_identity"])
    summary, status = _assertion(rows, fixture)
    assert status["status"] == "FAIL"
    # This is the exact round-3 state: the crossing itself is explained by the
    # completion identity (so no invariant is raised), yet the row is still
    # counted as a denial, and a denial with a negative body margin fails.
    assert summary["invariant_violation_count"] == 0
    denied = [row for row in rows if row.get("final_gate_result") == "denied"]
    assert min(row["body_signed_margin_to_boundary_m"] for row in denied) < 0.0


def test_completed_label_with_a_mismatched_identity_is_not_completion_evidence() -> None:
    fixture = _fixture()
    recorded = _row(fixture, COMPLETION_TIME_S)
    epoch, edge = recorded["completed_lane_change_identity"]
    for identity in (None, [epoch, "another:edge"], [epoch + 1, edge]):
        rows = _analysis_rows(fixture, completion_result="completed",
                              completion_identity=identity)
        summary, status = _assertion(rows, fixture)
        assert status["status"] == "FAIL", identity
        assert summary["invariant_violation_count"] == 1, identity
        assert summary["invariant_violations"][0]["acceptance_condition"] == \
            "unauthorized_body_crossing"
        assert summary["invariant_violations"][0]["body_signed_margin_to_boundary_m"] < 0.0


def test_validate_rows_accepts_completed_and_requires_its_identity() -> None:
    fixture = _fixture()
    completion = _row(fixture, COMPLETION_TIME_S)
    for result in group2_demo.GATE_RESULTS:
        row = dict(completion, final_gate_result=result)
        assert analyzer._validate_rows([row]) == [], result
    completion["final_gate_result"] = "completed"

    without_identity = dict(completion, edge_key=None)
    kinds = {item["kind"] for item in analyzer._validate_rows([without_identity])}
    assert "missing_gate_identity_field" in kinds


def test_completion_is_neither_an_authorization_nor_a_denial() -> None:
    fixture = _fixture()
    completion = _row(fixture, COMPLETION_TIME_S)
    completion["final_gate_result"] = "completed"
    summary = analyzer._summarize([completion], fixture["graph"])
    identity = summary["edge_identities"][0] if summary["edge_identities"] else None
    assert identity is not None
    assert identity["first_authorized_time_s"] is None
    assert identity["hold_count"] == 0
    assert identity["completion_feedback_count"] == 0
