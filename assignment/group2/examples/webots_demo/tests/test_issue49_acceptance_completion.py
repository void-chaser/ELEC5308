"""Issue #49 acceptance monitor: terminal evidence vs monitor deadlines."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = ROOT / "examples/webots_demo/tools"
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (ROOT / "src", TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import run_vision_navigation_acceptance as runner

CRITERIA = {"stopped_speed_mps": 0.05, "idle_seconds": 2.0}
SPEC = {"request_at_s": 4.0, "max_sim_s": 90.0}
RUN_ID = "acceptance-run-1"


def row(t, state, speed=0.0, *, run_id=RUN_ID, include_state=True):
    record = {"run_id": run_id, "t": t, "speed_mps": speed}
    if include_state:
        record["vision_navigation"] = {"state": state}
    return record


def resolve(rows, *, monitor="process exited", source=True, crash=False,
            run_id=RUN_ID):
    return runner.resolve_run_completion(
        rows, scenario="original_exit", criteria=CRITERIA, spec=SPEC,
        requests_written=[], run_id=run_id, monitor_reason=monitor,
        source_unchanged=source, controller_crash=crash)


def test_parked_state_wins_a_late_monitor_read():
    rows = [row(4.0, "DRIVING", 3.0), row(10.0, "DRIVING", 2.0),
            row(90.0, "PARKED", 0.0)]
    result = resolve(rows, monitor="wall timeout")
    assert result["passed"] is True
    assert result["monitor_reason"] == "parked"
    assert result["completion"]["terminal_reached"] is True
    assert result["completion"]["deadline_resolved_by_terminal"] is True


def test_a_diagnostic_row_without_state_does_not_hide_parked():
    rows = [row(10.0, "PARKED", 0.0), row(10.1, "PARKED", 0.0,
                                          include_state=False)]
    done, reason, t, state = runner.completion_evidence(
        rows, "original_exit", CRITERIA, SPEC, [])
    assert done is True
    assert reason == "parked"
    assert t == 10.0
    assert state == "PARKED"


def test_running_out_of_time_without_terminal_evidence_is_not_a_pass():
    rows = [row(4.0, "DRIVING", 3.0), row(90.0, "DRIVING", 2.0)]
    result = resolve(rows, monitor="wall timeout")
    assert result["passed"] is False
    assert result["monitor_reason"] == "wall timeout"
    assert result["completion"]["terminal_reached"] is False


def test_parked_after_the_declared_simulation_limit_does_not_pass():
    rows = [row(4.0, "DRIVING", 3.0), row(95.0, "PARKED", 0.0)]
    result = resolve(rows)
    assert result["passed"] is False
    assert result["monitor_reason"] == "sim time limit after terminal state"
    assert result["completion"]["terminal_reached"] is False


def test_a_row_from_another_run_cannot_complete_this_run():
    rows = [row(4.0, "DRIVING", 3.0),
            row(10.0, "PARKED", 0.0, run_id="another-run")]
    result = resolve(rows)
    assert result["passed"] is False
    assert result["monitor_reason"] == "run_id mismatch"
    assert result["completion"]["run_id_mismatch_rows"] == 1


def test_controller_crash_never_passes_even_when_parked():
    rows = [row(4.0, "DRIVING", 3.0), row(10.0, "PARKED", 0.0)]
    result = resolve(rows, crash=True)
    assert result["passed"] is False


def test_changed_source_never_passes():
    rows = [row(4.0, "DRIVING", 3.0), row(10.0, "PARKED", 0.0)]
    result = resolve(rows, source=False)
    assert result["passed"] is False


def test_empty_trace_is_not_a_pass():
    result = resolve([])
    assert result["passed"] is False


def test_parking_matrix_does_not_pass_a_terminal_error():
    rows = [row(4.0, "DRIVING", 3.0), row(7.0, "ERROR", 0.0),
            row(9.5, "ERROR", 0.0)]
    result = runner.resolve_run_completion(
        rows, scenario="original_exit", criteria=CRITERIA, spec=SPEC,
        requests_written=[], run_id=RUN_ID, monitor_reason="process exited",
        source_unchanged=True, controller_crash=False)
    assert result["completion"]["terminal_reached"] is True
    assert result["completion"]["success_outcome"] is False
    assert result["passed"] is False


def test_blocked_bay_terminal_failure_is_the_expected_pass():
    rows = [row(4.0, "DRIVING", 3.0), row(7.0, "PARKING_FAILED", 0.0),
            row(9.5, "PARKING_FAILED", 0.0)]
    result = runner.resolve_run_completion(
        rows, scenario="parking_blocked_round2", criteria=CRITERIA, spec=SPEC,
        requests_written=[], run_id=RUN_ID, monitor_reason="process exited",
        source_unchanged=True, controller_crash=False)
    assert result["completion"]["terminal_reached"] is True
    assert result["passed"] is True


def test_stop_scenario_success_requires_the_latched_stop():
    rows = [row(4.0, "STOPPED", 0.0), row(11.0, "STOPPED", 0.0)]
    spec = {"request_at_s": 4.0, "max_sim_s": 90.0,
            "stop_at_s": 6.0, "late_go_at_s": 8.0}
    result = runner.resolve_run_completion(
        rows, scenario="stop", criteria=CRITERIA, spec=spec,
        requests_written=[], run_id=RUN_ID, monitor_reason="process exited",
        source_unchanged=True, controller_crash=False)
    assert result["completion"]["terminal_reached"] is True
    assert result["completion"]["success_outcome"] is True
    assert result["passed"] is True


def test_an_initial_go_is_not_counted_as_a_late_go():
    spec = {"request_at_s": 4.0, "max_sim_s": 90.0,
            "stop_at_s": 24.0, "late_go_at_s": 26.0}
    rows = [row(4.2, "DRIVING", 3.0), row(24.3, "STOPPED", 0.0),
            row(28.0, "STOPPED", 0.0)]
    last = dict(rows[-1])
    last["vision_navigation"] = {
        **(last.get("vision_navigation") or {}),
        "state": "STOPPED",
        "requests": [
            {"action": "navigate", "accepted": True, "at_s": 4.2},
            {"action": "stop", "accepted": True, "at_s": 24.3},
            {"action": "navigate", "accepted": False, "at_s": 26.4},
        ],
    }
    rows[-1] = last
    done, reason = runner.scenario_done(rows, "stop", CRITERIA, spec, [])
    assert done is True
    assert reason == "STOP latched and late GO refused"


def test_an_accepted_late_go_fails_the_stop_scenario():
    spec = {"request_at_s": 4.0, "max_sim_s": 90.0,
            "stop_at_s": 24.0, "late_go_at_s": 26.0}
    rows = [row(4.2, "DRIVING", 3.0), row(24.3, "STOPPED", 0.0),
            row(28.0, "STOPPED", 0.0)]
    last = dict(rows[-1])
    last["vision_navigation"] = {
        **(last.get("vision_navigation") or {}),
        "state": "STOPPED",
        "requests": [
            {"action": "navigate", "accepted": True, "at_s": 4.2},
            {"action": "stop", "accepted": True, "at_s": 24.3},
            {"action": "navigate", "accepted": True, "at_s": 26.4},
        ],
    }
    rows[-1] = last
    done, reason = runner.scenario_done(rows, "stop", CRITERIA, spec, [])
    assert done is False
    assert reason == "a late GO was accepted"


def test_terminal_failure_requires_the_bounded_stop_window():
    rows = [row(4.0, "DRIVING", 3.0), row(8.0, "PARKING_FAILED", 0.4),
            row(9.0, "PARKING_FAILED", 0.4)]
    done, _reason = runner.scenario_done(
        rows, "parking_clear", CRITERIA,
        {"request_at_s": 4.0, "max_sim_s": 90.0}, [])
    assert done is False
    rows.extend(row(9.5 + index * 0.1, "PARKING_FAILED", 0.0)
                for index in range(20))
    done, reason = runner.scenario_done(
        rows, "parking_clear", CRITERIA,
        {"request_at_s": 4.0, "max_sim_s": 90.0}, [])
    assert done is True
    assert "terminal state" in reason
