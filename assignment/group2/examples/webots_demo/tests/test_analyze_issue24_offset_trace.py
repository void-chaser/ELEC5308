"""Tests for the independent issue-#24 trace analyzer and its negative controls."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import analyze_issue24_offset_trace as analyzer

FIXTURE = ROOT / "tests" / "fixtures" / "issue24_offset_trace_normal_F_left.jsonl"


def _rows():
    return analyzer.load_rows(FIXTURE)


def _graph():
    return analyzer.load_graph(analyzer.DEFAULT_GRAPH)


def _authorized_index(rows):
    return next(index for index, row in enumerate(rows) if analyzer._authorized(row))


def test_fixture_passes_every_required_check():
    result = analyzer.analyse(_rows(), _graph())
    statuses = {name: check["status"] for name, check in result["checks"].items()}
    assert statuses == {
        "offset_consistency": "PASS",
        "execution_convergence": "PASS",
        "authorized_freshness": "PASS",
        "authorized_clearance": "PASS",
        "null_semantics": "PASS",
    }
    assert result["overall"] == "PASS"
    assert result["checks"]["execution_convergence"]["start_offset_m"] == 3.5000033348170234
    assert result["heading_error"]["max_abs_deg"] > 0.0


def test_arrival_without_zero_crossing_still_passes():
    rows = _rows()
    # Drop the final execution row, which is the one that crosses zero.
    rows.pop(-2)
    result = analyzer.analyse(rows, _graph())
    convergence = result["checks"]["execution_convergence"]
    assert convergence["status"] == "PASS"
    assert convergence["crossed_zero"] is False
    assert abs(convergence["end_offset_m"]) <= 0.35


def test_negated_offset_fails_consistency_and_convergence():
    rows = _rows()
    for row in rows:
        if row["lateral_offset_m"] is not None:
            row["lateral_offset_m"] = -row["lateral_offset_m"]
    result = analyzer.analyse(rows, _graph())
    assert result["checks"]["offset_consistency"]["status"] == "FAIL"
    assert result["checks"]["execution_convergence"]["status"] == "FAIL"


def test_authorized_row_with_stale_observation_age_fails():
    rows = _rows()
    rows[_authorized_index(rows)]["observation_age_s"] = 0.2
    result = analyzer.analyse(rows, _graph())
    assert result["checks"]["authorized_freshness"]["status"] == "FAIL"
    assert result["checks"]["authorized_freshness"]["failure_count"] >= 1


def test_authorized_row_with_clear_status_and_numeric_gap_fails():
    rows = _rows()
    row = rows[_authorized_index(rows)]
    row["front_ttc_status"] = "clear"
    row["front_gap_m"] = 30.0
    row["front_closing_speed_mps"] = 0.0
    result = analyzer.analyse(rows, _graph())
    assert result["checks"]["authorized_clearance"]["status"] == "FAIL"
    assert result["checks"]["authorized_clearance"]["failure_count"] >= 1


def test_post_projection_denial_may_keep_a_finite_offset():
    rows = _rows()
    denial = rows[-1]
    denial["lateral_offset_m"] = 3.5
    denial["observed_source_road_s_m"] = 10.0
    result = analyzer.analyse(rows, _graph())
    assert result["checks"]["null_semantics"]["status"] == "PASS"
    assert result["checks"]["null_semantics"]["finite_on_post_projection_denial"] >= 1


def test_denial_row_with_zero_offset_fails_null_semantics():
    rows = _rows()
    denial = rows[-1]
    assert denial["observation_constructed"] is False
    assert denial["lateral_offset_m"] is None
    denial["lateral_offset_m"] = 0.0
    result = analyzer.analyse(rows, _graph())
    assert result["checks"]["null_semantics"]["status"] == "FAIL"
    assert result["checks"]["null_semantics"]["failure_count"] == 1


def test_cli_writes_json_and_reports_pass(tmp_path):
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "ego_trace.jsonl").write_bytes(FIXTURE.read_bytes())
    output = tmp_path / "analysis.json"
    exit_code = analyzer.main([str(run_dir), "--output", str(output)])
    assert exit_code == 0
    payload = json.loads(output.read_text(encoding="utf-8"))
    assert payload["overall"] == "PASS"
    assert payload["checks"]["offset_consistency"]["status"] == "PASS"

def _truncated_mid_manoeuvre_rows():
    """Return the fixture cut before arrival, so convergence must fail."""
    rows = _rows()
    executing = [index for index, row in enumerate(rows)
                 if row.get("planner_state") == "EXECUTING"
                 and row.get("lateral_offset_m") is not None]
    return rows[:executing[len(executing) // 2]]


def test_report_mode_exempts_only_convergence():
    rows = _truncated_mid_manoeuvre_rows()
    required = analyzer.analyse(rows, _graph(), convergence_required=True)
    reported = analyzer.analyse(rows, _graph(), convergence_required=False)
    assert required["checks"]["execution_convergence"]["status"] == "FAIL"
    assert reported["checks"]["execution_convergence"]["status"] == "FAIL"
    assert required["overall"] == "FAIL"
    assert reported["overall"] == "PASS"
    assert reported["convergence_required"] is False
    for name in ("offset_consistency", "authorized_freshness",
                 "authorized_clearance", "null_semantics"):
        assert reported["checks"][name]["status"] == "PASS"


def test_report_mode_does_not_exempt_a_failing_freshness_check():
    rows = _truncated_mid_manoeuvre_rows()
    rows[_authorized_index(rows)]["observation_age_s"] = 0.2
    result = analyzer.analyse(rows, _graph(), convergence_required=False)
    assert result["checks"]["authorized_freshness"]["status"] == "FAIL"
    assert result["overall"] == "FAIL"


def test_cli_convergence_mode_report_returns_zero_and_records_the_failed_check(tmp_path):
    rows = _truncated_mid_manoeuvre_rows()
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "ego_trace.jsonl").write_text(
        "".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    output = tmp_path / "analysis.json"
    exit_code = analyzer.main([str(run_dir), "--output", str(output),
                               "--convergence-mode", "report"])
    payload = json.loads(output.read_text(encoding="utf-8"))
    assert exit_code == 0
    assert payload["overall"] == "PASS"
    assert payload["convergence_required"] is False
    assert payload["checks"]["execution_convergence"]["status"] == "FAIL"


def test_cli_rejects_an_unknown_convergence_mode(tmp_path):
    with pytest.raises(SystemExit) as error:
        analyzer.main([str(tmp_path), "--convergence-mode", "skip"])
    assert error.value.code == 2
