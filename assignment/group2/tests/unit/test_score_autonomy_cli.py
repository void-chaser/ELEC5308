"""The CLI must validate each run's safety evidence before summing it."""

import json
import sys

import pytest
from scripts.score_autonomy import main

SAFETY_FIELDS = ("pedestrian_collisions", "serious_collisions", "red_light_violations")


def _score_runs(tmp_path, monkeypatch, runs):
    source = tmp_path / "runs.jsonl"
    source.write_text("".join(json.dumps(run) + "\n" for run in runs), encoding="utf-8")
    output = tmp_path / "scorecard.json"
    monkeypatch.setattr(sys, "argv", [
        "score_autonomy.py", "--runs", str(source), "--output", str(output),
    ])
    main()
    return json.loads(output.read_text(encoding="utf-8"))


@pytest.mark.parametrize("field", SAFETY_FIELDS)
def test_negative_count_cannot_cancel_a_positive_run(tmp_path, monkeypatch, field):
    first = dict.fromkeys(SAFETY_FIELDS, 0)
    second = dict.fromkeys(SAFETY_FIELDS, 0)
    first[field] = -1
    second[field] = 1

    with pytest.raises(ValueError, match=f"Run 1 {field} must be a non-negative integer"):
        _score_runs(tmp_path, monkeypatch, [first, second])
    assert not (tmp_path / "scorecard.json").exists()


@pytest.mark.parametrize("invalid", [1.5, 1.0, True, "1", None, [], {}])
def test_invalid_individual_count_type_is_rejected(tmp_path, monkeypatch, invalid):
    first = dict.fromkeys(SAFETY_FIELDS, 0)
    first["serious_collisions"] = invalid

    with pytest.raises(TypeError, match="Run 1 serious_collisions must be a non-negative integer"):
        _score_runs(tmp_path, monkeypatch, [first])
    assert not (tmp_path / "scorecard.json").exists()


def test_valid_counts_keep_gate_and_missing_evidence_pending(tmp_path, monkeypatch):
    zero = dict.fromkeys(SAFETY_FIELDS, 0)
    assert _score_runs(tmp_path, monkeypatch, [zero])["safety_gate"] == "passed"

    zero["red_light_violations"] = 1
    assert _score_runs(tmp_path, monkeypatch, [zero])["safety_gate"] == "failed"

    del zero["red_light_violations"]
    assert _score_runs(tmp_path, monkeypatch, [zero])["safety_gate"] == "pending"


def test_present_count_is_checked_even_if_other_evidence_is_missing(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="Run 1 pedestrian_collisions"):
        _score_runs(tmp_path, monkeypatch, [{"pedestrian_collisions": -1}])
