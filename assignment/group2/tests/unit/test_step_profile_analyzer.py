"""The step-profile analyser must read both record formats.

Version 1 windows only carry inclusive stage totals; version 2 adds self time.
The analyser is used on evidence that is already on disk, so it has to keep
working for old runs while reporting the exact numbers for new ones.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

from group2_autonomy.perf import StepProfiler

REPO = Path(__file__).resolve().parents[2]
ANALYZER_PATH = REPO / "docs" / "perf-evidence" / "analyze_step_profile.py"


def _load_analyzer():
    """Import the analysis script by path; it is a tool, not a package module."""
    spec = importlib.util.spec_from_file_location("analyze_step_profile", ANALYZER_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def test_version_1_windows_still_merge(tmp_path) -> None:
    """A pre-existing v1 evidence file keeps merging with its inclusive totals."""
    record = {
        "schema": "group2.step_profile.window",
        "format_version": 1,
        "label": "group2_demo",
        "window_index": 0,
        "steps": 2,
        "sim_time_start_s": 3.0,
        "sim_time_end_s": 3.02,
        "wall_total_s": 0.020,
        "step_wall": {"n": 2, "total_ms": 20.0, "p50_ms": 10.0, "p95_ms": 10.0, "max_ms": 10.0},
        "measured_total": {"n": 2, "total_ms": 28.0, "p95_ms": 14.0, "max_ms": 14.0},
        "unattributed": {"n": 2, "total_ms": 0.0, "p95_ms": 0.0, "max_ms": 0.0},
        "stages": {
            "perception.process": {"n": 2, "total_ms": 28.0, "p95_ms": 14.0, "max_ms": 14.0},
            "perception.yolo": {"n": 2, "total_ms": 8.0, "p95_ms": 4.0, "max_ms": 4.0},
        },
    }
    (tmp_path / "profile_group2_demo_steps.jsonl").write_text(
        json.dumps(record) + "\n", encoding="utf-8"
    )

    block = _load_analyzer().build(tmp_path, warmup_s=0.0)["ego_controller"]

    assert block["format_versions"] == [1]
    assert block["steps"] == 2
    assert block["measured_mean_ms"] == 14.0  # the v1 record's own value
    assert block["stages"]["perception.process"]["mean_ms"] == 14.0
    assert block["stages"]["perception.process"]["self_mean_ms"] is None
    assert block["stages"]["perception.yolo"]["self_mean_ms"] is None


def test_version_2_windows_report_top_level_and_self_time(tmp_path) -> None:
    """v2 input reports the non-double-counted total plus per-stage self time."""
    clock = _FakeClock()
    profiler = StepProfiler(
        tmp_path / "profile_group2_demo_steps.jsonl",
        window_steps=1,
        label="group2_demo",
        clock=clock,
    )
    profiler.step_begin()
    with profiler.stage("perception.process"):
        clock.advance(0.002)
        with profiler.stage("perception.yolo"):
            clock.advance(0.004)
        clock.advance(0.004)
    profiler.step_end(sim_time_s=3.01)
    profiler.close()

    block = _load_analyzer().build(tmp_path, warmup_s=0.0)["ego_controller"]

    assert block["format_versions"] == [2]
    assert block["measured_mean_ms"] == 10.0
    assert block["stages"]["perception.process"]["mean_ms"] == 10.0
    assert block["stages"]["perception.process"]["self_mean_ms"] == 6.0
    assert block["stages"]["perception.yolo"]["mean_ms"] == 4.0
    assert block["stages"]["perception.yolo"]["self_mean_ms"] == 4.0
