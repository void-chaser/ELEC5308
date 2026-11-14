"""The opt-in step profiler must record only when explicitly enabled."""

from __future__ import annotations

import json

import pytest

from group2_autonomy.perf import (
    DEFAULT_WINDOW_STEPS,
    NULL_PROFILER,
    NullProfiler,
    StepProfiler,
    profiler_from_env,
)


def test_profiler_disabled_writes_no_file(tmp_path, monkeypatch) -> None:
    """Without GROUP2_PROFILE_STEPS the profiler must stay silent."""
    monkeypatch.delenv("GROUP2_PROFILE_STEPS", raising=False)
    monkeypatch.setenv("GROUP2_PROFILE_DIR", str(tmp_path))

    profiler = profiler_from_env("group2_demo")

    assert isinstance(profiler, NullProfiler)
    assert profiler is NULL_PROFILER

    with profiler.stage("perception.lane"):
        pass
    profiler.step_begin()
    profiler.step_end(sim_time_s=0.01)
    profiler.close()

    assert list(tmp_path.iterdir()) == []


def test_profiler_enabled_without_output_directory_disables_itself(tmp_path, monkeypatch) -> None:
    """A missing output directory must not break the control loop."""
    monkeypatch.setenv("GROUP2_PROFILE_STEPS", "1")
    monkeypatch.delenv("GROUP2_PROFILE_DIR", raising=False)
    monkeypatch.delenv("LANE_CHANGE_RUN_DIR", raising=False)

    profiler = profiler_from_env("group2_demo")

    assert isinstance(profiler, NullProfiler)
    assert list(tmp_path.iterdir()) == []


def test_profiler_writes_windows_and_summary(tmp_path) -> None:
    """Enabled profiling must emit bounded JSONL windows plus a summary."""
    path = tmp_path / "profile_group2_demo_steps.jsonl"
    profiler = StepProfiler(path, window_steps=2, label="group2_demo")

    for index in range(5):
        profiler.step_begin()
        with profiler.stage("perception.yolo"):
            pass
        with profiler.stage("driver.step"):
            pass
        profiler.step_end(sim_time_s=0.01 * (index + 1))
    profiler.close(camera_period_ms=50)

    lines = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]

    assert [line["steps"] for line in lines] == [2, 2, 1]
    assert {"perception.yolo", "driver.step"} <= set(lines[0]["stages"])
    assert lines[0]["stages"]["perception.yolo"]["n"] == 2
    assert lines[0]["sim_time_start_s"] == pytest.approx(0.01)
    assert lines[0]["sim_time_end_s"] == pytest.approx(0.02)

    summary = json.loads(
        path.with_name("profile_group2_demo_steps.summary.json").read_text(encoding="utf-8")
    )
    assert summary["steps"] == 5
    assert summary["windows"] == 3
    assert summary["summary"]["camera_period_ms"] == 50
    assert summary["stages"]["perception.yolo"]["n"] == 5
    assert summary["sim_time_span_s"] == pytest.approx(0.04)


def test_profiler_records_negative_ages_safely(tmp_path) -> None:
    """Non-finite stage durations must not corrupt the record."""
    profiler = StepProfiler(tmp_path / "steps.jsonl", window_steps=1)

    profiler.step_begin()
    profiler.add("bad", float("nan"))
    profiler.add("negative", -1.0)
    profiler.step_end(sim_time_s=0.01)
    profiler.close()

    record = json.loads(
        (tmp_path / "steps.jsonl").read_text(encoding="utf-8").splitlines()[0]
    )

    assert record["stages"] == {}


def test_null_profiler_never_reads_the_clock() -> None:
    """The disabled path shares one no-op stage and holds no clock."""
    profiler = NullProfiler()

    assert profiler.enabled is False
    assert profiler.stage("x") is profiler.stage("y")
    assert not hasattr(profiler, "_clock")


class _FakeClock:
    """Deterministic monotonic clock advanced by the test."""

    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def test_nested_stages_are_counted_once_in_measured_total(tmp_path) -> None:
    """A child stage must not be added to its parent in the step totals."""
    clock = _FakeClock()
    profiler = StepProfiler(tmp_path / "steps.jsonl", window_steps=1, clock=clock)

    profiler.step_begin()
    with profiler.stage("outer"):
        clock.advance(0.002)
        with profiler.stage("inner"):
            clock.advance(0.004)
        clock.advance(0.004)
    profiler.step_end(sim_time_s=0.01)
    profiler.close()

    window = json.loads((tmp_path / "steps.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert window["format_version"] == 2
    assert window["measured_total"]["total_ms"] == pytest.approx(10.0)
    assert window["unattributed"]["total_ms"] == pytest.approx(0.0)
    # Inclusive statistics are unchanged, and a nested stage stays visible.
    assert window["stages"]["outer"]["total_ms"] == pytest.approx(10.0)
    assert window["stages"]["inner"]["total_ms"] == pytest.approx(4.0)
    assert window["self_stages"]["outer"]["total_ms"] == pytest.approx(6.0)
    assert window["self_stages"]["inner"]["total_ms"] == pytest.approx(4.0)

    summary = json.loads((tmp_path / "steps.summary.json").read_text(encoding="utf-8"))
    assert summary["format_version"] == 2
    assert summary["total_stage_time_s"] == pytest.approx(0.010)  # not 0.014
    assert summary["self_stages"]["outer"]["total_ms"] == pytest.approx(6.0)


class _BrokenStream:
    """A stream that fails like a full disk and remembers being closed."""

    def __init__(self) -> None:
        self.closed = False

    def write(self, _text: str) -> int:
        raise OSError("disk full")

    def flush(self) -> None:
        raise OSError("disk full")

    def close(self) -> None:
        self.closed = True


def _replace_stream(profiler: StepProfiler, stream) -> None:
    """Swap the profiler output stream for a test double."""
    profiler._stream.close()
    profiler._stream = stream


def test_write_failure_disables_profiler_without_raising(tmp_path, capsys) -> None:
    """A failing window write must degrade to no-op, never reach control."""
    profiler = StepProfiler(tmp_path / "steps.jsonl", window_steps=1)
    broken = _BrokenStream()
    _replace_stream(profiler, broken)

    profiler.step_begin()
    with profiler.stage("perception.yolo"):
        pass
    profiler.step_end(sim_time_s=0.01)

    assert profiler.enabled is False
    assert broken.closed is True

    # Everything afterwards is a silent no-op, including close().
    profiler.step_begin()
    assert profiler.stage("x") is profiler.stage("y")
    with profiler.stage("planner.plan"):
        pass
    profiler.add("controller.compute", 0.001)
    profiler.step_end(sim_time_s=0.02)
    profiler.close()
    profiler.close()

    messages = [line for line in capsys.readouterr().out.splitlines() if "[profile]" in line]
    assert len(messages) == 1


def test_non_finite_measurement_disables_profiler_without_raising(tmp_path, capsys) -> None:
    """NaN data cannot be serialised with allow_nan=False: degrade instead."""
    profiler = StepProfiler(
        tmp_path / "steps.jsonl", window_steps=1, clock=lambda: float("nan")
    )

    profiler.step_begin()
    profiler.step_end(sim_time_s=0.01)

    assert profiler.enabled is False
    assert (tmp_path / "steps.jsonl").read_text(encoding="utf-8") == ""
    profiler.close()  # never raises

    messages = [line for line in capsys.readouterr().out.splitlines() if "[profile]" in line]
    assert len(messages) == 1


@pytest.mark.parametrize("window_value", ["0", "-5", "abc"])
def test_invalid_profile_window_falls_back_to_default(
    tmp_path, monkeypatch, capsys, window_value
) -> None:
    """A bad GROUP2_PROFILE_WINDOW must not abort startup."""
    monkeypatch.setenv("GROUP2_PROFILE_STEPS", "1")
    monkeypatch.setenv("GROUP2_PROFILE_DIR", str(tmp_path))
    monkeypatch.setenv("GROUP2_PROFILE_WINDOW", window_value)

    profiler = profiler_from_env("group2_demo")

    assert isinstance(profiler, StepProfiler)
    assert profiler.window_steps == DEFAULT_WINDOW_STEPS == 25
    assert "[profile]" in capsys.readouterr().out
    profiler.close()
