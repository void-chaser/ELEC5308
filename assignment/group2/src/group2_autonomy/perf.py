"""Opt-in, bounded step-level wall-clock profiling for control loops.

The profilers in this module exist so a slow Webots run can be attributed to
concrete stages instead of guesses. They are disabled by default: every control
loop that accepts a profiler receives :data:`NULL_PROFILER` unless
``GROUP2_PROFILE_STEPS`` is set, and the null implementation returns a shared
no-op context manager without reading the clock.

Enabled, a :class:`StepProfiler` accumulates per-stage wall-clock times for each
control step and appends bounded JSONL window summaries (default: one line per
25 steps). The same instance can be shared by a controller loop, its pipeline
and its integration helpers so nested stages stay inside one step record.

Nested stages are accounted for exactly once: per-stage statistics stay
inclusive (``stages``), while ``self_stages`` holds the time a stage spent
outside its children. ``measured_total``, ``unattributed`` and
``total_stage_time_s`` use that self/top-level time, so a slow child stage can
no longer be counted again in its parent. Records are format version 2;
version 1 records written before this change keep their inclusive meaning.
"""

from __future__ import annotations

import contextlib
import json
import math
import os
import time
from pathlib import Path
from typing import Any

FORMAT_VERSION = 2
PROFILE_ENV = "GROUP2_PROFILE_STEPS"
PROFILE_DIR_ENV = "GROUP2_PROFILE_DIR"
PROFILE_WINDOW_ENV = "GROUP2_PROFILE_WINDOW"
DEFAULT_WINDOW_STEPS = 25
MAX_SAMPLES_PER_STAGE = 200_000


def _percentile(sorted_values: list[float], fraction: float) -> float:
    """Return a nearest-rank percentile of an already sorted sample list."""
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return sorted_values[0]
    rank = max(0, min(len(sorted_values) - 1, math.ceil(fraction * len(sorted_values)) - 1))
    return sorted_values[rank]


def _summarise(samples: list[float]) -> dict[str, float]:
    ordered = sorted(samples)
    count = len(ordered)
    total = math.fsum(ordered)
    return {
        "n": count,
        "total_ms": total * 1000.0,
        "mean_ms": (total / count * 1000.0) if count else 0.0,
        "p50_ms": _percentile(ordered, 0.50) * 1000.0,
        "p95_ms": _percentile(ordered, 0.95) * 1000.0,
        "max_ms": (ordered[-1] * 1000.0) if count else 0.0,
    }


class _NoopStage:
    """Shared no-op context manager used when profiling is disabled."""

    __slots__ = ()

    def __enter__(self) -> None:
        return None

    def __exit__(self, *_exc: object) -> bool:
        return False


_NOOP_STAGE = _NoopStage()


class NullProfiler:
    """Profiler that records nothing and never touches the clock."""

    enabled = False

    def stage(self, _name: str) -> _NoopStage:
        return _NOOP_STAGE

    def add(self, _name: str, _seconds: float) -> None:
        return None

    def step_begin(self, **_fields: Any) -> None:
        return None

    def step_end(self, **_fields: Any) -> None:
        return None

    def close(self, **_summary: Any) -> None:
        return None


NULL_PROFILER = NullProfiler()


class _Stage:
    """Context manager measuring one named stage into a :class:`StepProfiler`."""

    __slots__ = ("_name", "_profiler", "_start")

    def __init__(self, profiler: StepProfiler, name: str) -> None:
        self._profiler = profiler
        self._name = name
        self._start = 0.0

    def __enter__(self) -> None:
        self._profiler._enter_stage(self._name)
        self._start = self._profiler._clock()

    def __exit__(self, *_exc: object) -> bool:
        self._profiler._exit_stage(self._name, self._profiler._clock() - self._start)
        return False


class StepProfiler:
    """Accumulate per-stage wall time for each control step.

    Parameters
    ----------
    path:
        JSONL file receiving periodic window summaries. The companion summary
        file is written next to it as ``<stem>.summary.json``.
    window_steps:
        Number of control steps aggregated into one JSONL line.
    label:
        Controller name copied into every record (for example ``group2_demo``).
    clock:
        Monotonic clock; injectable for tests.
    """

    enabled = True

    def __init__(
        self,
        path: str | Path,
        *,
        window_steps: int = DEFAULT_WINDOW_STEPS,
        label: str = "controller",
        clock=time.perf_counter,
    ) -> None:
        if window_steps < 1:
            raise ValueError("window_steps must be at least 1")
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.label = str(label)
        self.window_steps = int(window_steps)
        self._clock = clock
        # Inclusive per-stage totals for the current step, plus the self time
        # (inclusive minus direct children) and the top-level attribution used
        # for measured/unattributed totals.
        self._step_stages: dict[str, float] = {}
        self._step_self: dict[str, float] = {}
        self._step_top: dict[str, float] = {}
        self._stage_stack: list[str] = []
        self._samples: dict[str, list[float]] = {}
        self._self_samples: dict[str, list[float]] = {}
        self._top_totals: dict[str, float] = {}
        self._step_wall_samples: list[float] = []
        self._window_rows: list[dict[str, Any]] = []
        self._steps = 0
        self._windows = 0
        self._step_wall_start = 0.0
        self._step_sim_time: float | None = None
        self._window_sim_start: float | None = None
        self._sim_first: float | None = None
        self._sim_last: float | None = None
        self._wall_first = self._clock()
        self._wall_last = self._wall_first
        self._stream = self.path.open("a", encoding="utf-8", newline="\n")
        self._closed = False
        # A failed write disables profiling for the rest of the run: the
        # control loop must never be interrupted by its own diagnostics.
        self._disabled = False

    # -- recording ---------------------------------------------------------
    def stage(self, name: str) -> _Stage:
        """Return a context manager measuring one stage into this step."""
        if self._disabled:
            return _NOOP_STAGE
        return _Stage(self, name)

    def _enter_stage(self, name: str) -> None:
        if self._disabled:
            return
        self._stage_stack.append(name)
        self._step_self.setdefault(name, 0.0)

    def _exit_stage(self, name: str, seconds: float) -> None:
        if self._disabled:
            return
        if self._stage_stack and self._stage_stack[-1] == name:
            self._stage_stack.pop()
        parent = self._stage_stack[-1] if self._stage_stack else None
        self._record(name, seconds, parent)

    def _record(self, name: str, seconds: float, parent: str | None) -> None:
        """Attribute one measured duration to a stage and its parent.

        The stage keeps its inclusive time; a nested duration is removed from
        the enclosing stage's self time so the step total adds up once.
        """
        if not math.isfinite(seconds) or seconds < 0.0:
            return
        seconds = float(seconds)
        self._step_stages[name] = self._step_stages.get(name, 0.0) + seconds
        self._step_self[name] = self._step_self.get(name, 0.0) + seconds
        if parent is None:
            self._step_top[name] = self._step_top.get(name, 0.0) + seconds
            self._top_totals[name] = self._top_totals.get(name, 0.0) + seconds
        else:
            self._step_self[parent] = self._step_self.get(parent, 0.0) - seconds

    def add(self, name: str, seconds: float) -> None:
        """Add an externally measured duration to the current step."""
        if self._disabled:
            return
        parent = self._stage_stack[-1] if self._stage_stack else None
        self._record(name, seconds, parent)

    def step_begin(self, **fields: Any) -> None:
        """Mark the start of one control step (before any blocking call)."""
        if self._disabled:
            return
        self._step_wall_start = self._clock()
        self._step_sim_time = fields.get("sim_time_s")

    def step_end(self, **fields: Any) -> None:
        """Close the current step and flush a window summary when due."""
        if self._disabled:
            return
        wall_s = self._clock() - self._step_wall_start
        sim_time = fields.get("sim_time_s", self._step_sim_time)
        if isinstance(sim_time, (int, float)) and math.isfinite(float(sim_time)):
            sim_time = float(sim_time)
            if self._sim_first is None:
                self._sim_first = sim_time
                self._window_sim_start = sim_time
            self._sim_last = sim_time
        else:
            sim_time = None
        stages = {name: value for name, value in self._step_stages.items() if value > 0.0}
        self_stages = {
            name: value
            for name, value in self._step_self.items()
            if value > 0.0 and stages.get(name, 0.0) > 0.0
        }
        top_level_s = math.fsum(value for value in self._step_top.values() if value > 0.0)
        for name, value in stages.items():
            samples = self._samples.setdefault(name, [])
            if len(samples) < MAX_SAMPLES_PER_STAGE:
                samples.append(value)
        for name, value in self_stages.items():
            samples = self._self_samples.setdefault(name, [])
            if len(samples) < MAX_SAMPLES_PER_STAGE:
                samples.append(value)
        if len(self._step_wall_samples) < MAX_SAMPLES_PER_STAGE:
            self._step_wall_samples.append(wall_s)
        self._window_rows.append({"sim_time_s": sim_time, "wall_s": wall_s,
                                  "stages": stages, "self_stages": self_stages,
                                  "top_level_s": top_level_s})
        self._steps += 1
        self._step_stages = {}
        self._step_self = {}
        self._step_top = {}
        # A stage that was never closed cannot attribute the next step.
        self._stage_stack.clear()
        self._step_sim_time = None
        self._wall_last = self._clock()
        if len(self._window_rows) >= self.window_steps:
            try:
                self._flush_window()
            except Exception as error:  # noqa: BLE001 - diagnostics never abort control
                self._disable(error)

    def _disable(self, error: BaseException) -> None:
        """Disable profiling after a failed write and report it exactly once."""
        if self._disabled:
            return
        self._disabled = True
        self.enabled = False
        self._window_rows = []
        self._stage_stack.clear()
        stream = self._stream
        self._stream = None
        with contextlib.suppress(Exception):
            # stdout may itself be unavailable; this message is best effort.
            print(f"[profile] {self.label}: step profile output failed "
                  f"({type(error).__name__}: {error}); profiling disabled")
        self._close_stream(stream)

    @staticmethod
    def _close_stream(stream: Any) -> None:
        """Close the window stream; a broken stream must not raise again."""
        if stream is None:
            return
        with contextlib.suppress(Exception):
            stream.close()

    def _flush_window(self) -> None:
        if self._disabled or not self._window_rows:
            return
        rows = self._window_rows
        self._window_rows = []
        stage_samples: dict[str, list[float]] = {}
        self_samples: dict[str, list[float]] = {}
        for row in rows:
            for name, value in row["stages"].items():
                stage_samples.setdefault(name, []).append(value)
            for name, value in row["self_stages"].items():
                self_samples.setdefault(name, []).append(value)
        # Only top-level time is attributed: nested stages are already part of
        # their parent, so summing every stage would count them twice.
        measured = [row["top_level_s"] for row in rows]
        wall = [row["wall_s"] for row in rows]
        unattributed = [max(0.0, w - m) for w, m in zip(wall, measured, strict=True)]
        sim_times = [row["sim_time_s"] for row in rows if row["sim_time_s"] is not None]
        record = {
            "schema": "group2.step_profile.window",
            "format_version": FORMAT_VERSION,
            "label": self.label,
            "window_index": self._windows,
            "steps": len(rows),
            "sim_time_start_s": sim_times[0] if sim_times else None,
            "sim_time_end_s": sim_times[-1] if sim_times else None,
            "wall_total_s": math.fsum(wall),
            "sim_per_wall": (
                (sim_times[-1] - sim_times[0]) / math.fsum(wall)
                if len(sim_times) >= 2 and math.fsum(wall) > 0.0
                else None
            ),
            "step_wall": _summarise(wall),
            "measured_total": _summarise(measured),
            "unattributed": _summarise(unattributed),
            "stages": {name: _summarise(values) for name, values in stage_samples.items()},
            "self_stages": {
                name: _summarise(values) for name, values in self_samples.items()
            },
        }
        try:
            line = json.dumps(record, separators=(",", ":"), allow_nan=False)
            self._stream.write(line + "\n")
            self._stream.flush()
        except (OSError, ValueError, TypeError) as error:
            self._disable(error)
            return
        self._windows += 1

    # -- completion --------------------------------------------------------
    def close(self, **summary: Any) -> None:
        """Flush the pending window and write the run-level summary file.

        Closing never raises: profiling is diagnostics, and shutdown of the
        control loop must not fail because an output file did.
        """
        if self._closed:
            return
        self._closed = True
        try:
            if not self._disabled:
                self._flush_window()
            if not self._disabled:
                self._write_summary(summary)
        except Exception as error:  # noqa: BLE001 - diagnostics never abort control
            self._disable(error)
        stream = self._stream
        self._stream = None
        self._close_stream(stream)

    def _write_summary(self, summary: dict[str, Any]) -> None:
        """Write the run-level summary record next to the window file."""
        stage_summary = {name: _summarise(values) for name, values in sorted(self._samples.items())}
        self_summary = {
            name: _summarise(values) for name, values in sorted(self._self_samples.items())
        }
        total_sim = (
            (self._sim_last - self._sim_first)
            if self._sim_first is not None and self._sim_last is not None
            else None
        )
        wall_s = self._wall_last - self._wall_first
        record = {
            "schema": "group2.step_profile.summary",
            "format_version": FORMAT_VERSION,
            "label": self.label,
            "steps": self._steps,
            "windows": self._windows,
            "window_steps": self.window_steps,
            "sim_time_start_s": self._sim_first,
            "sim_time_end_s": self._sim_last,
            "sim_time_span_s": total_sim,
            "wall_time_s": wall_s,
            "sim_per_wall": (total_sim / wall_s if total_sim and wall_s > 0.0 else None),
            "step_wall": _summarise(self._step_wall_samples),
            "stages": stage_summary,
            "self_stages": self_summary,
            "stage_total_s": {
                name: math.fsum(values) for name, values in sorted(self._samples.items())
            },
            # Top-level only: nested stages are already inside their parent.
            "total_stage_time_s": math.fsum(self._top_totals.values()),
            "summary": summary,
        }
        summary_path = self.path.with_name(self.path.stem + ".summary.json")
        summary_path.write_text(
            json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )


def profiler_from_env(label: str) -> NullProfiler | StepProfiler:
    """Build the profiler requested by the environment, or the null profiler.

    The feature is strictly opt-in: without ``GROUP2_PROFILE_STEPS=1`` no file
    is created and no clock is read. Diagnostics never abort a simulation, so a
    filesystem failure degrades to :data:`NULL_PROFILER`.
    """
    enabled = os.environ.get(PROFILE_ENV, "").strip().lower() in {"1", "true", "yes", "on"}
    if not enabled:
        return NULL_PROFILER
    directory = os.environ.get(PROFILE_DIR_ENV) or os.environ.get("LANE_CHANGE_RUN_DIR")
    if not directory:
        print(f"[profile] {PROFILE_DIR_ENV} and LANE_CHANGE_RUN_DIR are unset; profiling disabled")
        return NULL_PROFILER
    window_text = os.environ.get(PROFILE_WINDOW_ENV, str(DEFAULT_WINDOW_STEPS))
    window = DEFAULT_WINDOW_STEPS
    try:
        configured_window = int(window_text)
    except (TypeError, ValueError):
        print(f"[profile] {PROFILE_WINDOW_ENV}={window_text!r} is not an integer; "
              f"using {DEFAULT_WINDOW_STEPS}")
    else:
        if configured_window < 1:
            print(f"[profile] {PROFILE_WINDOW_ENV}={window_text!r} must be at least 1; "
                  f"using {DEFAULT_WINDOW_STEPS}")
        else:
            window = configured_window
    path = Path(directory) / f"profile_{label}_steps.jsonl"
    try:
        return StepProfiler(path, window_steps=window, label=label)
    except (OSError, ValueError) as error:
        print(f"[profile] cannot open {path}: {error}; profiling disabled")
        return NULL_PROFILER
