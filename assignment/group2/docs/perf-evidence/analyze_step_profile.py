"""Merge step-profile windows into one per-stage time budget for a run.

Usage:
    python docs/perf-evidence/analyze_step_profile.py \
        --run-dir docs/perf-evidence/<run-id> --out <run-id>/time_budget.json

The controller writes one JSONL line per profiling window (default 25 control
steps) plus a run summary next to it. This tool merges the windows of the ego
controller and the Supervisor into a single table of mean/p95 milliseconds per
10 ms simulation step, so wall time can be attributed by stage instead of
guessed. Window p95 values are combined with max(), which is an upper bound;
the run summary keeps the exact whole-run distribution.

Both profile formats are accepted. Version 1 records report inclusive stage
totals only (a nested stage is counted again in its parent); version 2 adds
``self_stages`` and computes ``measured_total``/``unattributed`` from top-level
time. ``format_versions`` in the output states which records were merged, and
``self_mean_ms`` is empty (``-`` in the table) for version 1 input. Existing
evidence files are read as they are and never rewritten by this tool.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def _load_windows(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    windows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            windows.append(json.loads(line))
        except ValueError:
            continue
    return windows


def _merge(windows: list[dict], warmup_s: float) -> dict:
    """Merge per-window stage statistics, ignoring the model-load warm-up.

    Format version 1 reports inclusive per-stage totals only, so a nested stage
    was counted again inside its parent. Version 2 adds ``self_stages`` and
    derives ``measured_total``/``unattributed`` from top-level time. Both
    versions are accepted: inclusive means stay comparable across runs, and the
    self column is reported whenever a run wrote version 2 records.
    """
    kept = [
        window
        for window in windows
        if isinstance(window.get("sim_time_start_s"), (int, float))
        and float(window["sim_time_start_s"]) >= warmup_s
    ]
    stages: dict[str, dict] = {}
    self_stages: dict[str, dict] = {}
    wall_total = 0.0
    wall_steps = 0
    self_steps = 0
    measured_total = 0.0
    unattributed = 0.0
    sim_first = None
    sim_last = None
    versions: set[int] = set()
    for window in kept:
        steps = int(window.get("steps") or 0)
        if steps <= 0:
            continue
        version = window.get("format_version")
        versions.add(version if isinstance(version, int) else 1)
        wall = window.get("step_wall") or {}
        wall_total += float(wall.get("total_ms") or 0.0)
        wall_steps += steps
        measured_total += float((window.get("measured_total") or {}).get("total_ms") or 0.0)
        unattributed += float((window.get("unattributed") or {}).get("total_ms") or 0.0)
        if sim_first is None:
            sim_first = window.get("sim_time_start_s")
        sim_last = window.get("sim_time_end_s")
        for name, stats in (window.get("stages") or {}).items():
            entry = stages.setdefault(
                name,
                {"steps": 0, "total_ms": 0.0, "max_ms": 0.0, "p95_upper_ms": 0.0},
            )
            entry["steps"] += int(stats.get("n") or 0)
            entry["total_ms"] += float(stats.get("total_ms") or 0.0)
            entry["max_ms"] = max(entry["max_ms"], float(stats.get("max_ms") or 0.0))
            entry["p95_upper_ms"] = max(
                entry["p95_upper_ms"], float(stats.get("p95_ms") or 0.0)
            )
        window_self = window.get("self_stages")
        if isinstance(window_self, dict):
            # Only version 2 windows carry self time; keep its own step count
            # so a mixed-version run still produces a correct mean.
            self_steps += steps
            for name, stats in window_self.items():
                entry = self_stages.setdefault(
                    name,
                    {"total_ms": 0.0, "max_ms": 0.0, "p95_upper_ms": 0.0},
                )
                entry["total_ms"] += float(stats.get("total_ms") or 0.0)
                entry["max_ms"] = max(entry["max_ms"], float(stats.get("max_ms") or 0.0))
                entry["p95_upper_ms"] = max(
                    entry["p95_upper_ms"], float(stats.get("p95_ms") or 0.0)
                )
    per_step = {
        name: {
            "calls": entry["steps"],
            "mean_ms": (entry["total_ms"] / wall_steps) if wall_steps else 0.0,
            "mean_per_call_ms": (
                entry["total_ms"] / entry["steps"] if entry["steps"] else 0.0
            ),
            "max_ms": entry["max_ms"],
            "p95_upper_ms": entry["p95_upper_ms"],
            "self_mean_ms": (
                self_stages[name]["total_ms"] / self_steps
                if self_steps and name in self_stages
                else None
            ),
            "self_max_ms": (
                self_stages[name]["max_ms"] if name in self_stages else None
            ),
        }
        for name, entry in stages.items()
    }
    sim_span = (
        float(sim_last) - float(sim_first)
        if isinstance(sim_first, (int, float)) and isinstance(sim_last, (int, float))
        else None
    )
    wall_s = wall_total / 1000.0
    return {
        "windows": len(kept),
        "format_versions": sorted(versions),
        "steps": wall_steps,
        "sim_time_start_s": sim_first,
        "sim_time_end_s": sim_last,
        "sim_span_s": sim_span,
        "wall_s": wall_s,
        "sim_per_wall": (sim_span / wall_s) if sim_span and wall_s > 0 else None,
        "step_wall_mean_ms": (wall_total / wall_steps) if wall_steps else 0.0,
        "measured_mean_ms": (measured_total / wall_steps) if wall_steps else 0.0,
        "unattributed_mean_ms": (unattributed / wall_steps) if wall_steps else 0.0,
        "stages": dict(sorted(per_step.items(), key=lambda item: -item[1]["mean_ms"])),
    }


def _summary(path: Path) -> dict:
    if not path.is_file():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except ValueError:
        return {}


def build(run_dir: Path, warmup_s: float) -> dict:
    webots = run_dir / "webots" if (run_dir / "webots").is_dir() else run_dir
    ego_windows = _load_windows(webots / "profile_group2_demo_steps.jsonl")
    truth_windows = _load_windows(webots / "profile_lane_change_truth_steps.jsonl")
    return {
        "run_dir": str(run_dir.resolve()),
        "warmup_excluded_s": warmup_s,
        "ego_controller": _merge(ego_windows, warmup_s),
        "truth_supervisor": _merge(truth_windows, warmup_s),
        "ego_summary_whole_run": _summary(webots / "profile_group2_demo_steps.summary.json"),
        "truth_summary_whole_run": _summary(
            webots / "profile_lane_change_truth_steps.summary.json"
        ),
    }


def _print_table(label: str, block: dict) -> None:
    print(f"== {label} ==")
    print(
        f"steps={block.get('steps')} sim={block.get('sim_time_start_s')}.."
        f"{block.get('sim_time_end_s')} wall={block.get('wall_s'):.2f}s "
        f"sim/wall={block.get('sim_per_wall')}"
    )
    print(
        f"{'stage':38s} {'mean/step ms':>13s} {'self ms':>9s} {'calls':>6s} "
        f"{'p95 up ms':>10s} {'max ms':>9s}"
    )
    for name, stats in block["stages"].items():
        self_ms = stats.get("self_mean_ms")
        self_text = f"{self_ms:9.2f}" if self_ms is not None else f"{'-':>9}"
        print(
            f"{name:38s} {stats['mean_ms']:13.2f} {self_text} {stats['calls']:6d} "
            f"{stats['p95_upper_ms']:10.2f} {stats['max_ms']:9.2f}"
        )
    print()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--warmup-s", type=float, default=2.0,
                        help="simulation seconds excluded as model-load warm-up")
    args = parser.parse_args()
    run_dir = args.run_dir if args.run_dir.is_absolute() else Path.cwd() / args.run_dir
    result = build(run_dir, args.warmup_s)
    _print_table("ego controller (group2_demo)", result["ego_controller"])
    _print_table("truth supervisor (lane_change_truth)", result["truth_supervisor"])
    if args.out is not None:
        out = args.out if args.out.is_absolute() else Path.cwd() / args.out
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2, sort_keys=False) + "\n", encoding="utf-8")
        print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())