"""Collect run provenance for the Webots performance evidence.

Usage:
    python docs/perf-evidence/collect_provenance.py \
        --out docs/perf-evidence/provenance.json \
        docs/perf-evidence/perf-before-normal-F-left-20261022-a \
        docs/perf-evidence/perf-after-normal-F-left-20261022-c

Every run directory is written by the shared Issue #22 runner, so the command
line, Webots executable, world/policy/graph hashes, workstation lock record and
controller interpreter are read back from the run artifacts instead of being
typed in by hand.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

TRACKED_SOURCES = [
    "src/group2_autonomy/perf.py",
    "src/group2_autonomy/core/types.py",
    "src/group2_autonomy/perception/gating.py",
    "src/group2_autonomy/perception/pipeline.py",
    "src/group2_autonomy/perception/unified_signs.py",
    "src/group2_autonomy/perception/runtime.py",
    "src/group2_autonomy/adapters/webots/adapter.py",
    "src/group2_autonomy/planning/basic_planner.py",
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/demo_pipeline.py",
    "examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py",
    "examples/webots_demo/controllers/group2_demo/lane_change_observation.py",
]

SCENE_FILES = [
    "examples/webots_demo/worlds/group2_city_demo.wbt",
    "examples/webots_demo/worlds/group2_city_demo.lane_change_policy.json",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
]


def sha256(path: Path) -> str | None:
    if not path.is_file():
        return None
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def git(*args: str) -> str | None:
    try:
        done = subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True,
                              check=False, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    return done.stdout.strip() if done.returncode == 0 else None


def runtime_ini_state() -> dict:
    state = {}
    for name in ("group2_demo", "lane_change_truth", "city_traffic_lights"):
        path = REPO / "examples/webots_demo/controllers" / name / "runtime.ini"
        state[name] = path.read_text(encoding="utf-8").strip() if path.is_file() else None
    return state


def run_record(run_dir: Path) -> dict:
    webots = run_dir / "webots" if (run_dir / "webots").is_dir() else run_dir
    command_path = webots / "command.json"
    process_path = webots / "process.json"
    manifest_path = webots / "scenario_manifest.json"
    budget_path = run_dir / "time_budget_after.json"
    if not budget_path.is_file():
        budget_path = run_dir / "time_budget_before.json"
    record: dict = {
        "run_dir": str(run_dir.relative_to(REPO)),
        "command": json.loads(command_path.read_text(encoding="utf-8"))
        if command_path.is_file() else None,
    }
    if process_path.is_file():
        process = json.loads(process_path.read_text(encoding="utf-8"))
        lock = process.get("workstation_lock", {})
        record["process"] = {
            "wall_time_s": process.get("wall_time_s"),
            "exit_code": process.get("exit_code"),
            "timed_out": process.get("timed_out"),
            "rendering_enabled": process.get("rendering_enabled"),
            "lock_path": lock.get("path"),
            "lock_release": lock.get("release"),
            "lock_events": [event.get("event") for event in lock.get("events", [])],
        }
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        record["manifest"] = {
            "run_id": manifest.get("run_id"),
            "scenario_id": manifest.get("scenario_id"),
            "webots_mode": manifest.get("webots_mode"),
            "batch": manifest.get("batch"),
            "rendering_enabled": manifest.get("rendering_enabled"),
            "world_sha256": manifest.get("world_sha256"),
            "policy_sha256": manifest.get("policy_sha256"),
            "waypoint_graph_sha256": manifest.get("waypoint_graph_sha256"),
            "workspace_fingerprint_sha256": manifest.get("workspace_fingerprint_sha256"),
            "controller_python": (manifest.get("controller_python") or {}).get("executable"),
        }
    if budget_path.is_file():
        budget = json.loads(budget_path.read_text(encoding="utf-8"))
        record["time_budget_file"] = str(budget_path.relative_to(REPO))
        record["sim_per_wall"] = {
            "ego_controller": budget.get("ego_controller", {}).get("sim_per_wall"),
            "truth_supervisor": budget.get("truth_supervisor", {}).get("sim_per_wall"),
        }
        record["step_wall_mean_ms"] = {
            "ego_controller": budget.get("ego_controller", {}).get("step_wall_mean_ms"),
            "truth_supervisor": budget.get("truth_supervisor", {}).get("step_wall_mean_ms"),
        }
    return record


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dirs", nargs="+", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    import torch  # imported here so the collector stays importable without the ML extra

    report = {
        "generated_utc": datetime.now(UTC).isoformat(),
        "git": {
            "head": git("rev-parse", "HEAD"),
            "branch": git("branch", "--show-current"),
            "dirty_entry_count": len((git("status", "--short") or "").splitlines()),
        },
        "interpreter": {
            "executable": sys.executable,
            "version": sys.version,
            "torch_version": torch.__version__,
            "cuda_available": torch.cuda.is_available(),
            "cuda_version": torch.version.cuda,
        },
        "source_sha256": {path: sha256(REPO / path) for path in TRACKED_SOURCES},
        "scene_sha256": {path: sha256(REPO / path) for path in SCENE_FILES},
        "runtime_ini_after_runs": runtime_ini_state(),
        "workstation_lock_present": (REPO / ".webots_workstation.lock").exists(),
        "runs": [run_record(path if path.is_absolute() else REPO / path)
                 for path in args.run_dirs],
    }
    out = args.out if args.out.is_absolute() else REPO / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())