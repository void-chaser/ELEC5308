#!/usr/bin/env python3
"""Analyse, copy and bind the 22-run final D1-D11 x two-phase matrix."""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PYTHON = sys.executable
CRITERIA = ROOT / "examples/webots_demo/scenarios/vision_navigation_main11_formal.json"
ANALYZER = ROOT / "examples/webots_demo/tools/analyze_vision_navigation_run.py"
MATRIX_ANALYZER = ROOT / "examples/webots_demo/tools/analyze_main11_matrix.py"
COVERAGE = ROOT / "examples/webots_demo/tools/build_destination_coverage.py"
COVERAGE_OUT = ROOT / "examples/webots_demo/waypoints/vision_navigation_coverage_v2.json"
COPY = ("run_record.json", "run_result.json", "run_manifest.json",
        "analysis.json", "analysis.md", "vision_navigation_request.json",
        "webots_stdout.txt", "webots_stderr.txt")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--candidate", required=True)
    args = parser.parse_args(argv)
    runs_dir = args.runs.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    criteria = json.loads(CRITERIA.read_text(encoding="utf-8"))
    runs = []
    for index in range(1, 12):
        for tag in ("p1", "p2"):
            run_id = f"main11-final-d{index:02d}-{tag}"
            source = runs_dir / run_id
            if not source.is_dir():
                raise SystemExit(f"missing run directory: {source}")
            subprocess.run([
                PYTHON, str(ANALYZER), "--run-dir", str(source),
                "--criteria", str(CRITERIA),
                "--out", str(source / "analysis.json"),
                "--out-md", str(source / "analysis.md"),
            ], check=True)
            target = out / run_id
            target.mkdir(parents=True, exist_ok=True)
            for name in COPY:
                if (source / name).is_file():
                    shutil.copyfile(source / name, target / name)
            result = json.loads((source / "run_result.json").read_text(encoding="utf-8"))
            analysis = json.loads((source / "analysis.json").read_text(encoding="utf-8"))
            runs.append({
                "run_id": run_id,
                "scenario": f"original_exit_d{index:02d}_{tag}",
                "destination": criteria["scenarios"][f"original_exit_d{index:02d}_{tag}"]["destination_id"],
                "passed": result.get("passed"),
                "monitor_reason": result.get("monitor_reason"),
                "state": (result.get("completion") or {}).get("state"),
                "analysis": analysis.get("overall"),
                "sim_time_s": result.get("t_last"),
                "wall_duration_s": result.get("wall_duration_s"),
            })
    evidence = {"vision_default": {
        run["destination"]: f"docs/issue49-evidence/20261106-final-matrix/{run['run_id']}"
        for run in runs}}
    (out / "drive_evidence.json").write_text(
        json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    subprocess.run([
        PYTHON, str(MATRIX_ANALYZER), "--evidence", str(runs_dir),
        "--run-prefix", "main11-final", "--exit-selection",
        "--candidate", args.candidate,
        "--out", str(out / "main11_analysis.json"),
        "--out-md", str(out / "main11_analysis.md"),
    ], check=True)
    subprocess.run([
        PYTHON, str(COVERAGE), "--exit-selection",
        "--drive-evidence", str(out / "drive_evidence.json"),
        "--out", str(COVERAGE_OUT),
    ], check=True)
    matrix = json.loads((out / "main11_analysis.json").read_text(encoding="utf-8"))
    files = {
        "criteria": {"path": str(CRITERIA.relative_to(ROOT)).replace("\\", "/"),
                     "sha256": sha256(CRITERIA)},
        "world": {"path": "examples/webots_demo/worlds/group2_vision_navigation.wbt",
                  "sha256": sha256(ROOT / "examples/webots_demo/worlds/group2_vision_navigation.wbt")},
        "exit_selection_config": {
            "path": "examples/webots_demo/config/junction_exit_selection_v2.json",
            "sha256": sha256(ROOT / "examples/webots_demo/config/junction_exit_selection_v2.json")},
        "coverage": {"path": str(COVERAGE_OUT.relative_to(ROOT)).replace("\\", "/"),
                     "sha256": sha256(COVERAGE_OUT)},
        "graph_sha256": matrix["graph_sha256"],
    }
    (out / "hashes.json").write_text(
        json.dumps({"candidate": args.candidate, "files": files,
                    "runs": runs}, indent=2) + "\n", encoding="utf-8")
    all_ok = (matrix["all_22_parked"] and matrix["all_22_source_unchanged"]
              and matrix["all_22_same_candidate"] and matrix["all_22_passed"]
              and matrix["all_22_planned_lanes_driven"]
              and matrix["all_22_segments_traversed"]
              and matrix["all_22_handovers_passed"])
    print(json.dumps({
        "out": str(out),
        "all_ok": all_ok,
        "all_22_parked": matrix["all_22_parked"],
        "all_22_passed": matrix["all_22_passed"],
        "all_pairs_light_different": matrix["all_pairs_light_different"],
        "coverage_sha256": files["coverage"]["sha256"],
    }, indent=2))
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
