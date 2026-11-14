#!/usr/bin/env python3
"""Consolidate the provenance hashes this round's evidence depends on.

Reads one formal run record (for the per-file hashes and the candidate), the
frozen criteria, the graph and the model checkpoint, and writes hashes.json.
"""
from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent


def sha256(path: Path) -> dict:
    raw = path.read_bytes()
    return {"path": str(path.relative_to(ROOT)).replace("\\", "/"),
            "sha256": hashlib.sha256(raw).hexdigest(), "bytes": len(raw)}


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True,
                          check=True).stdout.decode().strip()


def main() -> int:
    run_id = "main11-formal-d01-p1"
    record = json.loads((HERE / run_id / "run_record.json").read_text(encoding="utf-8"))
    assets = [sha256(ROOT / "examples/webots_demo/waypoints/"
                     "group2_city_navigation_waypoints.json"),
              sha256(ROOT / "examples/webots_demo/worlds/group2_vision_navigation.wbt"),
              sha256(ROOT / "examples/webots_demo/scenarios/"
                     "vision_navigation_main11_formal.json"),
              sha256(ROOT / "checkpoints/road_perception/inference_fp32.pt"),
              sha256(ROOT / "examples/webots_demo/waypoints/"
                     "vision_navigation_coverage.json")]
    report = {
        "schema": "issue49_route_audit_hashes/v1",
        "candidate_commit": record["candidate_commit"],
        "branch": record["branch"],
        "source_clean_at_run": record["source_clean"],
        "cost_model": "vision_route_time_v2",
        "route_policy": "vision_road_no_lane_change_v1+junction_exit_select_v1",
        "graph_sha256": sha256(ROOT / "examples/webots_demo/waypoints/"
                               "group2_city_navigation_waypoints.json")["sha256"],
        "assets": assets,
        "run_files": record["files"],
        "world_meta": record["world"]["meta"],
        "interpreter": record["interpreter"],
        "webots": record["webots"],
        "git_head_at_report": git("rev-parse", "HEAD"),
        "origin_head": git("rev-parse", "origin/feat/issue49-vision-road-foundation"),
    }
    (HERE / "hashes.json").write_text(json.dumps(report, indent=2) + "\n",
                                      encoding="utf-8")
    print("candidate", report["candidate_commit"][:12],
          "graph", report["graph_sha256"][:12])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
