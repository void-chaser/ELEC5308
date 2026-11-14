"""Bind the candidate, its driving files and the run results into one record.

Usage:
    python build_hashes.py --root <repo> --out hashes.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

FILES = [
    "examples/webots_demo/worlds/group2_vision_navigation_b4.wbt",
    "examples/webots_demo/worlds/group2_vision_navigation_b4.meta.json",
    "examples/webots_demo/config/vision_navigation_signal_heads.json",
    "examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions_vision_navigation.json",
    "examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions.json",
    "examples/webots_demo/controllers/city_traffic_lights/city_traffic_lights.py",
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/vision_navigation_config.py",
    "examples/webots_demo/controllers/group2_demo/vision_navigation_runtime.py",
    "examples/webots_demo/controllers/group2_demo/sign_association.py",
    "examples/webots_demo/controllers/group2_demo/speed_control.py",
    "examples/webots_demo/controllers/group2_demo/junction_config.py",
    "examples/webots_demo/controllers/group2_demo/junction_policy.py",
    "examples/webots_demo/controllers/group2_demo/start_profiles.py",
    "examples/webots_demo/controllers/group2_demo/telemetry_dashboard.py",
    "examples/webots_demo/tools/launch_vision_navigation.py",
    "examples/webots_demo/tools/derive_vision_navigation_world.py",
    "examples/webots_demo/tools/prepare_exit_probe_worlds.py",
    "examples/webots_demo/tools/run_vision_navigation_acceptance.py",
    "examples/webots_demo/tools/analyze_speed_limit_run.py",
    "examples/webots_demo/tools/analyze_vision_navigation_run.py",
    "examples/webots_demo/scenarios/vision_navigation_dynamic_speed.json",
    "examples/webots_demo/scenarios/vision_navigation_main11_dynamic.json",
    "src/group2_autonomy/planning/basic_planner.py",
    "src/group2_autonomy/perception/traffic_sign_model.py",
    "data/gtsrb/traffic_sign_cnn.pt",
    "checkpoints/road_perception/inference_fp32.pt",
]


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    root = args.root.resolve()
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=root, check=True,
                            capture_output=True, text=True).stdout.strip()
    files = {relative: sha256(root / relative) for relative in FILES}
    summary = {}
    candidates = list(args.out.parent.glob("*/run_result.json"))
    candidates += list(args.out.parent.glob("dyn-matrix/*/run_result.json"))
    for run_dir in sorted(candidates):
        result = json.loads(run_dir.read_text(encoding="utf-8"))
        summary[run_dir.parent.name] = {
            "passed": result.get("passed"),
            "monitor_reason": result.get("monitor_reason"),
            "t_last": result.get("t_last"),
            "wall_duration_s": result.get("wall_duration_s"),
            "source_unchanged": result.get("source_unchanged"),
        }
    payload = {"candidate": commit, "files": files, "runs": summary}
    args.out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n",
                        encoding="utf-8")
    print(json.dumps({"candidate": commit, "files": len(files),
                      "runs": len(summary)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
