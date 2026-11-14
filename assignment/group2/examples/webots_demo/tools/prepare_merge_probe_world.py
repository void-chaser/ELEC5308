#!/usr/bin/env python3
"""Build one B3 merge-yield world with a sibling-lane vehicle and a release."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parent
for _path in (TOOLS,):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from derive_integration_world import derive

BASE = ROOT / "examples/webots_demo/worlds/group2_road_only_test.wbt"
OUT = ROOT / "examples/webots_demo/worlds/group2_exit_merge_B3_obstacle.wbt"
META = ROOT / "examples/webots_demo/worlds/group2_exit_merge_B3_obstacle.meta.json"
CRITERIA = ROOT / "docs/issue49-evidence/20261106-junction-exit/probe-worlds/merge_probe_criteria.json"
EGO_HEADER = "DEF EGO_GROUP2_RED_CAR BmwX5 {"
TRANSLATION_RE = re.compile(
    r"^(\s*)translation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)(\s*)$")
ROTATION_RE = re.compile(
    r"^(\s*)rotation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+"
    r"(-?[0-9.eE+]+)(\s*)$")


def _body(line: str) -> tuple[str, str]:
    if line.endswith("\r\n"):
        return line[:-2], "\r\n"
    if line.endswith("\n"):
        return line[:-1], "\n"
    return line, ""


def set_pose(text: str, x: float, y: float, yaw: float) -> str:
    lines = text.splitlines(keepends=True)
    starts = [i for i, line in enumerate(lines) if line.rstrip("\r\n") == EGO_HEADER]
    if len(starts) != 1:
        raise ValueError("expected one ego block")
    translation = rotation = None
    for index in range(starts[0] + 1, min(starts[0] + 40, len(lines))):
        body, _ = _body(lines[index])
        if translation is None and TRANSLATION_RE.match(body):
            translation = index
        elif rotation is None and ROTATION_RE.match(body):
            rotation = index
    if translation is None or rotation is None:
        raise ValueError("ego pose lines missing")
    t_body, t_end = _body(lines[translation])
    r_body, r_end = _body(lines[rotation])
    tm = TRANSLATION_RE.match(t_body)
    rm = ROTATION_RE.match(r_body)
    assert tm is not None and rm is not None
    lines[translation] = f"{tm.group(1)}translation {x!r} {y!r} {tm.group(4)}{t_end}"
    lines[rotation] = f"{rm.group(1)}rotation 0 0 1 {yaw!r}{r_end}"
    return "".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, default=-144.75)
    parser.add_argument("--y", type=float, default=58.6571)
    parser.add_argument("--yaw", type=float, default=-math.pi / 2)
    parser.add_argument("--obstacle-x", type=float, default=-141.25)
    parser.add_argument("--obstacle-y", type=float, default=20.0)
    parser.add_argument("--release-at", type=float, default=25.0)
    args = parser.parse_args(argv)
    obstacle = {
        "name": "MERGE_SIBLING",
        "x_m": args.obstacle_x,
        "y_m": args.obstacle_y,
        "yaw_rad": -math.pi / 2,
    }
    supervisor = {
        "release_def": "MERGE_SIBLING",
        "release_at_s": args.release_at,
        "release_translation": (100.0, 100.0, 0.4),
    }
    text, meta = derive(BASE, controller_argument="vision_navigation",
                        obstacles=[obstacle], supervisor=supervisor)
    text = set_pose(text, args.x, args.y, args.yaw)
    payload = text.encode("utf-8")
    OUT.write_bytes(payload)
    meta["derived_world_sha256"] = hashlib.sha256(payload).hexdigest()
    meta.update({
        "schema": "derived_world/v1",
        "start_profile": "probe_G_B3_exit_left",
        "derived_world": str(OUT.relative_to(ROOT)).replace("\\", "/"),
        "merge_probe": {
            "connector_id": "G_B3:X09324864",
            "sibling_entry_lane": "G_V_B_3_4:B2",
            "obstacle": obstacle,
            "release_at_s": args.release_at,
            "release_translation": [100.0, 100.0, 0.4],
        },
    })
    META.write_text(json.dumps(meta, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    criteria = {
        "schema": "vision_navigation_probe_criteria/v1",
        "channels": ["objects", "lidar", "lights"],
        "speed_cap_mps": 5.0,
        "stopped_speed_mps": 0.05,
        "idle_seconds": 2.0,
        "scenarios": {
            "merge_b3_obstacle": {
                "destination_id": "PROBE:probe_G_B3_exit_left",
                "request_at_s": 4.0,
                "max_sim_s": 120.0,
            }
        },
    }
    CRITERIA.parent.mkdir(parents=True, exist_ok=True)
    CRITERIA.write_text(json.dumps(criteria, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({"world": str(OUT.relative_to(ROOT)), "meta": str(META.relative_to(ROOT)),
                      "criteria": str(CRITERIA.relative_to(ROOT)),
                      "derived_world_sha256": meta["derived_world_sha256"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
