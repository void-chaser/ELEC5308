#!/usr/bin/env python3
"""Prepare one derived Webots world, meta and criteria entry per exit probe.

The accepted base world is examples/webots_demo/worlds/group2_vision_navigation_b4.wbt,
the normal demo world: it already contains the accepted B4 F1 secondary signal
head, so a probe is a *pose* variant of the formal world (only the ego
translation/rotation change).  A probe that declares extra_signal_heads still
checks those heads are present on an existing logical signal; the copied LEDs
keep the logical name, so the real city_traffic_lights controller drives them on
the same phase.  The generated world lives in the tracked world folder because
Webots resolves its textures, protos and plugins relative to the world file; the
manifest, layout and criteria are tracked separately.

Usage:
    python examples/webots_demo/tools/prepare_exit_probe_worlds.py
    python examples/webots_demo/tools/prepare_exit_probe_worlds.py \
      --config examples/webots_demo/config/junction_exit_selection_b4_probe.json \
      --probe probe_G_B4_exit_straight_f1 \
      --manifest docs/issue49-evidence/20261106-b4-f1/probe-worlds/probe_worlds_manifest.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parent
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (TOOLS, CONTROLLER):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from derive_junction_world import derive
from extract_traffic_light_layout import (
    build_layout,
    parse_world_heads,
)
from signal_head_overlay import SecondaryHead, insert_secondary_head

BASE = ROOT / "examples/webots_demo/worlds/group2_vision_navigation_b4.wbt"
CONFIG = ROOT / "examples/webots_demo/config/junction_exit_selection_v2.json"
BASE_LAYOUT = (
    ROOT / "examples/webots_demo/controllers/city_traffic_lights"
    / "traffic_light_positions.json"
)
#: The world must stay beside the city assets: Webots resolves the relative
#: textures, protos and plugins from the world file's own directory.  The
#: generated files are ignored by Git; the manifest and criteria are tracked.
DEFAULT_OUT = ROOT / "examples/webots_demo/worlds"


def _sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _selected(probes: list[dict], requested: list[str]) -> list[dict]:
    if not requested:
        return probes
    by_id = {str(probe.get("id")): probe for probe in probes}
    missing = [identity for identity in requested if identity not in by_id]
    if missing:
        raise SystemExit("probe(s) not in the configuration: " + ", ".join(missing))
    return [by_id[identity] for identity in requested]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--probe", action="append", default=[],
                        help="generate only this probe id (repeatable)")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--layout-dir", type=Path, default=None,
                        help="where an extra-head probe layout is written")
    parser.add_argument("--manifest", type=Path, default=None,
                        help="manifest path; defaults to the shared probe manifest")
    parser.add_argument("--criteria-out", type=Path, default=None,
                        help="criteria path; only written when all probes run")
    args = parser.parse_args(argv)
    config_path = args.config.resolve()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    probes = _selected(list(config.get("probes") or ()), args.probe)
    if args.probe and args.manifest is None:
        raise SystemExit("--manifest is required when --probe selects a subset")
    args.out.mkdir(parents=True, exist_ok=True)
    layout_dir = (args.layout_dir.resolve() if args.layout_dir
                  else ROOT / "docs/issue49-evidence/20261106-b4-f1/probe-worlds")
    scenarios = {}
    rows = []
    base_sha = None
    for probe in probes:
        identity = probe["id"]
        x, y, yaw = (float(value) for value in probe["start_pose"])
        world_text, meta = derive(BASE, x_m=x, y_m=y, yaw_rad=yaw,
                                  controller_argument="vision_navigation")
        heads = []
        for record in probe.get("extra_signal_heads") or ():
            head = SecondaryHead.from_config(
                str(record.get("logical_signal") or ""), record)
            world_text, inserted = insert_secondary_head(world_text, head)
            heads.append(inserted)
        world_path = args.out / f"group2_exit_probe_{identity}.wbt"
        meta_path = args.out / f"group2_exit_probe_{identity}.meta.json"
        raw = world_text.encode("utf-8")
        world_path.write_bytes(raw)
        base_sha = meta["base_world_sha256"]
        meta.update({
            "start_profile": identity,
            "derived_world": str(world_path.relative_to(ROOT)).replace("\\", "/"),
            "derived_world_sha256": _sha256(raw),
            "derived_world_text_sha256": _sha256(raw.replace(b"\r\n", b"\n")),
            "line_endings": "crlf",
            "probe_id": identity,
            "probe_connector_id": probe["connector_id"],
            "probe_start_lane_id": probe["start_lane_id"],
            "probe_goal_waypoint_id": probe["goal_waypoint_id"],
            "provenance": "generated by prepare_exit_probe_worlds.py",
        })
        if heads:
            layout = build_layout(
                json.loads(BASE_LAYOUT.read_text(encoding="utf-8")),
                parse_world_heads(world_path),
            )
            layout_dir.mkdir(parents=True, exist_ok=True)
            layout_path = layout_dir / f"traffic_light_positions_{identity}.json"
            layout_text = json.dumps(layout, indent=2) + "\n"
            layout_path.write_text(layout_text, encoding="utf-8", newline="\n")
            meta["extra_signal_heads"] = heads
            meta["traffic_light_layout"] = str(layout_path.relative_to(ROOT)).replace("\\", "/")
            meta["traffic_light_layout_sha256"] = _sha256(layout_text.encode("utf-8"))
            meta["signal_heads"] = {
                "logical_signals": len({
                    signal["name_prefix"]
                    for junction in layout["junctions"]
                    for signal in junction["signals"]}),
                "physical_heads": sum(
                    len(signal["heads"])
                    for junction in layout["junctions"]
                    for signal in junction["signals"]),
            }
        meta_path.write_text(json.dumps(meta, indent=2, sort_keys=True) + "\n",
                             encoding="utf-8", newline="\n")
        scenarios[identity] = {
            "destination_id": "PROBE:" + identity,
            "request_at_s": 4.0,
            "max_sim_s": 90.0,
        }
        row = {"id": identity,
               "world": str(world_path.relative_to(ROOT)).replace("\\", "/"),
               "world_sha256": meta["derived_world_sha256"],
               "start_profile": identity,
               "start_pose": probe["start_pose"],
               "connector_id": probe["connector_id"],
               "goal_waypoint_id": probe["goal_waypoint_id"]}
        if heads:
            row["extra_signal_heads"] = heads
            row["traffic_light_layout"] = meta["traffic_light_layout"]
            row["traffic_light_layout_sha256"] = meta["traffic_light_layout_sha256"]
            row["signal_heads"] = meta["signal_heads"]
        rows.append(row)
    manifest = {"schema": "junction_exit_probe_worlds/v1",
                "base_world": str(BASE.relative_to(ROOT)).replace("\\", "/"),
                "base_world_sha256": base_sha,
                "config": str(config_path.relative_to(ROOT)).replace("\\", "/"),
                "config_sha256": _sha256(config_path.read_bytes()),
                "probes": rows}
    if not args.probe:
        criteria = {
            "schema": "vision_navigation_probe_criteria/v1",
            "description": "Exit-selection probes: one released connector per junction.",
            "channels": ["objects", "lidar", "lights"],
            "speed_cap_mps": 5.0,
            "stopped_speed_mps": 0.05,
            "idle_seconds": 2.0,
            "scenarios": scenarios,
        }
        criteria_path = (args.criteria_out.resolve() if args.criteria_out else
                         ROOT / "docs/issue49-evidence/20261106-junction-exit/probe-worlds/exit_probe_criteria.json")
        criteria_path.write_text(json.dumps(criteria, indent=2, sort_keys=True) + "\n",
                                 encoding="utf-8", newline="\n")
        manifest["criteria"] = str(criteria_path.relative_to(ROOT)).replace("\\", "/")
    manifest_path = (args.manifest.resolve() if args.manifest else
                     ROOT / "docs/issue49-evidence/20261106-junction-exit/probe-worlds/probe_worlds_manifest.json")
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8", newline="\n")
    print(json.dumps(manifest, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())