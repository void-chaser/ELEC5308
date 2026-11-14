"""Derive the normal vision-navigation demo world from the accepted base world.

Base: examples/webots_demo/worlds/group2_road_only_test.wbt (same road,
markings, junctions, signals and parked vehicles as the production city world,
with the lane-change truth supervisor already removed and the ego on
G_V_C_1_2:F0 at y = -300).

Two things change:

* the ego's controller argument becomes the normal `vision_navigation` chain;
* the physical signal heads declared in
  examples/webots_demo/config/vision_navigation_signal_heads.json are inserted
  as copies of an existing logical signal (the accepted B4 F1 head).  A copy
  keeps its DEF and LED names, so the real city_traffic_lights controller drives
  both heads on one logical phase.

The generated files are versioned together:

* the derived world (examples/webots_demo/worlds/group2_vision_navigation_b4.wbt),
* its meta (base/derived hashes, the head declarations and the layout digest),
* the matcher layout
  (examples/webots_demo/controllers/city_traffic_lights/
   traffic_light_positions_vision_navigation.json), extracted from the new
  world with tools/extract_traffic_light_layout.py.

The production layout, the production worlds and every historical hash chain
stay untouched.  `check_world_metas.py` re-runs this generator and compares
the bytes.

Usage (from the repository root):

    python examples/webots_demo/tools/derive_vision_navigation_world.py
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from derive_integration_world import derive
from extract_traffic_light_layout import build_layout, parse_world_heads

WORLDS = ROOT / "examples/webots_demo/worlds"
BASE = WORLDS / "group2_road_only_test.wbt"
NAME = "group2_vision_navigation_b4"
HEADS_CONFIG = ROOT / "examples/webots_demo/config/vision_navigation_signal_heads.json"
BASE_LAYOUT = (ROOT / "examples/webots_demo/controllers/city_traffic_lights"
               / "traffic_light_positions.json")
LAYOUT = (ROOT / "examples/webots_demo/controllers/city_traffic_lights"
          / "traffic_light_positions_vision_navigation.json")


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def load_heads() -> tuple[list[dict], str]:
    raw = HEADS_CONFIG.read_bytes()
    config = json.loads(raw.decode("utf-8"))
    if config.get("schema") != "vision_navigation_signal_heads/v1":
        raise SystemExit("unexpected signal-head configuration schema")
    heads = list(config.get("extra_signal_heads") or ())
    if not heads:
        raise SystemExit("the signal-head configuration declares no heads")
    return heads, sha256(raw)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=BASE)
    parser.add_argument("--name", default=NAME)
    parser.add_argument("--heads", type=Path, default=HEADS_CONFIG)
    parser.add_argument("--layout", type=Path, default=LAYOUT)
    parser.add_argument("--check", action="store_true",
                        help="verify the current bytes instead of writing")
    args = parser.parse_args(argv)
    base = args.base.resolve()
    heads, heads_sha = load_heads() if args.heads == HEADS_CONFIG else (
        list(json.loads(args.heads.read_text(encoding="utf-8"))["extra_signal_heads"]),
        sha256(args.heads.read_bytes()))
    derived, meta = derive(base, controller_argument="vision_navigation",
                           obstacles=[], supervisor=None,
                           extra_signal_heads=heads)
    world_path = WORLDS / f"{args.name}.wbt"
    meta_path = WORLDS / f"{args.name}.meta.json"
    raw = derived.encode("utf-8")
    if args.check:
        problems = []
        if not world_path.is_file() or world_path.read_bytes() != raw:
            problems.append(f"{world_path.name} is not the generator output")
        if not meta_path.is_file():
            problems.append(f"{meta_path.name} is missing")
        if not args.layout.is_file():
            problems.append(f"{args.layout.name} is missing")
        print(json.dumps({"world": str(world_path.relative_to(ROOT)),
                          "sha256": sha256(raw), "problems": problems}, indent=2))
        return 0 if not problems else 1

    world_path.write_bytes(raw)
    layout = build_layout(json.loads(BASE_LAYOUT.read_text(encoding="utf-8")),
                          parse_world_heads(world_path))
    layout_text = json.dumps(layout, indent=2) + "\n"
    args.layout.write_text(layout_text, encoding="utf-8", newline="\n")
    meta.update({
        "derived_world": str(world_path.relative_to(ROOT)).replace("\\", "/"),
        "derived_world_text_sha256": sha256(raw.replace(b"\r\n", b"\n")),
        "line_endings": "crlf" if b"\r\n" in raw else "lf",
        "signal_heads_config": str(HEADS_CONFIG.relative_to(ROOT)).replace("\\", "/"),
        "signal_heads_config_sha256": heads_sha,
        "traffic_light_layout": str(args.layout.relative_to(ROOT)).replace("\\", "/"),
        "traffic_light_layout_sha256": sha256(layout_text.encode("utf-8")),
        "signal_heads": {
            "logical_signals": len({
                signal["name_prefix"]
                for junction in layout["junctions"] for signal in junction["signals"]}),
            "physical_heads": sum(
                len(signal["heads"])
                for junction in layout["junctions"] for signal in junction["signals"]),
        },
    })
    meta_path.write_text(json.dumps(meta, indent=2, sort_keys=True) + "\n",
                         encoding="utf-8", newline="\n")
    print(json.dumps({
        "world": meta["derived_world"],
        "sha256": meta["derived_world_sha256"],
        "base_sha256": meta["base_world_sha256"],
        "controller_argument": "vision_navigation",
        "extra_signal_heads": [head["head_id"] for head in meta["inserted_signal_heads"]],
        "layout": meta["traffic_light_layout"],
        "layout_sha256": meta["traffic_light_layout_sha256"],
        "signal_heads": meta["signal_heads"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
