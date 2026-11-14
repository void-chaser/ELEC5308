#!/usr/bin/env python3
"""Create the versioned B4 F1 acceptance configuration.

The production exit-selection configuration is frozen: historical runs bind its
SHA-256.  The B4 F1 observation fix is an acceptance-only derived world and must
not re-hash the production scene or the main menu graph.  This tool copies the
frozen configuration, adds the B4 F1 straight probe and the visible secondary
head declaration, and writes a separate configuration file.  Only the B4
acceptance runner selects it, through GROUP2_EXIT_SELECTION_CONFIG; the normal
launcher strips that variable, so the production graph is never changed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "examples/webots_demo/config/junction_exit_selection_v2.json"
OUT = ROOT / "examples/webots_demo/config/junction_exit_selection_b4_probe.json"

PROBE = {
    "id": "probe_G_B4_exit_straight_f1",
    "junction_id": "G_B4",
    "release_id": "B4_F1_to_F1",
    "connector_id": "G_B4:C00063",
    "start_lane_id": "G_H_4_A_B:F1",
    "start_road_id": "G_H_4_A_B",
    "start_waypoint_id": "G_H_4_A_B:F1:00031",
    "start_offset_before_lane_end_m": 35.0,
    "start_pose": [-208.4419, 155.25, 0.0],
    "goal_lane_id": "G_H_4_B_C:F1",
    "goal_offset_after_lane_start_m": 25.0,
    "goal_waypoint_id": "G_H_4_B_C:F1:00009",
    "extra_signal_heads": [
        {
            "logical_signal": "TL_B4_W",
            "head_suffix": "(1)",
            "position": [-172.038, 150.0, 0.158],
            "facing_rad": -3.14159,
            "reason": (
                "Far-side repeater on the B4 west approach centreline, inside "
                "the camera field from the F1 stop pose. It keeps the TL_B4_W "
                "DEF and LED names, so the real city controller drives it on "
                "the same logical phase."
            ),
        }
    ],
}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=BASE)
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args(argv)
    base_raw = args.base.read_bytes()
    config = json.loads(base_raw.decode("utf-8"))
    probes = [probe for probe in config.get("probes", ())
              if probe.get("id") != PROBE["id"]]
    probes.append(json.loads(json.dumps(PROBE)))
    config["probes"] = probes
    config["base_config"] = str(args.base.resolve().relative_to(ROOT)).replace("\\", "/")
    config["base_config_sha256"] = hashlib.sha256(base_raw).hexdigest()
    config["acceptance_only"] = (
        "B4 F1 observed-red acceptance; never selected by the normal launcher")
    args.out.write_text(json.dumps(config, indent=2) + "\n",
                        encoding="utf-8", newline="\n")
    print(json.dumps({
        "out": str(args.out.relative_to(ROOT)).replace("\\", "/"),
        "sha256": hashlib.sha256(args.out.read_bytes()).hexdigest(),
        "probe": PROBE["id"],
        "probes": len(probes),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
