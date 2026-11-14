"""Derive the Issue #49 item-5 scene catalogue from the accepted worlds.

Every world keeps the production road, markings, junctions, signals and ego pose;
only the mode argument, obstacle nodes and (for the release scenes) the
scene-arrangement Supervisor are added. The catalogue is fixed here so a run
record can be reproduced byte-for-byte.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from derive_integration_world import derive

ROOT = Path(__file__).resolve().parents[3]
WORLDS = ROOT / "examples/webots_demo/worlds"
ROAD_ONLY_BASE = WORLDS / "group2_road_only_test.wbt"
JUNCTION_BASE = WORLDS / "group2_junction_f0.wbt"

OBSTACLE_PATH_Y_M = -270.0
OBSTACLE_ADJACENT_X_M = -5.25
OBSTACLE_CONNECTOR_Y_M = -150.0
OBSTACLE_COMBINED_Y_M = -200.0
OBSTACLE_EXIT_Y_M = -95.0

#: The bytes the acceptance runs actually exercised.  Those runs used a
#: base checkout with CRLF and inserted block lines written with a bare LF, so
#: each file was mixed.  The previous digest and the exact bare-LF line numbers
#: are kept here; the current contract is all-CRLF and the old digest is
#: reconstructed by converting only these lines back to LF.
MIGRATIONS = {
    "group2_item5_obstacle_path": {
        "previous_derived_world_sha256":
            "0f9b057d90fa155003600e778f5a2b8a9c0500ff34c6734f7ba1c80f16b6678f",
        "previous_bare_lf_lines": list(range(9116, 9122)),
    },
    "group2_item5_obstacle_adjacent": {
        "previous_derived_world_sha256":
            "c5c7cec98b9f95cb2dfced0bf682d67011477eb04a11a0cc98ee268b8fb2e8e2",
        "previous_bare_lf_lines": list(range(9116, 9122)),
    },
    "group2_item5_obstacle_connector": {
        "previous_derived_world_sha256":
            "2aa616125c41695a78c848bc9da632638fc65473cca0e1a0c508fb42074da1eb",
        "previous_bare_lf_lines": list(range(9116, 9122)),
    },
    "group2_item5_obstacle_release": {
        "previous_derived_world_sha256":
            "ea0c149cc74a83773acd978831287945ba10ec0e7fdaeac2cc230cca746eb051",
        "previous_bare_lf_lines": list(range(9116, 9135)),
    },
    "group2_item5_combined_single": {
        "previous_derived_world_sha256":
            "85b891b5e2cfd29e7f790aa25cb8db8c2c7e3d7a359afe5f10a467f5e65f13c5",
        "previous_bare_lf_lines": list(range(9116, 9135)),
    },
    "group2_item5_combined_two_junction": {
        "previous_derived_world_sha256":
            "1826acdac211c4f90ffab4b602e516470f650f7e016e1393fcc26bf7eb66527a",
        "previous_bare_lf_lines": list(range(9116, 9135)),
    },
}

#: The historical manifest (item5_worlds_manifest.json) records the mixed-byte
#: digests of the runs that were actually executed.  It is preserved unchanged.
#: This generator writes the current all-CRLF contract to a separate manifest.
CURRENT_MANIFEST = "item5_worlds_manifest_v2.json"

#: name -> (base, controller argument, obstacles, supervisor)
CATALOGUE = {
    "group2_item5_obstacle_path": (
        ROAD_ONLY_BASE, "road_only_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": -1.75, "y_m": OBSTACLE_PATH_Y_M,
          "yaw_rad": 1.5707963267948966}],
        None,
    ),
    "group2_item5_obstacle_adjacent": (
        ROAD_ONLY_BASE, "road_only_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": OBSTACLE_ADJACENT_X_M,
          "y_m": OBSTACLE_PATH_Y_M, "yaw_rad": 1.5707963267948966}],
        None,
    ),
    "group2_item5_obstacle_connector": (
        JUNCTION_BASE, "junction_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": -1.75, "y_m": OBSTACLE_CONNECTOR_Y_M,
          "yaw_rad": 1.5707963267948966}],
        None,
    ),
    "group2_item5_obstacle_release": (
        ROAD_ONLY_BASE, "road_only_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": -1.75, "y_m": OBSTACLE_PATH_Y_M,
          "yaw_rad": 1.5707963267948966}],
        {"release_def": "INTEGRATION_OBSTACLE", "release_at_s": 12.0,
         "release_translation": (-40.0, OBSTACLE_PATH_Y_M, 0.4)},
    ),
    "group2_item5_combined_single": (
        JUNCTION_BASE, "junction_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": -1.75, "y_m": OBSTACLE_COMBINED_Y_M,
          "yaw_rad": 1.5707963267948966}],
        {"release_def": "INTEGRATION_OBSTACLE", "release_at_s": 50.0,
         "release_translation": (-40.0, OBSTACLE_COMBINED_Y_M, 0.4)},
    ),
    "group2_item5_combined_two_junction": (
        JUNCTION_BASE, "junction_test",
        [{"name": "INTEGRATION_OBSTACLE", "x_m": -1.75, "y_m": OBSTACLE_EXIT_Y_M,
          "yaw_rad": 1.5707963267948966}],
        {"release_def": "INTEGRATION_OBSTACLE", "release_at_s": 50.0,
         "release_translation": (-40.0, OBSTACLE_EXIT_Y_M, 0.4)},
    ),
}


def main() -> int:
    manifest = {}
    for name, (base, argument, obstacles, supervisor) in CATALOGUE.items():
        derived, meta = derive(base, controller_argument=argument,
                               obstacles=obstacles, supervisor=supervisor)
        world_path = WORLDS / f"{name}.wbt"
        meta_path = WORLDS / f"{name}.meta.json"
        raw = derived.encode("utf-8")
        world_path.write_bytes(raw)
        text_sha256 = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
        migration = MIGRATIONS[name]
        ordered = {}
        for key, value in meta.items():
            ordered[key] = value
            if key == "derived_world_sha256":
                ordered["derived_world_text_sha256"] = text_sha256
                ordered["previous_derived_world_sha256"] = (
                    migration["previous_derived_world_sha256"])
                ordered["line_endings"] = "crlf"
                ordered["previous_line_endings"] = (
                    "crlf except the inserted scene lines, which ended with a bare lf")
                ordered["previous_bare_lf_lines"] = migration["previous_bare_lf_lines"]
                ordered["line_ending_note"] = (
                    "The world text is unchanged. The previous file wrote the "
                    "inserted scene block with LF line endings, so its bytes and "
                    "sha256 depended on how the edit was made. Converting exactly "
                    "the listed lines back to LF reproduces the previous digest.")
        ordered["derived_world"] = str(world_path.relative_to(ROOT)).replace("\\", "/")
        meta_path.write_text(json.dumps(ordered, indent=2) + "\n", encoding="utf-8")
        manifest[name] = {
            "base_world_sha256": meta["base_world_sha256"],
            "derived_world_sha256": meta["derived_world_sha256"],
            "derived_world_text_sha256": text_sha256,
            "previous_derived_world_sha256": (
                migration["previous_derived_world_sha256"]),
            "previous_bare_lf_lines": migration["previous_bare_lf_lines"],
            "line_endings": "crlf",
            "controller_argument": argument,
            "obstacles": obstacles,
            "supervisor": supervisor,
        }
        print(f"{name}: {meta['derived_world_sha256'][:16]} {argument} "
              f"obstacles={len(obstacles)} supervisor={supervisor is not None}")
    (WORLDS / CURRENT_MANIFEST).write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
