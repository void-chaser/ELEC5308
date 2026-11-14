"""Create the diagnostic worlds for the issue-#49 lateral-bias investigation.

1. camera probe world: base road-only world + DEF PROBE_CAMERA + camera_probe_supervisor +
   road_only_still ego controller. Used once to measure the real camera mount.
2. six static worlds: centre/left/right offset at two longitudinal positions, with the ego
   controller replaced by road_only_still. No Supervisor is added there.

The worlds are written beside the base world so Webots resolves the world's relative resources
from the same directory. Their SHA-256 and the changed lines are recorded in a manifest.
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
BASE = ROOT / "examples/webots_demo/worlds/group2_road_only_test.wbt"
WORLDS = ROOT / "examples/webots_demo/worlds"
OUT = ROOT / "docs/issue49-evidence/20261105-offset-diagnosis/worlds"
SUPERVISOR_BLOCK = """

Robot {
  name "camera_probe_supervisor"
  controller "camera_probe_supervisor"
  supervisor TRUE
}
"""


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def replace_once(text: str, old: str, new: str) -> str:
    count = text.count(old)
    if count != 1:
        raise ValueError(f"expected one occurrence, found {count}: {old!r}")
    return text.replace(old, new, 1)


def set_ego_pose(text: str, x: float, y: float) -> tuple[str, list[str]]:
    lines = text.splitlines(keepends=True)
    ego = [i for i, line in enumerate(lines) if line.strip() == "DEF EGO_GROUP2_RED_CAR BmwX5 {"]
    if len(ego) != 1:
        raise ValueError(f"expected one ego block, found {len(ego)}")
    changed = []
    for i in range(ego[0] + 1, min(ego[0] + 30, len(lines))):
        match = re.match(r"^(\s*)translation\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)\s+(-?[0-9.eE+]+)(\s*)$",
                         lines[i].rstrip("\r\n"))
        if match:
            old = lines[i]
            ending = "\r\n" if old.endswith("\r\n") else "\n"
            lines[i] = f"{match.group(1)}translation {x!r} {y!r} {match.group(4)}{ending}"
            changed.append({"line": i + 1, "from": old.rstrip("\r\n"), "to": lines[i].rstrip("\r\n")})
            return "".join(lines), changed
    raise ValueError("ego translation line not found")


def main() -> int:
    base = BASE.read_bytes()
    text = base.decode("utf-8")
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {"schema": "offset_diagnosis_worlds/v1", "base_world": str(BASE),
                "base_sha256": sha256(base), "worlds": []}

    # Camera-probe world (default pose, plus Supervisor and camera DEF).
    probe = replace_once(text, '  controller "group2_demo"', '  controller "road_only_still"')
    ego_start = probe.index("DEF EGO_GROUP2_RED_CAR BmwX5 {")
    slot = probe.index("  sensorsSlotTop [", ego_start)
    camera = probe.index("    Camera {", slot)
    probe = probe[:camera] + "    DEF PROBE_CAMERA Camera {" + probe[camera + len("    Camera {"):]
    probe = probe.rstrip() + SUPERVISOR_BLOCK
    probe_path = WORLDS / "group2_road_only_camera_probe.wbt"
    probe_path.write_bytes(probe.encode("utf-8"))
    manifest["worlds"].append({
        "role": "camera_mount_probe",
        "path": str(probe_path.relative_to(ROOT)).replace("\\", "/"),
        "sha256": sha256(probe.encode("utf-8")),
        "changes": ["controller -> road_only_still", "DEF PROBE_CAMERA added",
                    "camera_probe_supervisor appended"],
    })

    # Six static pose worlds.
    for x, label in ((-1.75, "centre"), (-2.25, "left"), (-1.25, "right")):
        for y in (-300.0, -280.0):
            posed, changed = set_ego_pose(text, x, y)
            posed = replace_once(posed, '  controller "group2_demo"', '  controller "road_only_still"')
            name = f"group2_road_only_still_{label}_y{int(abs(y))}.wbt"
            path = WORLDS / name
            path.write_bytes(posed.encode("utf-8"))
            manifest["worlds"].append({
                "role": "static_perception",
                "label": label,
                "path": str(path.relative_to(ROOT)).replace("\\", "/"),
                "sha256": sha256(posed.encode("utf-8")),
                "ego_x_m": x,
                "ego_y_m": y,
                "expected_lateral_error_m": -1.75 - x,
                "changes": changed + ["controller -> road_only_still"],
            })

    # Held-out validation poses: lateral interpolation and a third longitudinal position.
    for x, label in ((-2.0, "val_left25"), (-1.5, "val_right25"), (-1.75, "val_centre")):
        posed, changed = set_ego_pose(text, x, -260.0)
        posed = replace_once(posed, '  controller "group2_demo"', '  controller "road_only_still"')
        name = f"group2_road_only_still_{label}_y260.wbt"
        path = WORLDS / name
        path.write_bytes(posed.encode("utf-8"))
        manifest["worlds"].append({
            "role": "static_perception_validation",
            "label": label,
            "path": str(path.relative_to(ROOT)).replace("\\", "/"),
            "sha256": sha256(posed.encode("utf-8")),
            "ego_x_m": x,
            "ego_y_m": -260.0,
            "expected_lateral_error_m": -1.75 - x,
            "changes": changed + ["controller -> road_only_still"],
        })

    (OUT / "worlds_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n",
                                              encoding="utf-8")
    print(json.dumps(manifest, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
