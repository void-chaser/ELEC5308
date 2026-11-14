"""Create a one-shot read-only probe copy of the city world (issue #29, phase A1).

The committed world is never modified: this writes a separate copy next to it
(so that the ../textures/... relative references keep resolving) and the copy
is deleted again by run_camera_probe.py after the Webots process exits.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

def _repo_root(start: Path) -> Path:
    for candidate in (start, *start.parents):
        if (candidate / "pyproject.toml").is_file():
            return candidate
    raise SystemExit("repository root not found from %s" % start)


REPO = _repo_root(Path(__file__).resolve())
SOURCE = REPO / "examples/webots_demo/worlds/group2_city_demo.wbt"
TARGET = REPO / "examples/webots_demo/worlds/issue29_camera_probe.wbt"

# Exact r3c stop-cycle ego pose (docs/issue21-evidence/.../run-normal-F-left-r3c,
# ego_trace.jsonl at simulation_time_s = 32.37).
EGO_TRANSLATION = "  translation -154.85739400036223 -67.98754627479279 0.65"
EGO_ROTATION = "  rotation 0 0 1 1.723526697672968"

REPLACEMENTS = (
    # Freeze the ego at the measured stop pose and let the probe read the scene.
    ("  translation -301.68 -148.2 0.65", EGO_TRANSLATION + chr(10) + EGO_ROTATION),
    # The probe needs Supervisor access to the scene graph for the extrinsics.
    ('  controller "group2_demo"', '  controller "issue29_camera_probe"' + chr(10) + "  supervisor TRUE"),
    # Keep every other controller out of the run.
    ('  controller "lane_change_truth"', '  controller "<none>"'),
    ('  controller "city_traffic_lights"', '  controller "<none>"'),
)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    source_bytes = SOURCE.read_bytes()
    text = source_bytes.decode("utf-8")
    applied = []
    for old, new in REPLACEMENTS:
        count = text.count(old)
        if count != 1:
            raise SystemExit("pattern not unique (%d): %r" % (count, old))
        text = text.replace(old, new)
        applied.append({"old": old.strip(), "new": new.strip()})
    TARGET.write_text(text, encoding="utf-8", newline=chr(10))
    print(json.dumps({
        "source": str(SOURCE),
        "source_sha256": sha256(SOURCE),
        "target": str(TARGET),
        "target_sha256": sha256(TARGET),
        "replacements": applied,
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
