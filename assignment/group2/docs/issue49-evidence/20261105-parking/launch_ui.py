"""Launch the normal-entry GUI with a frame trace (UI acceptance only).

Uses the normal launcher environment, then adds only the existing, default-off
frame trace and crash-log variables. It never sets GROUP2_VISION_NAV_REQUEST, so
the only requests that reach the controller are the Robot Window actions.
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(r"D:/Projects/ELEC5308_Assignment2/26-S2-Assignment2-Group2")
sys.path.insert(0, str(ROOT / "examples/webots_demo/tools"))
import launch_vision_navigation as launcher  # noqa: E402

run_id = sys.argv[1]
output = Path(sys.argv[2])
output.mkdir(parents=True, exist_ok=True)
environment = launcher.build_environment()
environment.pop("GROUP2_VISION_NAV_REQUEST", None)
environment["GROUP2_FRAME_TRACE"] = str((output / "frames.jsonl").resolve())
environment["GROUP2_CRASH_LOG"] = str((output / "controller_crash.log").resolve())
environment["LANE_CHANGE_RUN_ID"] = run_id
command = [
    str(launcher.DEFAULT_WEBOTS),
    str(ROOT / "examples/webots_demo/worlds/group2_vision_navigation.wbt"),
]
print("[ui-run]", run_id, "->", output, flush=True)
sys.exit(subprocess.call(command, cwd=str(ROOT), env=environment))
