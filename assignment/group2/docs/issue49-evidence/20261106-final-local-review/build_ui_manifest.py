#!/usr/bin/env python3
"""Write the Robot Window session manifests from the recorded frames.

The manifests record what the session actually did: the UI requests the window
sent, their accepted/refused disposition, the final state and the screenshots.
They also hash the files that decided the behaviour, because this round's
workspace is intentionally uncommitted.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent

DECISION_FILES = [
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/vision_navigation_runtime.py",
    "examples/webots_demo/controllers/group2_demo/destination_routes.py",
    "examples/webots_demo/controllers/group2_demo/vision_road_route.py",
    "examples/webots_demo/controllers/group2_demo/connector_geometry.py",
    "examples/webots_demo/controllers/group2_demo/junction_plan.py",
    "examples/webots_demo/tools/route_cost_model.py",
    "examples/webots_demo/waypoints/vision_navigation_coverage.json",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
    "examples/webots_demo/worlds/group2_vision_navigation.wbt",
]


def sha256(path: Path) -> dict:
    raw = path.read_bytes()
    return {"path": str(path.relative_to(ROOT)).replace("\\", "/"),
            "sha256": hashlib.sha256(raw).hexdigest(), "bytes": len(raw)}


def frames(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8",
                                                      errors="replace").splitlines()
            if line.strip()]


def session(session_id: str, run_id: str, screenshots: list[dict]) -> dict:
    record = frames(HERE / session_id / "frames.jsonl")
    last = record[-1]
    state = last.get("vision_navigation") or {}
    requests = state.get("requests") or []
    stopped = next((row.get("t") for row in record
                    if (row.get("vision_navigation") or {}).get("state") == "STOPPED"),
                   None)
    after_stop = [row for row in record
                  if stopped is not None and float(row.get("t") or 0) >= float(stopped)]
    return {
        "schema": "issue49_robot_window_session/v2",
        "session": session_id,
        "run_id": run_id,
        "launcher": "docs/issue49-evidence/20261106-final-local-review/launch_ui_realtime.py",
        "mode": "normal vision_navigation entry, GUI, --mode=realtime",
        "request_source": "Robot Window buttons only (ui-* request ids)",
        "frames": len(record),
        "t_first": record[0].get("t"),
        "t_last": last.get("t"),
        "final_state": state.get("state"),
        "final_phase": state.get("phase"),
        "final_x": last.get("x"),
        "final_y": last.get("y"),
        "final_heading_rad": last.get("heading_rad"),
        "requests": requests,
        "first_stopped_t": stopped,
        "max_speed_after_stop_mps": (None if not after_stop else
                                     max(float(row.get("speed_mps") or 0.0)
                                         for row in after_stop)),
        "screenshots": screenshots,
        "files": [sha256(ROOT / relative) for relative in DECISION_FILES],
        "workspace_note": ("The workspace is intentionally uncommitted this round; "
                           "source_clean is not claimed."),
    }


def main() -> int:
    sessions = [
        session("ui-d10-01", "ui-final-d10-01", [
            {"file": "01-main-11-map.png",
             "shows": "fixed S and 11 exit markers before GO"},
            {"file": "02-d10-selected.png",
             "shows": "D10 selected in the main menu"},
            {"file": "03-d10-go-route.png",
             "shows": "GO accepted; planned route drawn"},
            {"file": "04-d10-parked.png",
             "shows": "PARKED / PARK_COMPLETE in PARK_G_H_4_A_B_R_04"},
        ]),
        session("ui-stop-01", "ui-final-stop-01", [
            {"file": "01-d10-go-accepted.png",
             "shows": "GO accepted; DRIVING on the D10 route"},
            {"file": "02-stop-during-drive.png",
             "shows": "STOP accepted while moving; STOPPED / operator_stop"},
            {"file": "03-late-go-refused.png",
             "shows": "GO pressed again; refused, still STOPPED"},
        ]),
    ]
    (HERE / "ui_manifest.json").write_text(
        json.dumps({"schema": "issue49_ui_manifest/v2", "sessions": sessions},
                   indent=2) + "\n", encoding="utf-8")
    for item in sessions:
        print(item["session"], item["final_state"], item["final_phase"],
              [request.get("request_id") for request in item["requests"]])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
