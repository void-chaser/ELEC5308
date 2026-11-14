"""Independent summary of the Robot Window UI runs (no controller code)."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples/webots_demo/controllers/group2_demo"
sys.path.insert(0, str(CONTROLLER))
import junction_plan  # noqa: E402
import parking_destinations as pd  # noqa: E402

BASE = Path(__file__).resolve().parent
BAY_ID = "PARK_G_V_D_3_4_L_03"


def load(name):
    path = BASE / name / "frames.jsonl"
    rows = []
    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    pass
    return rows


def state(row):
    return row.get("vision_navigation") or {}


def requests(rows):
    seen = {}
    for row in rows:
        for request in (state(row).get("requests") or []):
            seen[request.get("request_id")] = request
    return list(seen.values())


def phases(rows):
    return sorted({row.get("driving_phase") for row in rows if row.get("driving_phase")})


def summarize(name):
    rows = load(name)
    last = rows[-1]
    vn = state(last)
    result = {
        "run": name,
        "frames": len(rows),
        "t_last": last.get("t"),
        "final_state": vn.get("state"),
        "final_phase": last.get("driving_phase"),
        "destination_id": vn.get("destination_id"),
        "requests": requests(rows),
        "phases": phases(rows),
        "final_speed_mps": last.get("speed_mps"),
        "final_pose": [last.get("x"), last.get("y"), last.get("heading_rad")],
        "parking_bay_id": vn.get("parking_bay_id"),
        "parking_phase": vn.get("parking_phase"),
        "stop_latched": vn.get("stop_latched"),
        "reason": vn.get("reason"),
    }
    if vn.get("destination_id") == BAY_ID:
        graph, _source, _sha = junction_plan.load_graph()
        bay = pd.load_bays(graph)[BAY_ID]
        body = pd.body_corners(float(last.get("x", 0.0)),
                               float(last.get("y", 0.0)),
                               float(last.get("heading_rad", 0.0)))
        result["body_inside_bay"] = pd.polygon_inside(body, bay.bay_polygon)
        result["position_error_m"] = round(math.hypot(
            float(last.get("x", 0.0)) - bay.bay_center[0],
            float(last.get("y", 0.0)) - bay.bay_center[1]), 4)
        result["heading_error_deg"] = round(abs(
            (math.degrees(float(last.get("heading_rad", 0.0)))
             - math.degrees(bay.bay_heading_rad) + 180.0) % 360.0 - 180.0), 3)
        result["clearances_m"] = {
            f"slot_{v.slot_index}": round(pd.polygon_distance(body, v.corners()), 4)
            for v in bay.parked_vehicles
        }
        result["accepted_ui_go"] = [
            r for r in result["requests"]
            if str(r.get("request_id", "")).startswith("ui-")
            and r.get("action") == "navigate" and r.get("accepted")
        ]
        result["ui_stop"] = [
            r for r in result["requests"]
            if str(r.get("request_id", "")).startswith("ui-")
            and r.get("action") == "stop" and r.get("accepted")
        ]
        result["ui_late_go_refused"] = [
            r for r in result["requests"]
            if str(r.get("request_id", "")).startswith("ui-")
            and r.get("action") == "navigate" and not r.get("accepted")
        ]
    return result


def main() -> int:
    runs = [name for name in ("ui-c2-right-01", "ui-parking-01",
                              "ui-parking-stop-01") if (BASE / name / "frames.jsonl").is_file()]
    summary = [summarize(name) for name in runs]
    (BASE / "ui_analysis.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
