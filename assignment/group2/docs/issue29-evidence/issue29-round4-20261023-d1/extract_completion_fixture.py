"""Extract the round-4 trace-contract fixture from the real round-3 trace.

The fixture keeps four real rows of the no_permission_runtime_deny run
(phase4-issue21-deny) plus the two real lane records of the waypoint graph the
analyzer needs to measure the body clearance. Bulk fields that the analyzer
never reads (the 180-beam lidar scan, the visual band samples) are dropped to
keep the fixture reviewable; nothing else is edited, so the fixture is the
recording, not a reconstruction.
"""
from __future__ import annotations

import json
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[3]
TRACE = (ROOT / "docs" / "issue29-evidence" / "issue29-round3-20261023-c1"
         / "phase4-issue21-deny" / "webots" / "ego_trace.jsonl")
GRAPH = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
OUT = ROOT / "tests" / "unit" / "fixtures" / "issue29_round4_completion_rows.json"

DROP = ("lidar_scan", "visual_band_samples")


def main() -> int:
    rows = []
    accepted = None
    completion = None
    denied_window = []
    with TRACE.open(encoding="utf-8") as handle:
        for line in handle:
            row = json.loads(line)
            result = row.get("final_gate_result")
            time_s = row.get("simulation_time_s")
            if result == "accepted" and accepted is None:
                accepted = row
            if (result == "denied" and time_s < 6.5
                    and (not denied_window or time_s - denied_window[0]["simulation_time_s"] >= 0.2)
                    and len(denied_window) < 2):
                denied_window.append(row)
            if row.get("final_gate_reason") == "change_completed_progress_feedback_pending":
                completion = row
    if accepted is None or completion is None or len(denied_window) != 2:
        raise SystemExit("the expected rows are missing from the round-3 trace")
    for row in [*denied_window, accepted, completion]:
        for key in DROP:
            row.pop(key, None)
        rows.append(row)
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    lanes = {lane_id: graph["lanes"][lane_id] for lane_id in ("G_V_B_2_3:F0", "G_V_B_2_3:F1")}
    waypoint_ids = sorted({item for lane in lanes.values() for item in lane["waypoint_ids"]})
    fixture = {
        "note": ("Real trace rows of docs/issue29-evidence/issue29-round3-20261023-c1/"
                 "phase4-issue21-deny/webots/ego_trace.jsonl: two denials of the runtime "
                 "deny window, the acceptance of the same edge and the completion "
                 "handshake row at t=33.67. Only lidar_scan / visual_band_samples were "
                 "removed; the lane records are the real ones from "
                 "group2_city_navigation_waypoints.json."),
        "source_trace": str(TRACE.relative_to(ROOT)).replace("\\", "/"),
        "rows": rows,
        "graph": {
            "lanes": lanes,
            "waypoints": {key: graph["waypoints"][key] for key in waypoint_ids},
        },
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(fixture, indent=1, ensure_ascii=False) + "\n",
                   encoding="utf-8", newline="\n")
    print(json.dumps({
        "out": str(OUT),
        "bytes": OUT.stat().st_size,
        "rows": [{"t": row["simulation_time_s"], "result": row["final_gate_result"],
                  "reason": row["final_gate_reason"]} for row in rows],
        "graph_lane_waypoints": {key: len(lane["waypoint_ids"]) for key, lane in lanes.items()},
    }, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
