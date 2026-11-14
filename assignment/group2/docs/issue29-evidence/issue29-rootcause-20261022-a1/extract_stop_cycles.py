"""Read-only extraction of the r3c stop cycles (issue #29, phase A).

Prints the planner/perception state at the three stop cycles of
docs/issue21-evidence/serial-round-20261022-r3a/run-normal-F-left-r3c.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

TRACE = Path(
    "docs/issue21-evidence/serial-round-20261022-r3a/"
    "run-normal-F-left-r3c/webots/ego_trace.jsonl"
)

KEYS = [
    "simulation_time_s", "ego_speed_mps", "ego_position_xy_m", "ego_heading_rad",
    "target_speed_mps", "planned_path_timestamp_s", "planner_state",
    "lane_change_phase", "final_gate_reason", "builder_denial_reason",
    "emergency_stop", "front_gap_m", "front_actor", "front_ttc_s",
    "speed_limit_sources", "lateral_offset_m", "completion_feedback",
    "active_lane_change_identity", "frozen_world_path_m",
    "target_lane_obstacle_source", "brake", "throttle", "steering",
    "missing_actor_ids", "unregistered_actor_ids", "actor_ids",
]


def load(path: Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def main() -> int:
    rows = load(TRACE)
    print(f"records={len(rows)} span={rows[0]['simulation_time_s']}..{rows[-1]['simulation_time_s']}")

    # first time speed reaches zero after t=20 and stays near zero
    lo, hi = (float(x) for x in (sys.argv[1], sys.argv[2])) if len(sys.argv) > 2 else (30.0, 37.0)
    prev = None
    for row in rows:
        t = row["simulation_time_s"]
        if not lo <= t <= hi:
            continue
        # print only when something material changes (or every 0.25 s)
        sig = (
            round(row.get("target_speed_mps") or -1, 2),
            round(row.get("ego_speed_mps") or 0, 2),
            row.get("planner_state"),
            row.get("lane_change_phase"),
            row.get("final_gate_reason"),
            row.get("builder_denial_reason"),
        )
        if prev is not None and sig == prev and abs((t % 0.5)) > 0.06:
            continue
        prev = sig
        print("--- t=%.2f" % t)
        for key in KEYS:
            value = row.get(key)
            if key == "speed_limit_sources" and value:
                value = {k: v for k, v in value.items()}
            if key == "speed_limit_sources" and not value:
                continue
            if value is None:
                continue
            print(f"    {key}={value}")
        path = row.get("planned_local_path_m")
        if path:
            print(f"    planned_path(len={len(path)}) first={path[0]} last={path[-1]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
