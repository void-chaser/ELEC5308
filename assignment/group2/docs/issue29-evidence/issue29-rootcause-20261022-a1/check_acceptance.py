"""Acceptance check for the issue #29 Webots run (offline, read only)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

run = Path(sys.argv[1])
trace = run / "webots" / "ego_trace.jsonl"
rows = [json.loads(line) for line in trace.open(encoding="utf-8") if line.strip()]
print("records", len(rows), "span", rows[0]["simulation_time_s"], rows[-1]["simulation_time_s"])

completions = [(r["simulation_time_s"], r["completion_feedback"]) for r in rows
               if r.get("completion_feedback")]
print("completion_feedback events:", len(completions))
for t, feedback in completions[:3]:
    print("  t=%.2f" % t, json.dumps(feedback)[:300])
    lateral = None
    for row in rows:
        if abs(row["simulation_time_s"] - t) < 0.06:
            lateral = row.get("lateral_offset_m")
            print("  lateral_offset_m at completion:", lateral,
                  "| active identity:", row.get("active_lane_change_identity"),
                  "| planner_state:", row.get("planner_state"))
            break

zero_stop = []
parked_signature = 0
for row in rows:
    limits = row.get("speed_limit_sources") or {}
    near = limits.get("obstacle_nearest")
    if near and limits.get("obstacles_mps") == 0.0:
        zero_stop.append((row["simulation_time_s"], near))
    if near and 4.4 <= float(near["distance_m"]) <= 9.0 and 0.5 <= float(near["lateral_bounds_m"][0]):
        parked_signature += 1
print("cycles with obstacles_mps == 0:", len(zero_stop))
for t, near in zero_stop[:3]:
    print("   t=%.2f" % t, near)

faults = [r["test_fault_injected"] for r in rows if r.get("test_fault_injected") is not None]
print("test_fault_injected non-null values:", faults[:3], "count", len(faults))
print("planner state timeline:", sorted({r.get("planner_state") for r in rows}))
print("lane_change phases:", sorted({r.get("lane_change_phase") for r in rows}))
final = rows[-1]
print("final:", "t=%.2f" % final["simulation_time_s"], "v=%.2f" % (final.get("ego_speed_mps") or 0.0),
      "lateral_offset_m=", final.get("lateral_offset_m"),
      "state=", final.get("planner_state"), final.get("lane_change_phase"))
print("cycles matching the parked-car signature (d 4.4-9.0, inner bound >= 0.5):", parked_signature)
