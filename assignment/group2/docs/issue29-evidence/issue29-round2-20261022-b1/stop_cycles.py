"""Where are the emergency-stop cycles, and does any coincide with a manoeuvre?"""
from __future__ import annotations

import json
import sys
from itertools import groupby
from pathlib import Path

run = Path(sys.argv[1]) / "webots" / "ego_trace.jsonl"
rows = [json.loads(line) for line in run.open(encoding="utf-8")]
flags = [(row["simulation_time_s"], bool(row.get("emergency_stop")),
          row.get("planner_state"), row.get("lane_change_phase"),
          row.get("final_gate_reason"))
         for row in rows]
spans = []
for value, group in groupby(flags, key=lambda item: item[1]):
    items = list(group)
    if value:
        spans.append((items[0][0], items[-1][0], len(items),
                      sorted({item[2] for item in items}),
                      sorted({str(item[4]) for item in items})[:3]))
print("emergency_stop spans (t0, t1, cycles, states, gate reasons):")
for span in spans:
    print("  ", span)
print("total stop cycles:", sum(1 for item in flags if item[1]))
print("stop cycles while EXECUTING:",
      sum(1 for item in flags if item[1] and item[2] == "EXECUTING"))
