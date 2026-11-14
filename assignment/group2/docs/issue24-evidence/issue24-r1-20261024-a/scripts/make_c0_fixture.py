"""Build the <=200-row issue-#24 analyzer fixture from the r3 normal_F_left trace."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
SOURCE = ROOT / "docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left/webots/ego_trace.jsonl"
TARGET = ROOT / "tests/fixtures/issue24_offset_trace_normal_F_left.jsonl"
KEEP = (
    "simulation_time_s", "ego_position_xy_m", "ego_heading_rad", "to_lane_id", "side",
    "planner_state", "lane_change_phase", "lateral_offset_m", "observation_constructed",
    "observation_timestamp_s", "observation_age_s", "packet_age_s", "coverage_valid",
    "final_gate_result", "final_gate_reason", "builder_denial_reason",
    "front_ttc_status", "front_gap_m", "front_closing_speed_mps",
    "rear_ttc_status", "rear_gap_m", "rear_closing_speed_mps",
)


def trim(row):
    return {key: row.get(key) for key in KEEP}


rows = []
with open(SOURCE, encoding="utf-8") as handle:
    for line in handle:
        row = json.loads(line)
        if row.get("planner_state") == "EXECUTING" and row.get("lateral_offset_m") is not None:
            rows.append(row)
selected = rows[::4]
if selected[-1] is not rows[-1]:
    selected.append(rows[-1])
synthetic = trim(rows[0])
synthetic.update({
    "simulation_time_s": rows[0]["simulation_time_s"] - 0.01,
    "planner_state": "IDLE",
    "lane_change_phase": "IDLE",
    "lateral_offset_m": None,
    "observation_constructed": False,
    "observation_timestamp_s": None,
    "observation_age_s": None,
    "packet_age_s": None,
    "final_gate_result": "not_requested",
    "final_gate_reason": "navigation_not_active",
    "builder_denial_reason": "truth_snapshot_stale",
})
output = [trim(row) for row in selected] + [synthetic]
TARGET.parent.mkdir(parents=True, exist_ok=True)
TARGET.write_text("".join(json.dumps(row, separators=(",", ":")) + "\n" for row in output),
                  encoding="utf-8")
print("rows", len(output), "bytes", TARGET.stat().st_size,
      "start", output[0]["lateral_offset_m"], "end", output[-2]["lateral_offset_m"])
