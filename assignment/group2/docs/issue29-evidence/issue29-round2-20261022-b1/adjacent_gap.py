"""Gap between the ego and the parked source-lane actor over one trace.

The actor pose comes from the run's own scenario.json (ground truth placement),
so this is a diagnostic distance, not a perception measurement.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

base = Path(sys.argv[1])
run = base / "neg-adjacent-lane-actor-F-left"
scenario = json.loads((run / "scenario.json").read_text(encoding="utf-8"))
actor = scenario["actors"][0]["position"]
actor_xy = (float(actor["x_m"]), float(actor["y_m"]))
ego0 = scenario["ego"]["initial_pose"]
heading = float(ego0["heading_rad"])
forward = (math.cos(heading), math.sin(heading))
# GRID_PARKED_* uses a 4.5 x 1.8 m body; the ego origin is its rear axle and its
# front bumper is 3.6775 m ahead (same numbers the planner and the bridge use).
FRONT_BUMPER_M = 3.6775
# Same conservative rear overhang the bridge uses (REAR_SWEEP_M): the actor's
# collision-box union starts 0.8775 m behind its node origin.
ACTOR_REAR_OVERHANG_M = 0.8775

rows = [json.loads(line) for line in (run / "ego_trace.jsonl").open(encoding="utf-8")]
samples = []
for row in rows:
    position = row.get("ego_position_xy_m")
    if not isinstance(position, (list, tuple)) or len(position) < 2:
        continue
    dx = actor_xy[0] - float(position[0])
    dy = actor_xy[1] - float(position[1])
    along = dx * forward[0] + dy * forward[1]
    lateral = -dx * forward[1] + dy * forward[0]
    # Distance from the ego's front bumper to the actor's rear face; negative
    # means the bumper is inside the actor's collision box.
    bumper_gap = (along - ACTOR_REAR_OVERHANG_M) - FRONT_BUMPER_M
    samples.append({
        "t": float(row["simulation_time_s"]),
        "along_m": round(along, 3),
        "lateral_m": round(lateral, 3),
        "bumper_gap_m": round(bumper_gap, 3),
        "speed_mps": round(float(row.get("ego_speed_mps") or 0.0), 3),
        "target_mps": row.get("target_speed_mps"),
        "obstacles_mps": (row.get("speed_limit_sources") or {}).get("obstacles_mps"),
        "gate_reason": row.get("final_gate_reason"),
        "state": row.get("planner_state"),
        "emergency_stop": row.get("emergency_stop"),
    })

closest = min(samples, key=lambda item: abs(item["along_m"])) if samples else None
minimum = min(samples, key=lambda item: item["bumper_gap_m"]) if samples else None
zero_speed_rows = [item for item in samples if item["obstacles_mps"] == 0]
braking_rows = [item for item in samples if item["obstacles_mps"] is not None
                and float(item["obstacles_mps"]) < 8.0]
out = {
    "actor_xy_m": actor_xy,
    "ego_start_xy_m": [float(ego0["x_m"]), float(ego0["y_m"])],
    "initial_along_m": round((actor_xy[0] - float(ego0["x_m"])) * forward[0]
                             + (actor_xy[1] - float(ego0["y_m"])) * forward[1], 3),
    "samples": len(samples),
    "last_time_s": samples[-1]["t"] if samples else None,
    "closest_approach": closest,
    "minimum_bumper_gap": minimum,
    "obstacles_mps_zero_rows": len(zero_speed_rows),
    "obstacles_mps_below_navigation_cap_rows": len(braking_rows),
    "gate_reason_counts": {value: sum(1 for item in samples if item["gate_reason"] == value)
                           for value in {item["gate_reason"] for item in samples}},
    "stop_cycles": sum(1 for item in samples if item["emergency_stop"] is True),
}
print(json.dumps(out, indent=2))
