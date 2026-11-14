import json, sys
from pathlib import Path

here = Path(__file__).resolve().parent
old = here.parent / "issue29-rootcause-20261022-a1"
probe = json.loads((old / "probe" / "probe_record.json").read_text(encoding="utf-8"))
print("probe keys:", sorted(probe.keys()))
print(json.dumps({k: v for k, v in probe.items() if k in ("camera", "ego", "camera_in_ego_frame")}, indent=1)[:3000])

trace = old / "normal-F-left-run" / "webots" / "ego_trace.jsonl"
rows = [json.loads(line) for line in trace.open(encoding="utf-8")]
row = min(rows, key=lambda r: abs(r["simulation_time_s"] - 32.37))
keep = ["simulation_time_s", "ego_position_xy_m", "ego_heading_rad", "ego_speed_mps",
        "map_source_lateral_m", "map_target_lateral_m", "map_divider_lateral_m",
        "lateral_offset_m", "planned_local_path_m", "speed_limit_sources",
        "planner_state", "from_lane_id", "to_lane_id", "source_lane_tangent_rad",
        "target_lane_tangent_rad", "ego_source_left_offset_m"]
for k in keep:
    print(k, "=", json.dumps(row.get(k))[:600])
