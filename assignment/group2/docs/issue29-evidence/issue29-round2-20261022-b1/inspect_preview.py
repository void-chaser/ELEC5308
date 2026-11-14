import json
from pathlib import Path
here = Path(__file__).resolve().parent
data = json.loads((here / "b2_preview.json").read_text(encoding="utf-8"))
cycles = data["cycles"]
for cycle in cycles[::10][:30]:
    print(cycle["simulation_time_s"], "vis", cycle.get("visible"),
          "clip", cycle.get("bottom_clipped"),
          "fwd", cycle["true_footprint"]["forward_min_m"],
          "lat", cycle["true_footprint"]["lateral_span_m"],
          "dist", cycle.get("visible_distance_m"),
          "sat", cycle.get("distance_upper_m"),
          "rule_vis", cycle.get("rule_visible_lane_corridor"),
          "path_n", len(cycle["path"]), cycle["path"][-1] if cycle["path"] else None)
print("---- clipped window ----")
clipped = [c for c in cycles if c.get("bottom_clipped")]
print("clipped cycles", len(clipped), "times", clipped[0]["simulation_time_s"] if clipped else None,
      clipped[-1]["simulation_time_s"] if clipped else None)
for cycle in clipped[::4]:
    print(cycle["simulation_time_s"], "fwd", cycle["true_footprint"]["forward_min_m"],
          "lat", cycle["true_footprint"]["lateral_span_m"],
          "bbox", cycle["bbox_clipped_px"], "wedge_k", cycle.get("wedge_k"),
          "lane_stop", cycle["rule_wedge_lane_corridor"]["stops"],
          "body_stop", cycle["rule_wedge_body_corridor"]["stops"],
          "hit", cycle["rule_wedge_lane_corridor"]["hits"][:1])
