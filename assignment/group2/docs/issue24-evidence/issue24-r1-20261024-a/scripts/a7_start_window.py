"""A7: check the selected issue22 matrix cases against the directed start window.

Read-only. Uses the shipped navigation graph and the #23 frozen map helpers.
"""
from __future__ import annotations

import json
import math
import sys
from itertools import pairwise
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(TOOLS), str(CONTROLLER)]

from lane_change_map import boundary_record, directed_permission_ranges
from navigation_route_planner import LANE_CHANGE_NO_GO_M

EVIDENCE = Path(__file__).resolve().parents[1]
GRAPH_PATH = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
MATRIX_PATH = ROOT / "examples" / "webots_demo" / "scenarios" / "issue22_city_matrix.json"
CASES = [
    "open_lane_F_left",
    "open_lane_F_right",
    "open_lane_B_left",
    "open_lane_B_right",
    "publisher_pause_before_edge_execution_F",
    "publisher_pause_during_execution_B_left",
]


def project_to_lane(graph, lane_id, x, y):
    lane = graph["lanes"][lane_id]
    nodes = [graph["waypoints"][wid] for wid in lane["waypoint_ids"]]
    best = None
    for a, b in pairwise(nodes):
        ax, ay = float(a["x"]), float(a["y"])
        bx, by = float(b["x"]), float(b["y"])
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        if length2 <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length2))
        px, py = ax + t * dx, ay + t * dy
        dist = math.hypot(x - px, y - py)
        s = float(a["road_s_m"]) + t * (float(b["road_s_m"]) - float(a["road_s_m"]))
        if best is None or dist < best[0]:
            best = (dist, s)
    return None if best is None else best[1]


def main() -> int:
    graph = json.loads(GRAPH_PATH.read_text(encoding="utf-8"))
    matrix = json.loads(MATRIX_PATH.read_text(encoding="utf-8"))
    by_id = {case["scenario_id"]: case for case in matrix["cases"]}
    rows = []
    for case_id in CASES:
        case = by_id[case_id]
        lc = case["lane_change"]
        direction, side = lc["direction"], lc["side"]
        record = boundary_record(graph, lc["from_lane_id"], lc["to_lane_id"], side)
        ranges = directed_permission_ranges(record, direction) if record else None
        start_range, crossing_range = ranges if ranges else (None, None)
        source_wp = graph["waypoints"][lc["from_waypoint_id"]]
        road_s = float(source_wp["road_s_m"])
        pose = case["ego"]["initial_pose"]
        ego_s = project_to_lane(graph, lc["from_lane_id"], pose["x_m"], pose["y_m"])
        in_start = (start_range is not None
                    and start_range[0] <= road_s <= start_range[1])
        ego_in_start = (start_range is not None and ego_s is not None
                        and start_range[0] <= ego_s <= start_range[1])
        rows.append({
            "case_id": case_id,
            "direction": direction,
            "side": side,
            "from_lane_id": lc["from_lane_id"],
            "to_lane_id": lc["to_lane_id"],
            "from_waypoint_id": lc["from_waypoint_id"],
            "from_waypoint_road_s_m": road_s,
            "permission_interval_m": list(record["longitudinal_range_m"]) if record else None,
            "start_range_m": list(start_range) if start_range else None,
            "start_window_width_m": (start_range[1] - start_range[0]) if start_range else None,
            "full_crossing_range_m": list(crossing_range) if crossing_range else None,
            "waypoint_in_start_window": bool(in_start),
            "ego_initial_pose_xy_m": [pose["x_m"], pose["y_m"]],
            "ego_initial_road_s_m": ego_s,
            "ego_in_start_window": bool(ego_in_start),
            "ego_start_offset_m": (None if (ego_s is None or start_range is None)
                                    else min(ego_s - start_range[0], start_range[1] - ego_s)),
            "lane_change_no_go_m": float(LANE_CHANGE_NO_GO_M),
            "combined_lower_bound_m": (None if start_range is None else max(start_range[0], LANE_CHANGE_NO_GO_M)),
            "matrix_generated_from": "examples/webots_demo/scenarios/issue22_city_matrix.json",
        })
    out = {
        "artifact": "a7_start_window",
        "graph": str(GRAPH_PATH.relative_to(ROOT)),
        "matrix": str(MATRIX_PATH.relative_to(ROOT)),
        "rows": rows,
        "verdict": "all_change_edge_sources_inside_window" if all(
            row["waypoint_in_start_window"] for row in rows
        ) else "some_change_edge_source_outside_window",
        "ego_pose_note": (
            "The ego initial pose is the scenario start, not the change-edge source. "
            "In B travel it starts upstream (larger road_s) and enters the start window "
            "during the approach; only the change-edge source is filtered by "
            "graph_with_safe_lane_changes."
        ),
    }
    (EVIDENCE / "artifacts" / "start_window.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(out["verdict"]))
    for row in rows:
        print(f"{row['case_id']:45s} dir={row['direction']} side={row['side']:5s} "
              f"wp_s={row['from_waypoint_road_s_m']:.2f} ego_s={row['ego_initial_road_s_m']:.2f} "
              f"start={row['start_range_m']} width={row['start_window_width_m']:.2f} "
              f"wp_in={row['waypoint_in_start_window']} ego_in={row['ego_in_start_window']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
