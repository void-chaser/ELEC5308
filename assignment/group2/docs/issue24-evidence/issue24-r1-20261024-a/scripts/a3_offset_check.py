"""A3: quantify the two offset definitions against the business value.

- synthetic matrix: F/B x left/right x heading error x progress
- real traces: every qualified observation row from the three named runs
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = Path(__file__).resolve().parents[1]
SCRIPTS = Path(__file__).resolve().parent
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(CONTROLLER), str(SCRIPTS)]

from lane_change_observation import _project_polyline
from offset_oracle import lane_normal_offset, vehicle_frame_offset

GRAPH_PATH = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
TRACES = [
    ("normal_F_left", "docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left/webots/ego_trace.jsonl"),
    ("front_and_rear_far_B_right",
     "docs/issue22-evidence/issue22-r3-20261023-a/front_and_rear_far_B_right/ego_trace.jsonl"),
    ("open_lane_B_left", "docs/issue22-evidence/issue22-r2-20261023-a/open_lane_B_left/ego_trace.jsonl"),
]
HEADING_ERRORS_DEG = [0, 5, -5, 12, -12, 14.7, -14.7]
PROGRESS = [0, 25, 50, 75, 100]


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def lane_points(graph, lane_id):
    lane = graph["lanes"][lane_id]
    nodes = [graph["waypoints"][wid] for wid in lane["waypoint_ids"]]
    return ([(float(node["x"]), float(node["y"])) for node in nodes],
            [float(node["road_s_m"]) for node in nodes])


def synthetic_lane(direction):
    if direction == "F":
        xs = [float(x) for x in range(-50, 151)]
        tangent = 0.0
        left = (0.0, 1.0)
    else:
        xs = [float(x) for x in range(150, -51, -1)]
        tangent = math.pi
        left = (0.0, -1.0)
    points = [(x, 0.0) for x in xs]
    stations = list(xs)
    return points, stations, tangent, left


def grid():
    rows = []
    for direction in ("F", "B"):
        points, stations, tangent, left = synthetic_lane(direction)
        for side in ("left", "right"):
            for heading_deg in HEADING_ERRORS_DEG:
                for progress in PROGRESS:
                    station = 0.0 + progress  # 0..100 m of the 200 m synthetic lane
                    sign = 1.0 if side == "left" else -1.0
                    ego_x = station - sign * 3.5 * left[0]
                    ego_y = 0.0 - sign * 3.5 * left[1]
                    heading = tangent + math.radians(heading_deg)
                    business = -_project_polyline(points, stations, ego_x, ego_y)[1]
                    oracle = -lane_normal_offset(points, stations, ego_x, ego_y)[1]
                    vehicle = vehicle_frame_offset(points, ego_x, ego_y, heading)
                    rows.append({
                        "direction": direction,
                        "side": side,
                        "heading_error_deg": heading_deg,
                        "progress_pct": progress,
                        "ego_xy_m": [ego_x, ego_y],
                        "ego_heading_rad": heading,
                        "business_lateral_offset_m": business,
                        "oracle_lane_normal_m": oracle,
                        "oracle_vehicle_frame_m": vehicle,
                        "business_minus_lane_normal_m": business - oracle,
                        "business_minus_vehicle_frame_m": business - vehicle,
                        "theoretical_vehicle_minus_lane_normal_m": (
                            3.5 / math.cos(math.radians(heading_deg)) - 3.5
                        ),
                    })
    return rows


def traces(graph):
    rows = []
    for name, relative in TRACES:
        path = ROOT / relative
        for line in path.read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            if not row.get("observation_constructed"):
                continue
            lane_id = row.get("to_lane_id")
            offset = row.get("lateral_offset_m")
            if not isinstance(lane_id, str) or not isinstance(offset, (int, float)):
                continue
            if not math.isfinite(float(offset)):
                continue
            points, stations = lane_points(graph, lane_id)
            x, y = row["ego_position_xy_m"]
            heading = float(row["ego_heading_rad"])
            projection = lane_normal_offset(points, stations, float(x), float(y))
            if projection is None:
                continue
            _station, signed, lane_heading, _distance = projection
            oracle_lane = -signed
            vehicle = vehicle_frame_offset(points, float(x), float(y), heading)
            rows.append({
                "run": name,
                "time_s": row["simulation_time_s"],
                "to_lane_id": lane_id,
                "business": float(offset),
                "oracle_lane_normal": oracle_lane,
                "oracle_vehicle_frame": vehicle,
                "business_minus_lane_normal": float(offset) - oracle_lane,
                "business_minus_vehicle_frame": (None if vehicle is None
                                                 else float(offset) - vehicle),
                "heading_error_deg": math.degrees(wrap(heading - lane_heading)),
            })
    return rows


def summarize(rows, key):
    values = [abs(row[key]) for row in rows if row[key] is not None]
    return {"count": len(values), "max_abs_m": max(values) if values else None,
            "mean_abs_m": sum(values) / len(values) if values else None}


def negative_controls(trace_rows):
    """Prove the comparator detects tampered business offsets."""
    controls = []
    for name, mutate in (
        ("negated_sign", lambda value: -value),
        ("plus_1cm", lambda value: value + 0.01),
        ("plus_10cm", lambda value: value + 0.10),
    ):
        differences = [abs(mutate(row["business"]) - row["oracle_lane_normal"])
                       for row in trace_rows]
        maximum = max(differences)
        controls.append({
            "tamper": name,
            "max_abs_difference_m": maximum,
            "detected": maximum > 1e-6,
        })
    return controls


def main() -> int:
    graph = json.loads(GRAPH_PATH.read_text(encoding="utf-8"))
    grid_rows = grid()
    trace_rows = traces(graph)

    grid_diff_lane = max(abs(r["business_minus_lane_normal_m"]) for r in grid_rows)
    grid_diff_vehicle = max(abs(r["business_minus_vehicle_frame_m"]) for r in grid_rows)
    worst_grid = max(grid_rows, key=lambda r: abs(r["business_minus_vehicle_frame_m"]))
    trace_diff_lane = summarize(trace_rows, "business_minus_lane_normal")
    trace_diff_vehicle = summarize(trace_rows, "business_minus_vehicle_frame")
    worst_trace = max(
        (r for r in trace_rows if r["business_minus_vehicle_frame"] is not None),
        key=lambda r: abs(r["business_minus_vehicle_frame"]),
    )

    by_run = {}
    for run_name, _ in TRACES:
        subset = [r for r in trace_rows if r["run"] == run_name]
        by_run[run_name] = {
            "rows": len(subset),
            "lane_normal": summarize(subset, "business_minus_lane_normal"),
            "vehicle_frame": summarize(subset, "business_minus_vehicle_frame"),
        }

    out = {
        "artifact": "a3_offset_frame_check",
        "definition": {
            "business_value": (
                "lateral_offset_m = -signed_left_distance(ego, target centreline). "
                "It is the perpendicular distance to the target lane centreline in the "
                "lane's normal direction, positive when the target is to the ego's left."
            ),
            "vehicle_frame_value": (
                "signed left-positive y of the intersection between the target centreline "
                "and the ego's transverse axis (x_vehicle = 0). It equals the lane-normal "
                "distance divided by cos(ego-to-lane heading error)."
            ),
        },
        "synthetic_grid": {
            "rows": grid_rows,
            "max_abs_business_minus_lane_normal_m": grid_diff_lane,
            "max_abs_business_minus_vehicle_frame_m": grid_diff_vehicle,
            "worst_vehicle_frame_row": worst_grid,
        },
        "real_traces": {
            "rows_compared": len(trace_rows),
            "summary": {
                "business_minus_lane_normal": trace_diff_lane,
                "business_minus_vehicle_frame": trace_diff_vehicle,
                "worst_vehicle_frame": worst_trace,
            },
            "by_run": by_run,
            "largest_vehicle_frame_gaps": sorted(
                trace_rows,
                key=lambda row: abs(row["business_minus_vehicle_frame"] or 0.0),
                reverse=True,
            )[:10],
        },
        "negative_control": {
            "rows": len(trace_rows),
            "controls": negative_controls(trace_rows),
            "expectation": "every tamper must exceed the 1e-6 m comparator threshold",
        },
        "conclusion": {
            "business_is_lane_normal": grid_diff_lane < 1e-9,
            "business_is_not_vehicle_frame": grid_diff_vehicle > 1e-3,
            "max_synthetic_vehicle_frame_gap_m": grid_diff_vehicle,
            "max_real_trace_vehicle_frame_gap_m": trace_diff_vehicle["max_abs_m"],
            "max_real_trace_lane_normal_gap_m": trace_diff_lane["max_abs_m"],
            "documentation_line_128_is_wrong": (
                "docs/lane_change_data_contract.md:128 says 'signed in the vehicle frame'; "
                "the shipped value is the lane-normal distance, not the transverse-axis "
                "intercept. The two agree only at zero heading error."
            ),
        },
    }
    (EVIDENCE / "artifacts" / "offset_frame_check.json").write_text(
        json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(f"grid max |business - lane-normal| = {grid_diff_lane:.3e}")
    print(f"grid max |business - vehicle-frame| = {grid_diff_vehicle:.4f} m at "
          f"{worst_grid['direction']}/{worst_grid['side']} heading={worst_grid['heading_error_deg']}")
    print(f"trace rows = {len(trace_rows)}; max |business - lane-normal| = "
          f"{trace_diff_lane['max_abs_m']:.3e}; max |business - vehicle-frame| = "
          f"{trace_diff_vehicle['max_abs_m']:.4f} m")
    print("worst trace row:", {k: worst_trace[k] for k in
          ("run", "time_s", "business", "oracle_vehicle_frame", "heading_error_deg")})
    print(json.dumps(by_run, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
