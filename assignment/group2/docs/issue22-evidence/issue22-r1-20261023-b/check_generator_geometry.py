"""Offline geometry report for the generated Issue #22 matrix (no Webots)."""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "examples/webots_demo/controllers/group2_demo"))
sys.path.insert(0, str(ROOT / "examples/webots_demo/tools"))

import generate_issue22_city_matrix as generator  # noqa: E402
from lane_change_observation import _project_polyline  # noqa: E402

MATRIX = ROOT / "examples/webots_demo/scenarios/issue22_city_matrix.json"
GRAPH = ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
OUT = Path(__file__).resolve().parent / "generator_geometry.json"


def lane_polyline(graph, lane_id):
    nodes = [graph["waypoints"][wid] for wid in graph["lanes"][lane_id]["waypoint_ids"]]
    points = [(float(node["x"]), float(node["y"])) for node in nodes]
    stations = [float(node["road_s_m"]) for node in nodes]
    return points, stations


def projection(graph, lane_id, x, y):
    points, stations = lane_polyline(graph, lane_id)
    station, _offset, _heading, lateral = _project_polyline(points, stations, x, y)
    return {
        "lane_id": lane_id,
        "station_m": round(station, 6),
        "lateral_error_m": round(lateral, 9),
        "distance_from_start_m": round(abs(station - stations[0]), 6),
        "distance_from_end_m": round(abs(station - stations[-1]), 6),
        "lane_length_m": round(abs(stations[-1] - stations[0]), 6),
    }


def signed_gap(ego, actor, tangent):
    return ((actor["x_m"] - ego["x_m"]) * tangent[0]
            + (actor["y_m"] - ego["y_m"]) * tangent[1])


def main():
    matrix = json.loads(MATRIX.read_text(encoding="utf-8"))
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    report = {
        "matrix": str(MATRIX.relative_to(ROOT)),
        "matrix_sha256": hashlib.sha256(MATRIX.read_bytes()).hexdigest(),
        "dynamic": [],
        "adjacent": [],
    }
    for case in matrix["cases"]:
        name = case["scenario_id"]
        if name.startswith("dynamic_rear_ttc_"):
            trigger = case["request_trigger"]
            speed = float(trigger["rear_speed_mps"])
            low, high = (float(value) for value in trigger["gap_window_m"])
            ego = case["ego"]["initial_pose"]
            actor = case["actors"][0]["position"]
            tangent = case["lane_change"]["lane_tangent_xy"]
            gap = -signed_gap(ego, actor, tangent)
            report["dynamic"].append({
                "scenario_id": name,
                "speed_mps": speed,
                "gap_window_m": [low, high],
                "initial_centre_gap_m": round(gap, 6),
                "trigger_time_s": round((gap - high) / speed, 6),
                "ttc_window_s": round((3.0 * speed - 15.0) / speed, 6),
                "hold_at_lower_edge_s": round((low - 15.0) / speed, 6),
                "required_hold_s": round(0.75 + 2 * 0.05 + 0.25, 6),
                "stable_history_before_trigger_s": round((gap - high) / speed, 6),
                "projection": projection(graph, case["lane_change"]["to_lane_id"],
                                         actor["x_m"], actor["y_m"]),
            })
        elif name.startswith("adjacent_lane_actor_"):
            ego = case["ego"]["initial_pose"]
            actor = case["actors"][0]["position"]
            tangent = case["lane_change"]["lane_tangent_xy"]
            centre_gap = abs(signed_gap(ego, actor, tangent))
            report["adjacent"].append({
                "scenario_id": name,
                "control_mode": case["actors"][0]["control_mode"],
                "centre_gap_m": round(centre_gap, 6),
                "bumper_gap_m": round(generator.bumper_gap_behind_ego_m(centre_gap), 6),
                "stop_distance_m": 5.0,
                "release_distance_m": 6.0,
                "projection": projection(graph, case["lane_change"]["from_lane_id"],
                                         actor["x_m"], actor["y_m"]),
            })
    OUT.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
