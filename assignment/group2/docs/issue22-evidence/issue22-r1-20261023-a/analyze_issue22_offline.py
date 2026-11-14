"""Offline Issue #22 re-review: gap signs/roles (A2), TTC feasibility (A3), D3/D4 geometry."""
from __future__ import annotations
import json, math, sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "src"),
                str(REPO / "examples/webots_demo/tools"),
                str(REPO / "examples/webots_demo/controllers/group2_demo")]
from lane_change_observation import _project_polyline, _lane_clearance  # noqa: E402
import verify_issue22_scenario as V  # noqa: E402

MATRIX = REPO / "examples/webots_demo/scenarios/issue22_city_matrix.json"
GRAPH = REPO / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
matrix = json.loads(MATRIX.read_text(encoding="utf-8"))
graph = json.loads(GRAPH.read_text(encoding="utf-8"))
cases = {c["scenario_id"]: c for c in matrix["cases"]}


def lane_geom(lane_id):
    lane = graph["lanes"][lane_id]
    pts, st = [], []
    for wid in lane["waypoint_ids"]:
        n = graph["waypoints"][wid]
        pts.append((float(n["x"]), float(n["y"])))
        st.append(float(n["road_s_m"]))
    return lane, pts, st


def ego_target_state(case):
    lc = case["lane_change"]
    lane, pts, st = lane_geom(lc["to_lane_id"])
    ego = case["ego"]["initial_pose"]
    proj = _project_polyline(pts, st, ego["x_m"], ego["y_m"])
    station, signed_left, heading, lateral = proj
    return lane, pts, st, ego, station, heading, lateral


def analyse(case_id):
    case = cases[case_id]
    lc = case["lane_change"]
    lane, pts, st, ego, ego_s, heading, ego_lat = ego_target_state(case)
    direction = lane["direction"]
    tangent = (math.cos(heading), math.sin(heading))
    verifier = V._polyline_projection(graph, lc["to_lane_id"], (ego["x_m"], ego["y_m"]))
    ego_ver_lat, ego_along = verifier  # _polyline_projection returns (distance, along)
    rows = []
    for actor in case.get("actors", []):
        p = actor["position"]
        a_s, a_left, a_heading, a_lat = _project_polyline(pts, st, p["x_m"], p["y_m"])
        a_ver_lat, a_along = V._polyline_projection(graph, lc["to_lane_id"], (p["x_m"], p["y_m"]))
        d_obs = (ego_s - a_s) if direction == "B" else (a_s - ego_s)
        d_ver = a_along - ego_along
        role_obs = "front" if d_obs > 0 else ("rear" if d_obs < 0 else "zero")
        role_ver = "front" if d_ver > 0 else ("rear" if d_ver < 0 else "zero")
        v = actor.get("velocity")
        speed = 0.0
        if v:
            speed = float(v["speed_mps"]) * (float(v["lane_tangent_xy"][0]) * tangent[0]
                                             + float(v["lane_tangent_xy"][1]) * tangent[1])
        closing_obs = max(0.0, speed - 0.0) if role_obs == "rear" else max(0.0, 0.0 - speed)
        closing_ver = max(0.0, speed - 0.0) if role_ver == "rear" else max(0.0, 0.0 - speed)
        gap_obs, gap_ver = abs(d_obs), abs(d_ver)
        ttc = (gap_obs / closing_obs) if closing_obs > 1e-9 else None
        rows.append({
            "actor_def": actor["def"], "control_mode": actor.get("control_mode"),
            "actor_xy_m": [p["x_m"], p["y_m"]],
            "target_lane_lateral_m": a_lat, "verifier_lateral_m": a_ver_lat,
            "observation_station_road_s_m": a_s, "ego_station_road_s_m": ego_s,
            "verifier_station_along_m": a_along, "verifier_ego_along_m": ego_along,
            "observation_delta_s_m": d_obs, "verifier_signed_m": d_ver,
            "role_by_observation_code": role_obs, "role_by_verifier_code": role_ver,
            "gap_m_observation": gap_obs, "gap_m_verifier": gap_ver,
            "actor_speed_along_lane_mps": speed,
            "closing_speed_mps_observation": closing_obs,
            "closing_speed_mps_verifier": closing_ver,
            "ttc_s_observation": ttc,
            "roles_agree": role_obs == role_ver,
            "gaps_agree_within_1m": abs(gap_obs - gap_ver) <= 1.0,
        })
    return {"scenario_id": case_id, "direction": direction, "side": lc["side"],
            "from_lane_id": lc["from_lane_id"], "to_lane_id": lc["to_lane_id"],
            "ego_xy_m": [ego["x_m"], ego["y_m"]],
            "ego_target_lateral_offset_m": ego_lat,
            "ego_station_road_s_m": ego_s, "ego_station_along_m": ego_along,
            "lane_heading_rad": heading, "directed_progress_sign": 1.0 if direction == "F" else -1.0,
            "actors": rows}


sign_check = {"generated_by": "docs/issue22-evidence/issue22-r1-20261023-a/analyze_issue22_offline.py",
              "note": "observation = examples/webots_demo/controllers/group2_demo/lane_change_observation.py"
                      "::_lane_clearance (681-749); verifier = examples/webots_demo/tools/"
                      "verify_issue22_scenario.py::_traffic_oracle (274-493)",
              "cases": [analyse("front_and_rear_far_F_left"),
                        analyse("front_and_rear_far_B_right")]}
(REPO / "docs/issue22-evidence/issue22-r1-20261023-a/offline_gap_sign_check.json").write_text(
    json.dumps(sign_check, indent=2) + "\n", encoding="utf-8")

for c in sign_check["cases"]:
    print("###", c["scenario_id"], c["direction"], c["side"])
    for r in c["actors"]:
        print("  ", r["actor_def"], r["role_by_observation_code"], r["role_by_verifier_code"],
              "gap obs=%.3f ver=%.3f" % (r["gap_m_observation"], r["gap_m_verifier"]),
              "closing=%s ttc=%s" % (r["closing_speed_mps_observation"], r["ttc_s_observation"]),
              "agree=", r["roles_agree"], r["gaps_agree_within_1m"])
print(json.dumps({"written": "offline_gap_sign_check.json"}, indent=1))
