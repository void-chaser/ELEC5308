"""Derive the approach scenario geometry from the route and the lane-change path.

Everything is expressed on the G_V_B_2_3 road station s, where the route's
centreline is y = s - 127.0000 m (waypoint F0:00016 has road_s_m 47.5429 and
y -79.4571) and the source/target lane centres are x = -151.75 / -155.25.

Inputs and their sources
------------------------
* ego start: 3.5 m of run-up before the lane-change edge start, so the gate sees
  the edge in its local horizon at the t = 2 s request (round 3 accepted the same
  edge 8.1 m before it, from a moving start);
* acceptance: assumed at the ego's own station when the request fires (the edge
  is already 3.5 m ahead). The round-3 run accepted at 39.43 when the edge
  started at 47.54, i.e. 8.11 m before it, which is the same "edge is inside the
  horizon" condition;
* lane-change path: LaneChangePlanner(lane_change_length_m=25.0) produces a
  25 m longitudinal S-curve; the round-3 frozen path completed after 23.68 m of
  travel (accepted 39.43 -> completed 63.11), so completion is modelled as
  accept + 25.0 m worst case and the stop must clear that with margin;
* actor: ToyotaPriusSimple (GRID_PARKED_001) rear face 0.70 m behind its root,
  ego front overhang 3.6775 m (BmwX5 collision box), so
  bumper_gap = (actor_s - 0.70) - (ego_s + 3.6775).

The script picks the actor station as
    actor_s = completion_s + 0.70 + 3.6775 + DESIGN_COMPLETION_GAP_M
and then checks every pre-registered precondition.
"""
from __future__ import annotations

import json
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[3]
OUT = pathlib.Path(__file__).resolve().parent / "approach_geometry.json"

GRAPH = ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
MATRIX = ROOT / "examples/webots_demo/scenarios/issue22_city_matrix.json"

ROAD_S_AT_ZERO_Y = 127.0
LANE_X = {"source": -151.75, "target": -155.25}
FRONT_OVERHANG_M = 3.6775
ACTOR_REAR_M = 0.70            # ToyotaPriusSimple collision box rear face
LANE_CHANGE_LENGTH_M = 25.0
RUN_UP_BEFORE_EDGE_M = 3.5
#: Design bumper gap at completion: the pre-registered minimum is 8.0 m.
DESIGN_COMPLETION_GAP_M = 12.0
GATE_MIN_CENTRE_GAP_M = 15.0
STOP_DISTANCE_M = 5.0
STOP_BEHIND_GOAL_MIN_M = 10.0


def s_to_y(station: float) -> float:
    return station - ROAD_S_AT_ZERO_Y


def y_to_s(y: float) -> float:
    return y + ROAD_S_AT_ZERO_Y


def main() -> int:
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    waypoints = graph["waypoints"]
    edge_start = waypoints["G_V_B_2_3:F0:00016"]
    edge_end = waypoints["G_V_B_2_3:F1:00018"]
    goal_template = waypoints["G_V_B_2_3:F1:00028"]
    goal_extended = waypoints["G_V_B_2_3:F1:00035"]
    assert abs(edge_start["y"] - s_to_y(edge_start["road_s_m"])) < 1e-6

    edge_start_s = float(edge_start["road_s_m"])
    ego_start_s = edge_start_s - RUN_UP_BEFORE_EDGE_M
    accept_s = ego_start_s                      # request at t = 2 s, edge in horizon
    completion_s = accept_s + LANE_CHANGE_LENGTH_M
    actor_s = completion_s + ACTOR_REAR_M + FRONT_OVERHANG_M + DESIGN_COMPLETION_GAP_M
    stop_s = actor_s - ACTOR_REAR_M - FRONT_OVERHANG_M - STOP_DISTANCE_M

    gap_at_completion_m = (actor_s - ACTOR_REAR_M) - (completion_s + FRONT_OVERHANG_M)
    stop_after_completion_m = stop_s - completion_s
    centre_gap_at_request_m = ((actor_s - ego_start_s) ** 2 + 3.5 ** 2) ** 0.5
    stop_before_goal_m = float(goal_extended["road_s_m"]) - stop_s
    stop_before_template_goal_m = float(goal_template["road_s_m"]) - stop_s

    checks = {
        "gate_centre_gap_at_request_gt_15": centre_gap_at_request_m > GATE_MIN_CENTRE_GAP_M,
        "bumper_gap_at_completion_ge_8": gap_at_completion_m >= 8.0,
        "stop_happens_after_completion": stop_after_completion_m > 0.0,
        "stop_before_template_goal": stop_before_template_goal_m > 0.0,
        "stop_behind_extended_goal_min_m": stop_before_goal_m >= STOP_BEHIND_GOAL_MIN_M,
    }
    report = {
        "road": "G_V_B_2_3",
        "station_mapping": "y = s - 127.0 (from waypoint F0:00016)",
        "lanes": {
            "source": {"id": "G_V_B_2_3:F0", "x_m": LANE_X["source"]},
            "target": {"id": "G_V_B_2_3:F1", "x_m": LANE_X["target"]},
        },
        "lane_change_edge": {
            "from_waypoint": "G_V_B_2_3:F0:00016",
            "to_waypoint": "G_V_B_2_3:F1:00018",
            "start_s_m": edge_start_s,
            "end_s_m": float(edge_end["road_s_m"]),
            "map_kink_degrees": None,
        },
        "inputs": {
            "run_up_before_edge_m": RUN_UP_BEFORE_EDGE_M,
            "lane_change_length_m": LANE_CHANGE_LENGTH_M,
            "design_completion_gap_m": DESIGN_COMPLETION_GAP_M,
            "front_overhang_m": FRONT_OVERHANG_M,
            "actor_rear_m": ACTOR_REAR_M,
            "stop_distance_m": STOP_DISTANCE_M,
        },
        "stations_m": {
            "ego_start": ego_start_s,
            "accept": accept_s,
            "completion": completion_s,
            "actor": actor_s,
            "stop": stop_s,
            "template_goal": float(goal_template["road_s_m"]),
            "extended_goal": float(goal_extended["road_s_m"]),
        },
        "y_m": {
            "ego_start": s_to_y(ego_start_s),
            "actor": s_to_y(actor_s),
            "stop": s_to_y(stop_s),
        },
        "derived": {
            "bumper_gap_at_completion_m": gap_at_completion_m,
            "stop_after_completion_m": stop_after_completion_m,
            "centre_gap_at_request_m": centre_gap_at_request_m,
            "stop_before_template_goal_m": stop_before_template_goal_m,
            "stop_before_extended_goal_m": stop_before_goal_m,
            "bumper_gap_at_stop_m": STOP_DISTANCE_M,
        },
        "checks": checks,
        "all_checks_pass": all(checks.values()),
        "goal": {
            "template_waypoint": "G_V_B_2_3:F1:00028",
            "extended_waypoint": "G_V_B_2_3:F1:00035",
            "reason": ("the stop point is only 7.2 m before the template goal, so the route is "
                       "extended to the end of the target lane; the lane-change edge and its "
                       "goal waypoint are unchanged"),
        },
        "note": ("completion is modelled at the accept station + the 25 m lane-change path, "
                 "which is the worst case: the round-3 path completed after 23.68 m."),
    }
    # The map kink between the two waypoints, for the record.
    import math
    dx = float(edge_end["x"]) - float(edge_start["x"])
    dy = float(edge_end["y"]) - float(edge_start["y"])
    report["lane_change_edge"]["map_kink_degrees"] = round(
        abs(math.degrees(math.atan2(dx, dy))), 3)
    OUT.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=1))
    return 0 if report["all_checks_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
