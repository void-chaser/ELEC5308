"""Regenerate the deterministic Issue #22 city scenario matrix."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MATRIX = ROOT / "examples/webots_demo/scenarios/issue22_city_matrix.json"
GRAPH = ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
TOLERANCES = {
    "actor_velocity_derivative_mps": 1.0,
    "closing_speed_mps": 1.0,
    "gap_m": 1.0,
    "lane_center_error_m": 0.75,
    "speed_mps": 0.75,
    "stable_window_s": 0.75,
    "ttc_s": 0.35,
}

# Wall clock assumes 0.2x real time plus 30 %: (22 + simulation / 0.2) * 1.3.
DENY_LIMITS = {"simulation_time_s": 10.0, "wall_time_s": 120.0}
COMPLETE_LIMITS = {"simulation_time_s": 60.0, "wall_time_s": 420.0}
FAULT_LIMITS = {"simulation_time_s": 30.0, "wall_time_s": 240.0}

# Dynamic rear approach (D1): v = 12 m/s, trigger band 30..31 m, 42 m start.
# 42 m keeps the actor 2.54 m inside the lane start (127.0 - 124.457); 45 m
# would put it 0.46 m past the polyline and clamp the station to the endpoint.
DYNAMIC_REAR_SPEED_MPS = 12.0
DYNAMIC_GAP_WINDOW_M = (30.0, 31.0)
DYNAMIC_INITIAL_GAP_M = 42.0

# Pre-execution packet pause (T3): the request lands inside the pause, so the
# first gate sees a packet older than MAX_TRUTH_AGE_S and must deny it.
PRE_EXECUTION_REQUEST_S = 2.0
PRE_EXECUTION_PAUSE_START_S = 1.8
PRE_EXECUTION_PAUSE_DURATION_S = 0.6

# Static vehicle extents read from the R2025a PROTOs the city world loads. Both
# node origins sit on the rear axle, not at the body centre:
#   BmwX5.proto             boundingObject x in [-0.8775, 3.6775]
#   ToyotaPriusSimple.proto boundingObject x in [-0.70, 3.50]
EGO_REAR_OVERHANG_M = 0.8775
EGO_FRONT_OVERHANG_M = 3.6775
PRIUS_REAR_OVERHANG_M = 0.70
PRIUS_FRONT_OVERHANG_M = 3.50
ADJACENT_REAR_OFFSET_M = 20.0


def bumper_gap_behind_ego_m(centre_gap_m):
    """Bumper-to-bumper gap for a Prius parked behind the ego."""
    return centre_gap_m - EGO_REAR_OVERHANG_M - PRIUS_FRONT_OVERHANG_M


def bumper_gap_ahead_of_ego_m(centre_gap_m):
    """Bumper-to-bumper gap for a Prius parked ahead of the ego."""
    return centre_gap_m - EGO_FRONT_OVERHANG_M - PRIUS_REAR_OVERHANG_M


def _lane_geometry(graph, change):
    source = graph["waypoints"][change["from_waypoint_id"]]
    target = graph["waypoints"][change["to_waypoint_id"]]
    theta = float(source["heading_rad"])
    tangent = [math.cos(theta), math.sin(theta)]
    left_normal = [-tangent[1], tangent[0]]
    lateral = ((float(target["x"]) - float(source["x"])) * left_normal[0]
               + (float(target["y"]) - float(source["y"])) * left_normal[1])
    ego_xy = [float(source["x"]) - 3.0 * tangent[0],
              float(source["y"]) - 3.0 * tangent[1]]
    return theta, tangent, left_normal, lateral, ego_xy


def _lane_cases(matrix, graph):
    open_by_pair = {
        (case["lane_change"]["direction"], case["lane_change"]["side"]): case
        for case in matrix["cases"] if case["scenario_id"].startswith("open_lane_")
    }
    cases = []
    for direction in ("F", "B"):
        for side in ("left", "right"):
            template = open_by_pair[(direction, side)]
            change = copy.deepcopy(template["lane_change"])
            theta, tangent, left_normal, lateral, ego_xy = _lane_geometry(graph, change)
            ego = {
                "initial_pose": {"x_m": ego_xy[0], "y_m": ego_xy[1], "z_m": 0.65,
                                 "heading_rad": theta},
                "initial_speed_mps": 0.0,
                "target_speed_mps": 5.0,
            }
            change["lane_tangent_xy"] = tangent
            common = {
                "actor_registry": {"expected_count": 58, "source": "city_world_controllerArgs"},
                "ego": ego,
                "faults": [],
                "lane_change": change,
                "limits": dict(DENY_LIMITS),
                "navigation_request": {
                    "from_waypoint_id": change["from_waypoint_id"],
                    "to_waypoint_id": change["to_waypoint_id"],
                    "goal_waypoint_id": change["goal_waypoint_id"],
                },
                "request_trigger": {"type": "simulation_time", "at_s": 2.0},
                "scene": matrix["scene"],
                "schema_version": 1,
                "test_only": True,
                "tolerances": TOLERANCES,
            }

            def position(distance, lateral_offset=lateral, ego_xy=ego_xy,
                         left_normal=left_normal, tangent=tangent, theta=theta):
                return {
                    "x_m": ego_xy[0] + left_normal[0] * lateral_offset
                            + tangent[0] * distance,
                    "y_m": ego_xy[1] + left_normal[1] * lateral_offset
                            + tangent[1] * distance,
                    "z_m": 0.65,
                    "heading_rad": theta,
                }

            for role, offset, branch in (
                ("front_gap", 10.0, "front_gap_below_minimum"),
                ("rear_gap", -10.0, "rear_gap_below_minimum"),
            ):
                scenario_id = f"{role}_below_15_{direction}_{side}"
                cases.append({
                    **copy.deepcopy(common),
                    "actors": [{"def": "GRID_PARKED_001",
                                "control_mode": "physics_solid_stationary",
                                "position": position(offset)}],
                    "expected": {"expected_actor_id": "GRID_PARKED_001",
                                 "gate_branch": branch, "outcome": "deny"},
                    "scenario_id": scenario_id,
                    "stop_condition": {"type": "gate_branch_duration", "equals": branch,
                                       "duration_s": 0.75},
                })

            for kind, speed, initial_gap in (
                ("far_equal_speed", 5.0, 24.0),
                ("far_slow_vehicle", 2.0, 30.0),
            ):
                scenario_id = f"{kind}_{direction}_{side}"
                cases.append({
                    **copy.deepcopy(common),
                    "actors": [{"def": "GRID_PARKED_001",
                                "control_mode": "physics_solid_constant_velocity",
                                "position": position(initial_gap),
                                "velocity": {"speed_mps": speed,
                                             "lane_tangent_xy": tangent}}],
                    "expected": {"expected_actor_id": "GRID_PARKED_001",
                                 "gate_branch": "planner_accepted_exact_edge",
                                 "outcome": "lane_change_complete",
                                 "traffic_oracle_condition": "no_ttc"},
                    "limits": dict(COMPLETE_LIMITS),
                    "scenario_id": scenario_id,
                    "stop_condition": {"type": "completion_feedback_and_lane_stable",
                                       "lateral_tolerance_m": 0.75,
                                       "stable_window_s": 0.75},
                })

            scenario_id = f"front_and_rear_far_{direction}_{side}"
            cases.append({
                **copy.deepcopy(common),
                "actors": [
                    {"def": "GRID_PARKED_001", "control_mode": "physics_solid_stationary",
                     "position": position(38.0)},
                    {"def": "GRID_PARKED_002", "control_mode": "physics_solid_stationary",
                     "position": position(-38.0)},
                ],
                "expected": {"expected_actor_ids": ["GRID_PARKED_001", "GRID_PARKED_002"],
                             "gate_branch": "planner_accepted_exact_edge",
                             "outcome": "lane_change_complete",
                             "traffic_oracle_condition": "front_and_rear_ids"},
                "limits": dict(COMPLETE_LIMITS),
                "scenario_id": scenario_id,
                "stop_condition": {"type": "completion_feedback_and_lane_stable",
                                   "lateral_tolerance_m": 0.75,
                                   "stable_window_s": 0.75},
            })

            scenario_id = f"adjacent_lane_actor_{direction}_{side}"
            cases.append({
                **copy.deepcopy(common),
                "actors": [{"def": "GRID_PARKED_001", "control_mode": "parked_proto",
                            "position": position(-ADJACENT_REAR_OFFSET_M, 0.0)}],
                "expected": {"expected_actor_id": "GRID_PARKED_001",
                             "gate_branch": "planner_accepted_exact_edge",
                             "outcome": "lane_change_complete",
                             "traffic_oracle_condition": "adjacent_lane_excluded"},
                "limits": dict(COMPLETE_LIMITS),
                "scenario_id": scenario_id,
                "stop_condition": {"type": "completion_feedback_and_lane_stable",
                                   "lateral_tolerance_m": 0.75,
                                   "stable_window_s": 0.75},
            })
    return cases


def _dynamic_rear_case(matrix, graph, direction, side):
    template = next(case for case in matrix["cases"]
                    if case["scenario_id"] == f"open_lane_{direction}_{side}")
    scenario = copy.deepcopy(template)
    change = scenario["lane_change"]
    theta, tangent, left_normal, lateral, ego_xy = _lane_geometry(graph, change)
    scenario["ego"]["initial_pose"].update(
        x_m=ego_xy[0], y_m=ego_xy[1], z_m=0.65, heading_rad=theta,
    )
    scenario["ego"].update(initial_speed_mps=0.0, target_speed_mps=5.0)
    actor_xy = [ego_xy[0] + left_normal[0] * lateral
                - DYNAMIC_INITIAL_GAP_M * tangent[0],
                ego_xy[1] + left_normal[1] * lateral
                - DYNAMIC_INITIAL_GAP_M * tangent[1]]
    scenario["actors"] = [{
        "def": "GRID_PARKED_001",
        "control_mode": "physics_solid_constant_velocity",
        "position": {"x_m": actor_xy[0], "y_m": actor_xy[1], "z_m": 0.65,
                     "heading_rad": theta},
        "velocity": {"speed_mps": DYNAMIC_REAR_SPEED_MPS,
                     "lane_tangent_xy": tangent},
    }]
    scenario["lane_change"]["lane_tangent_xy"] = tangent
    scenario["request_trigger"] = {
        "type": "actor_gap_window",
        "actor_def": "GRID_PARKED_001",
        "gap_window_m": list(DYNAMIC_GAP_WINDOW_M),
        "lane_tangent_xy": tangent,
        "rear_speed_mps": DYNAMIC_REAR_SPEED_MPS,
        "speed_tolerance_mps": 0.5,
        "derivative_tolerance_mps": 1.0,
        "ego_speed_window_mps": [0.0, 1.0],
        "stable_window_s": 0.5,
    }
    scenario["expected"] = {
        "expected_actor_id": "GRID_PARKED_001",
        "gate_branch": "rear_ttc_below_3s",
        "measured_ego_speed_window_mps": [0.0, 1.0],
        "outcome": "deny",
    }
    scenario["stop_condition"] = {"type": "gate_branch_duration",
                                   "equals": "rear_ttc_below_3s",
                                   "duration_s": 0.75}
    scenario["limits"] = dict(DENY_LIMITS)
    scenario["scene"] = copy.deepcopy(matrix["scene"])
    scenario["scenario_id"] = f"dynamic_rear_ttc_{direction}_{side}"
    return scenario


def _pre_execution_pause_case(matrix, graph):
    """Pre-execution packet pause on the deny geometry, 3 m before the edge."""
    template = next(case for case in matrix["cases"]
                    if case["scenario_id"] == "open_lane_F_left")
    scenario = copy.deepcopy(template)
    change = scenario["lane_change"]
    theta, tangent, _left_normal, _lateral, ego_xy = _lane_geometry(graph, change)
    scenario["ego"] = {
        "initial_pose": {"x_m": ego_xy[0], "y_m": ego_xy[1], "z_m": 0.65,
                         "heading_rad": theta},
        "initial_speed_mps": 0.0,
        "target_speed_mps": 5.0,
    }
    scenario["actors"] = []
    scenario["lane_change"]["lane_tangent_xy"] = tangent
    scenario["request_trigger"] = {"type": "simulation_time",
                                   "at_s": PRE_EXECUTION_REQUEST_S}
    scenario["expected"] = {"gate_branch": "truth_snapshot_stale_or_future",
                            "outcome": "recover"}
    scenario["faults"] = [{
        "id": "pause-before-request",
        "layer": "publisher",
        "fault": "pause_publisher",
        "start_condition": {"type": "simulation_time",
                            "at_s": PRE_EXECUTION_PAUSE_START_S},
        "duration_s": PRE_EXECUTION_PAUSE_DURATION_S,
        "recovery": "restore publisher/topology and require a newer fresh complete "
                    "channel-42 packet",
    }]
    scenario["stop_condition"] = {"type": "completion_feedback_and_lane_stable",
                                  "lateral_tolerance_m": 0.75,
                                  "stable_window_s": 0.75}
    scenario["limits"] = dict(COMPLETE_LIMITS)
    scenario["scene"] = copy.deepcopy(matrix["scene"])
    scenario["scenario_id"] = "publisher_pause_before_edge_execution_F"
    return scenario


def build_matrix():
    matrix = json.loads(MATRIX.read_text(encoding="utf-8"))
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    opens = [copy.deepcopy(case) for case in matrix["cases"]
             if case["scenario_id"].startswith("open_lane_")]
    for case in opens:
        case["limits"] = dict(COMPLETE_LIMITS)
        case["scene"] = copy.deepcopy(matrix["scene"])
    faults = [copy.deepcopy(case) for case in matrix["cases"] if case.get("faults")]
    for index, case in enumerate(faults):
        case["limits"] = dict(FAULT_LIMITS)
        case["scene"] = copy.deepcopy(matrix["scene"])
        if case["scenario_id"] == "publisher_pause_before_edge_execution_F":
            faults[index] = _pre_execution_pause_case(matrix, graph)
    dynamic = [_dynamic_rear_case(matrix, graph, "F", "left"),
               _dynamic_rear_case(matrix, graph, "B", "right")]
    matrix["cases"] = opens + _lane_cases(matrix, graph) + dynamic + faults
    return matrix


def render(matrix):
    return json.dumps(matrix, indent=2, sort_keys=True) + "\n"


def write_matrix(matrix):
    """Write the generated JSON with LF endings and no BOM on every platform."""
    with MATRIX.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(render(matrix))


def main():
    matrix = build_matrix()
    write_matrix(matrix)
    print(f"wrote {len(matrix['cases'])} scenarios: 4 open, 24 traffic, "
          "2 dynamic TTC, 7 fault")


if __name__ == "__main__":
    main()
