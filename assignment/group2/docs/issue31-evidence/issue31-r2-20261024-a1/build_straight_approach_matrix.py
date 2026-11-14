"""Build the phase 2 straight 8 m/s approach case (issue 31 item B).

Copied from docs/issue29-evidence/issue29-round4-20261023-d1/build_approach_matrix.py
and adapted. The issue22 matrix itself is not touched: this writes a new matrix
next to it.

Geometry (chosen by pick_straight_road.py, see PHASE2_PREREGISTRATION.md):

* road G_V_D_4_5, lane F1 -> F0 (change_right) at F1:00008 -> F0:00010;
* ego starts 3.5 m before the lane-change edge at rest, navigation cap 8 m/s
  (ego.target_speed_mps, which the runner exports as the test speed);
* the lane change completes about 25 m later, and the straight target lane then
  runs 97.5 m to the end of the road with no lane-change edge and a curvature
  cap of 25 m/s;
* a physics_solid_stationary box sits in the target lane with a 40 m bumper gap
  at completion. Its collidable rear face is 2.1 m behind the node origin
  (lane_change_scenario_runtime._physics_solid_export).
"""
from __future__ import annotations

import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]
TEMPLATE = ROOT / "examples/webots_demo/scenarios/issue22_city_matrix.json"
TEMPLATE_CASE = "far_slow_vehicle_F_left"
SCHEMA = ROOT / "examples/webots_demo/schemas/issue22_scenario.schema.json"
OUT = HERE / "straight_approach_matrix.json"

SCENARIO_ID = "straight_080mps_F0"
ROAD_ID = "G_V_D_4_5"
FROM_LANE = "G_V_D_4_5:F1"
TO_LANE = "G_V_D_4_5:F0"
FROM_WAYPOINT = "G_V_D_4_5:F1:00020"
TO_WAYPOINT = "G_V_D_4_5:F0:00022"
GOAL_WAYPOINT = "G_V_D_4_5:F0:00042"
LANE_X = 148.25
EGO_X = 144.75
EGO_START_Y = 232.0698 - 3.5
HEADING = 1.570796
FRONT_OVERHANG_M = 3.6775
ACTOR_REAR_M = 2.1
LANE_CHANGE_LENGTH_M = 25.0
COMPLETION_GAP_M = 40.0
TARGET_SPEED_MPS = 8.0


def main() -> int:
    matrix = json.loads(TEMPLATE.read_text(encoding="utf-8"))
    template = next(case for case in matrix["cases"]
                    if case["scenario_id"] == TEMPLATE_CASE)
    case = json.loads(json.dumps(template))

    completion_y = EGO_START_Y + LANE_CHANGE_LENGTH_M
    actor_face_y = completion_y + COMPLETION_GAP_M
    actor_y = actor_face_y + ACTOR_REAR_M

    case["scenario_id"] = SCENARIO_ID
    case["ego"] = {
        "initial_pose": {"x_m": EGO_X, "y_m": round(EGO_START_Y, 4), "z_m": 0.65,
                         "heading_rad": HEADING},
        "initial_speed_mps": 0.0,
        "target_speed_mps": TARGET_SPEED_MPS,
    }
    case["actors"] = [{
        "control_mode": "physics_solid_stationary",
        "def": "GRID_PARKED_001",
        "position": {"heading_rad": HEADING, "x_m": LANE_X,
                     "y_m": round(actor_y, 4), "z_m": 0.65},
    }]
    case["lane_change"] = {
        "direction": "F",
        "from_lane_id": FROM_LANE,
        "from_waypoint_id": FROM_WAYPOINT,
        "goal_waypoint_id": GOAL_WAYPOINT,
        "lane_tangent_xy": [0.0, 1.0],
        "road_id": ROAD_ID,
        "side": "right",
        "target_lane_reference_xy_m": [LANE_X, 237.9767],
        "to_lane_id": TO_LANE,
        "to_waypoint_id": TO_WAYPOINT,
    }
    case["navigation_request"] = {
        "from_waypoint_id": FROM_WAYPOINT,
        "goal_waypoint_id": GOAL_WAYPOINT,
        "to_waypoint_id": TO_WAYPOINT,
    }
    case["request_trigger"] = {"at_s": 2.0, "type": "simulation_time"}
    case["limits"] = {"simulation_time_s": 25.0, "wall_time_s": 420.0}
    case["stop_condition"] = {"type": "simulation_time", "at_s": 25.0}
    case["expected"] = {
        "gate_branch": "planner_accepted_exact_edge",
        "outcome": "lane_change_complete",
        "expected_actor_id": "GRID_PARKED_001",
    }
    case["tolerances"] = dict(template["tolerances"])

    output = {
        "matrix_schema_version": matrix["matrix_schema_version"],
        "title": "Issue #31 round 2 - straight 8 m/s approach on G_V_D_4_5",
        "scene": matrix["scene"],
        "cases": [case],
    }
    OUT.write_text(json.dumps(output, indent=1) + "\n", encoding="utf-8", newline="\n")

    try:
        import jsonschema
    except ImportError:
        jsonschema = None
    if jsonschema is not None:
        jsonschema.validate(case, json.loads(SCHEMA.read_text(encoding="utf-8")))
        print("schema validation: OK")

    print(json.dumps({
        "out": str(OUT),
        "ego_start_y_m": EGO_START_Y,
        "completion_y_m": completion_y,
        "actor_face_y_m": actor_face_y,
        "actor_origin_y_m": actor_y,
        "bumper_gap_at_completion_m": COMPLETION_GAP_M,
        "remaining_straight_m": 300.0 - completion_y,
    }, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
