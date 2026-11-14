"""Build the round-4 approach matrix from the issue22 template.

Template: far_slow_vehicle_F_left (target lane x = -155.25, actor
GRID_PARKED_001). Only the actor control mode/position/speed, the ego start pose
and speed, the navigation goal and the limits/stop condition change; the lane
change edge, the scene hashes and the tolerances are the template's.

The geometry is the one derived by derive_approach_geometry.py:
ego start s = 44.0429 (y = -82.9571), actor s = 85.4204 (y = -41.5796),
goal = F1:00035 (end of the target lane).
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
HERE = pathlib.Path(__file__).resolve().parent
TEMPLATE = ROOT / "examples/webots_demo/scenarios/issue22_city_matrix.json"
TEMPLATE_CASE = "far_slow_vehicle_F_left"
OUT = HERE / "approach_matrix.json"
SCHEMA = ROOT / "examples/webots_demo/schemas/issue22_scenario.schema.json"

GOAL_WAYPOINT = "G_V_B_2_3:F1:00035"


def main() -> int:
    geometry = json.loads((HERE / "approach_geometry.json").read_text(encoding="utf-8"))
    matrix = json.loads(TEMPLATE.read_text(encoding="utf-8"))
    template = next(case for case in matrix["cases"]
                    if case["scenario_id"] == TEMPLATE_CASE)
    template = json.loads(json.dumps(template))
    ego_y = float(geometry["y_m"]["ego_start"])
    actor_y = float(geometry["y_m"]["actor"])
    actor_x = float(template["actors"][0]["position"]["x_m"])
    assert abs(actor_x - (-155.24999311861413)) < 1e-6

    cases = []
    for scenario_id, target_speed in (("approach_static_F_left_5mps", 5.0),
                                      ("approach_static_F_left_8mps", 8.0)):
        case = json.loads(json.dumps(template))
        case["scenario_id"] = scenario_id
        case["ego"]["initial_pose"]["y_m"] = ego_y
        case["ego"]["initial_speed_mps"] = 0.0
        case["ego"]["target_speed_mps"] = target_speed
        case["actors"] = [{
            "control_mode": "physics_solid_stationary",
            "def": "GRID_PARKED_001",
            "position": {
                "heading_rad": 1.570796,
                "x_m": actor_x,
                "y_m": actor_y,
                "z_m": 0.65,
            },
        }]
        case["navigation_request"]["goal_waypoint_id"] = GOAL_WAYPOINT
        case["limits"] = {"simulation_time_s": 30.0, "wall_time_s": 500.0}
        case["stop_condition"] = {"type": "simulation_time", "at_s": 30.0}
        case["expected"] = {
            "gate_branch": "planner_accepted_exact_edge",
            "outcome": "lane_change_complete",
            "expected_actor_id": "GRID_PARKED_001",
        }
        case["tolerances"] = dict(template["tolerances"])
        cases.append(case)

    output = {
        "matrix_schema_version": matrix["matrix_schema_version"],
        "title": "Issue #29 round 4 - approach a stationary lead car after the lane change",
        "scene": matrix["scene"],
        "cases": cases,
    }
    OUT.write_text(json.dumps(output, indent=1) + "\n", encoding="utf-8", newline="\n")

    try:
        import jsonschema
    except ImportError:
        jsonschema = None
    if jsonschema is not None:
        schema = json.loads(SCHEMA.read_text(encoding="utf-8"))
        for case in cases:
            jsonschema.validate(case, schema)
        print("schema validation: OK")
    print(json.dumps({
        "out": str(OUT),
        "cases": [{"scenario_id": case["scenario_id"],
                   "ego_y_m": case["ego"]["initial_pose"]["y_m"],
                   "target_speed_mps": case["ego"]["target_speed_mps"],
                   "actor_y_m": case["actors"][0]["position"]["y_m"],
                   "actor_mode": case["actors"][0]["control_mode"],
                   "goal": case["navigation_request"]["goal_waypoint_id"],
                   "limits": case["limits"],
                   "stop_condition": case["stop_condition"]}
                  for case in cases],
    }, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
