"""Issue 31 item B: the straight 8 m/s approach scenario is well formed.

The case under test is the phase 2 evidence matrix
(`docs/issue31-evidence/issue31-r2-20261024-a1/straight_approach_matrix.json`).
These tests do not need Webots: they check the scenario through the harness's own
case validator, recompute the approach segment's curvature with the planner and
recompute the bumper geometry from the 2.1 m physics-Solid rear offset.
"""

from __future__ import annotations

import importlib.util
import itertools
import json
import math
import pathlib

import pytest

from group2_autonomy.planning.basic_planner import BasicPlanner

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
EVIDENCE = REPO_ROOT / "docs" / "issue31-evidence" / "issue31-r2-20261024-a1"
MATRIX = EVIDENCE / "straight_approach_matrix.json"
GRAPH = REPO_ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json"
RUNNER = REPO_ROOT / "examples/webots_demo/tools/run_issue22_scenario.py"

FRONT_OVERHANG_M = 3.6775
ACTOR_REAR_M = 2.1
APPROACH_GAP_M = 40.0
CASE_ID = "straight_080mps_F0"


@pytest.fixture(scope="module")
def case() -> dict:
    matrix = json.loads(MATRIX.read_text(encoding="utf-8"))
    matches = [item for item in matrix["cases"] if item["scenario_id"] == CASE_ID]
    assert len(matches) == 1
    return matches[0]


def _runner_module():
    spec = importlib.util.spec_from_file_location("issue22_scenario_runner", RUNNER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_scenario_passes_the_harness_case_validator(case: dict) -> None:
    errors = _runner_module()._validate_case(case, CASE_ID)
    assert errors == []


def test_the_ego_is_stationary_and_capped_at_8(case: dict) -> None:
    assert case["ego"]["initial_speed_mps"] == 0.0
    assert case["ego"]["target_speed_mps"] == 8.0


def test_the_actor_is_a_physics_solid_in_the_approach_lane(case: dict) -> None:
    actor = case["actors"][0]
    assert actor["control_mode"] == "physics_solid_stationary"
    assert actor["position"]["x_m"] == 148.25
    assert case["lane_change"]["to_lane_id"] == "G_V_D_4_5:F0"


def test_the_initial_bumper_gap_uses_the_2_1_m_rear_offset(case: dict) -> None:
    actor = case["actors"][0]["position"]
    ego = case["ego"]["initial_pose"]
    actor_rear_face = float(actor["y_m"]) - ACTOR_REAR_M
    ego_front = float(ego["y_m"]) + FRONT_OVERHANG_M
    initial_gap = actor_rear_face - ego_front
    completion_gap = initial_gap - 25.0

    # 61.32 m at standstill, 36.32 m at the modelled completion point: the
    # scenario builder placed the actor face 40 m past completion measured
    # from the origin, so the bumper gap is 3.6775 m smaller (see
    # PHASE2_RESULT.md, geometry correction).
    assert initial_gap == pytest.approx(61.32, abs=0.01)
    assert completion_gap == pytest.approx(36.32, abs=0.01)
    # The actor body must stay inside the road (y = 300 is its end).
    assert float(actor["y_m"]) + ACTOR_REAR_M <= 300.0


def test_the_approach_segment_is_straight_and_not_curvature_limited(case: dict) -> None:
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    waypoints = graph["waypoints"]
    lanes = graph["lanes"]
    edge_types = {(edge["from"], edge["to"]): edge["type"] for edge in graph["edges"]}

    lane_ids = lanes["G_V_D_4_5:F0"]["waypoint_ids"]
    start = lane_ids.index("G_V_D_4_5:F0:00022")
    window = lane_ids[start:start + 22]
    points = tuple((float(waypoints[item]["x"]), float(waypoints[item]["y"]))
                   for item in window)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                 for a, b in itertools.pairwise(points))
    assert length >= 60.0
    assert all(edge_types.get((a, b)) == "follow"
               for a, b in itertools.pairwise(window))

    cap = BasicPlanner(cruise_speed_mps=25.0)._speed_from_path_curvature(points)
    assert cap >= 8.0
