"""Original start profile and 12 EXIT compatibility with the vision entry."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
WEBOTS = ROOT / "examples" / "webots_demo"
for _path in (WEBOTS / "controllers" / "group2_demo", WEBOTS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_coverage
import destination_routes
import junction_plan
import parking_destinations
import start_profiles
import vision_navigation_runtime as vnr

CITY_POSE = (-301.68114796640856, -148.19999999925815, 0.0)
CITY_STATE = SimpleNamespace(timestamp=0.0, speed_mps=0.0,
                             position=CITY_POSE[:2], heading_rad=CITY_POSE[2])
VISION_STATE = SimpleNamespace(timestamp=0.0, speed_mps=0.0,
                               position=(-1.75, -300.0),
                               heading_rad=math.pi / 2)


@pytest.fixture(scope="module")
def graph():
    loaded, source, sha = junction_plan.load_graph()
    return loaded, source, sha


def _runtime(graph, env):
    loaded, source, sha = graph
    return vnr.VisionNavigationRuntime(
        loaded, graph_source=source, graph_sha256=sha, environ=env)


def test_two_declared_start_profiles_and_their_worlds():
    assert set(start_profiles.PROFILE_IDS) == {"vision_default", "city_default"}
    for profile_id, profile in start_profiles.PROFILES.items():
        world = start_profiles.profile_world(profile)
        assert world.is_file(), f"{profile_id} world is missing"
        meta = json.loads(world.with_suffix(".meta.json").read_text(encoding="utf-8"))
        assert meta.get("controller_argument") == "vision_navigation"
        if profile_id == "city_default":
            assert meta.get("start_profile") == "city_default"
            assert meta.get("expected_lane") == "G_H_2_A_B:F0"
            assert meta.get("original_ego_pose")[:2] == pytest.approx(
                list(CITY_POSE[:2]))


def test_the_city_pose_is_the_original_world_pose_and_its_lane(graph):
    graph, _source, _sha = graph
    identity = destination_routes.lane_identity(graph, CITY_POSE)
    assert identity["lane_id"] == "G_H_2_A_B:F0"
    assert identity["distance_m"] <= start_profiles.START_POSE_TOLERANCE_M
    # The original world has exactly this ego translation.
    world = (WEBOTS / "worlds" / "group2_city_demo_baseline.wbt").read_text(
        encoding="utf-8")
    assert "-301.68114796640856 -148.19999999925815" in world


def test_the_twelve_exit_ids_are_preserved_in_catalogue_order(graph):
    graph, _source, _sha = graph
    exits = destination_routes.original_exits()
    assert len(exits) == 12
    assert [item["id"] for item in exits] == [
        "EXIT_G_V_B_1_2", "EXIT_G_V_B_4_5", "EXIT_G_V_C_1_2",
        "EXIT_G_V_C_4_5", "EXIT_G_V_D_1_2", "EXIT_G_V_D_4_5",
        "EXIT_G_H_2_A_B", "EXIT_G_H_2_D_E", "EXIT_G_H_3_A_B",
        "EXIT_G_H_3_D_E", "EXIT_G_H_4_A_B", "EXIT_G_H_4_D_E"]
    grid = parking_destinations.grid_catalog()
    for index, item in enumerate(exits, start=1):
        assert item["exit_number"] == index
        assert item["label"].startswith(f"Exit {index}:")
        assert item["kind"] == "parking"
        assert item["parking_space_id"].startswith("PARK_")
        bay = grid[item["parking_space_id"]]
        assert item["goal_waypoint_id"] == bay["waypoint_id"]
    bays = parking_destinations.load_bays(graph)
    assert all(item["parking_space_id"] in bays for item in exits)


def test_an_exit_alias_uses_the_associated_bay_and_approach_lane(graph):
    loaded, source, sha = graph
    router = destination_routes.DestinationRouter(
        loaded, graph_source=source, graph_sha256=sha)
    plan = router.plan(CITY_POSE, "EXIT_G_V_B_1_2", route_epoch=1)
    assert plan.kind == "parking"
    assert plan.destination_id == "EXIT_G_V_B_1_2"
    assert plan.parking is not None
    assert plan.parking.destination_id == "PARK_G_V_B_1_2_R_04"
    assert plan.parking.approach_lane_id == "G_V_B_1_2:B0"
    assert plan.plan.goal_waypoint_id == plan.parking.stop_waypoint_id
    assert [(segment.junction_id, segment.connector_id)
            for segment in plan.plan.segments] == [("G_B2", "G_B2:C00011")]


def test_every_main_exit_plans_to_its_associated_bay_from_the_fixed_start(graph):
    loaded, source, sha = graph
    router = destination_routes.DestinationRouter(
        loaded, graph_source=source, graph_sha256=sha)
    start = (-1.75, -300.0, math.pi / 2)
    for exit_id in destination_routes.MAIN_EXIT_IDS:
        plan = router.plan(start, exit_id, route_epoch=1)
        assert plan.kind == "parking"
        assert plan.destination_id == exit_id
        assert plan.parking is not None
        assert plan.plan.goal_waypoint_id == plan.parking.stop_waypoint_id
        assert all(edge.get("type") not in ("change_left", "change_right")
                   for edge in plan.route["edges"])


def test_the_coverage_matrix_matches_the_graph_and_both_profiles(graph):
    _loaded, _source, sha = graph
    matrix = json.loads(destination_coverage.MATRIX_PATH.read_text(encoding="utf-8"))
    assert matrix["schema"] == "vision_navigation_coverage/v1"
    assert matrix["graph"]["sha256"] == sha
    assert matrix["rules"]["parking_exit_policy"] == \
        destination_routes.PARKING_EXIT_POLICY
    for profile_id in start_profiles.PROFILE_IDS:
        destinations = matrix["profiles"][profile_id]["destinations"]
        assert len(destinations) == 16
        assert sum(1 for key in destinations if key.startswith("EXIT_")) == 11
        for record in destinations.values():
            assert record["status"] in {
                "drive_verified", "plan_executable", "invalid_data",
                "unreachable", "unreachable_approach",
                "unreachable_lane_policy", "unsupported_geometry",
                "invalid_start", "planning_error"}
            if record["status"] == "drive_verified":
                assert record["available"] is True
                assert record["evidence"]
            else:
                assert record["available"] is False


def test_the_new_bay_and_road_goals_remain_drive_verified(graph):
    _loaded, _source, sha = graph
    coverage = destination_coverage.load_profile_coverage(sha, "vision_default")
    for destination_id in ("C2_STRAIGHT", "C2_RIGHT", "C3_RIGHT",
                           "LEFT_EXIT_DETOUR", "PARK_G_V_D_3_4_L_03"):
        assert coverage[destination_id]["status"] == "drive_verified"
        assert coverage[destination_id]["available"] is True


def test_ui_catalog_exposes_the_eleven_main_exits_in_their_own_group(graph):
    loaded, _source, sha = graph
    coverage = destination_coverage.load_profile_coverage(sha, "vision_default")
    catalogue = destination_routes.ui_catalog(
        loaded, coverage=coverage,
        profile=start_profiles.PROFILES["vision_default"])
    assert len(catalogue["original_exits"]) == 11
    assert "EXIT_G_V_C_1_2" not in {
        item["id"] for item in catalogue["original_exits"]}
    assert catalogue["profile"]["id"] == "vision_default"
    by_id = {item["id"]: item for item in catalogue["destinations"]}
    assert by_id["EXIT_G_V_B_1_2"]["group"] == "original_exit"
    assert by_id["EXIT_G_V_B_1_2"]["parking_space_id"] == "PARK_G_V_B_1_2_R_04"
    assert by_id["EXIT_G_V_B_1_2"]["status"] in {
        "plan_executable", "drive_verified"}
    assert by_id["EXIT_G_V_B_1_2"]["available"] == (
        by_id["EXIT_G_V_B_1_2"]["status"] == "drive_verified")
    # A plan-only main EXIT is visible but not selectable; after promotion it
    # becomes selectable.  The test therefore checks the contract, not a
    # moment-in-time status.
    assert by_id["EXIT_G_V_B_4_5"]["status"] in {
        "plan_executable", "drive_verified"}
    assert by_id["EXIT_G_V_B_4_5"]["available"] == (
        by_id["EXIT_G_V_B_4_5"]["status"] == "drive_verified")
    # Road goals remain in their own group.
    assert by_id["C2_RIGHT"]["group"] == "road"
    # The new mid-block bay remains the drive-verified between-cars
    # regression destination for the vision start.
    assert by_id["PARK_G_V_D_3_4_L_03"]["status"] == "drive_verified"
    assert by_id["PARK_G_V_D_3_4_L_03"]["available"] is True


def test_plan_only_destination_is_refused_without_the_explicit_test_override(graph):
    runtime = _runtime(graph, {"GROUP2_VISION_NAV_START_PROFILE": "city_default"})
    result = runtime.handle_request(
        {"request_id": "go", "action": "navigate",
         "destination_id": "C2_RIGHT"}, CITY_STATE)
    assert result["accepted"] is False
    assert result["reason"] == "not_drive_verified"
    assert runtime.plan is None


def test_plan_only_road_destination_can_be_explored_only_with_the_test_override(graph):
    runtime = _runtime(graph, {
        "GROUP2_VISION_NAV_START_PROFILE": "city_default",
        "GROUP2_VISION_NAV_TEST_FAULTS": "1",
        "GROUP2_VISION_NAV_ALLOW_PLAN_ONLY": "1"})
    result = runtime.handle_request(
        {"request_id": "go", "action": "navigate",
         "destination_id": "C2_RIGHT"}, CITY_STATE)
    assert result["accepted"] is True
    assert result["kind"] == "road"
    assert runtime.plan_only_overrides[-1]["destination_id"] == "C2_RIGHT"


def test_the_retained_c12_is_not_part_of_the_main_menu_or_a_main_request(graph):
    runtime = _runtime(graph, {})
    assert destination_routes.MAIN_EXIT_IDS == (
        "EXIT_G_V_B_1_2", "EXIT_G_V_B_4_5", "EXIT_G_V_C_4_5",
        "EXIT_G_V_D_1_2", "EXIT_G_V_D_4_5", "EXIT_G_H_2_A_B",
        "EXIT_G_H_2_D_E", "EXIT_G_H_3_A_B", "EXIT_G_H_3_D_E",
        "EXIT_G_H_4_A_B", "EXIT_G_H_4_D_E")
    catalogue = destination_routes.ui_catalog(
        runtime.graph, coverage={},
        profile=start_profiles.PROFILES["vision_default"])
    assert "EXIT_G_V_C_1_2" not in {
        item["id"] for item in catalogue["destinations"]}
    result = runtime.handle_request(
        {"request_id": "go", "action": "navigate",
         "destination_id": "EXIT_G_V_C_1_2"}, VISION_STATE)
    assert result["accepted"] is False
    assert result["reason"] == "coverage_matrix_missing"


def test_a_profile_mismatch_is_refused_instead_of_replanned(graph):
    runtime = _runtime(graph, {
        "GROUP2_VISION_NAV_START_PROFILE": "city_default",
        "GROUP2_VISION_NAV_TEST_FAULTS": "1",
        "GROUP2_VISION_NAV_ALLOW_PLAN_ONLY": "1"})
    result = runtime.handle_request(
        {"request_id": "go", "action": "navigate",
         "destination_id": "EXIT_G_V_B_1_2"}, VISION_STATE)
    assert result["accepted"] is False
    assert result["reason"] == "start_profile_mismatch"
    assert runtime.plan is None
