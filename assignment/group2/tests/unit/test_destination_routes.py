"""Destination planning on the real city graph: classification and start lane.

These tests use the checked-in graph and the accepted no-lane-change policy.
They pin the four outcomes the normal entry must distinguish: a direct legal
route, a shorter illegal route with a legal detour, a topologically reachable
destination the accepted policy cannot execute, and a genuine no-route.
"""
from __future__ import annotations

import itertools
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan


@pytest.fixture(scope="module")
def router():
    graph, source, sha = junction_plan.load_graph()
    return destination_routes.DestinationRouter(graph, graph_source=source, graph_sha256=sha)


F0_POSE = (-1.75, -300.0, 1.5707963267948966)
F1_POSE = (-5.25, -300.0, 1.5707963267948966)
BETWEEN_POSE = (-3.5, -300.0, 1.5707963267948966)


def _connectors(plan):
    return [(segment.junction_id, segment.connector_id) for segment in plan.plan.segments]


def test_direct_route_from_the_current_lane(router):
    result = router.plan(F0_POSE, "C2_STRAIGHT", route_epoch=1)
    assert result.classification == "direct_legal"
    assert result.start["lane_id"] == "G_V_C_1_2:F0"
    assert result.start["start_waypoint_id"] == "G_V_C_1_2:F0:00000"
    assert _connectors(result) == [("G_C2", "G_C2:C00073")]
    assert result.shorter_illegal is None


def test_two_junction_route_keeps_the_exit_entry_continuity(router):
    result = router.plan(F0_POSE, "C3_RIGHT", route_epoch=1)
    assert result.classification == "direct_legal"
    first, second = result.plan.segments
    assert first.exit_lane_id == second.entry_lane_id


def test_shorter_illegal_route_is_replaced_by_the_legal_detour(router):
    result = router.plan(F0_POSE, "LEFT_EXIT_DETOUR", route_epoch=1)
    assert result.classification == "legal_detour"
    assert result.shorter_illegal is not None
    assert result.shorter_illegal["forbidden_edge_count"] > 0
    assert "change_left" in result.shorter_illegal["forbidden_types"]
    assert result.shorter_illegal["estimated_travel_time_s"] < \
        result.route["estimated_travel_time_s"]
    assert _connectors(result) == [
        ("G_C2", "G_C2:C00073"),
        ("G_C3", "G_C3:C00102"),
        ("G_D3", "G_D3:C00197"),
        ("G_D2", "G_D2:C00164"),
        ("G_C2", "G_C2:C00100"),
    ]


def test_the_same_junction_is_distinguished_by_occurrence_and_station(router):
    result = router.plan(F0_POSE, "LEFT_EXIT_DETOUR", route_epoch=7)
    occurrences = result.occurrences
    c2 = [item for item in occurrences if item["junction_id"] == "G_C2"]
    assert [item["occurrence"] for item in c2] == [1, 2]
    assert sorted(item["index"] for item in c2) == [0, 4]
    # Station ranges must be strictly increasing so the phase machine cannot jump
    # from the first C2 pass to the second.
    for previous, following in itertools.pairwise(occurrences):
        assert following["entry_station_m"] >= previous["entry_station_m"]
    assert c2[0]["exit_station_m"] < c2[1]["entry_station_m"]
    assert result.plan.route_epoch == 7
    assert result.plan.segments[-1].route_epoch == 7


def test_left_lane_cannot_take_the_right_turn_but_is_not_called_unreachable(router):
    with pytest.raises(destination_routes.DestinationError) as error:
        router.plan(F1_POSE, "C2_RIGHT", route_epoch=1)
    assert error.value.reason == "not_executable"
    assert "topologically reachable" in str(error.value)


def test_a_pose_between_lanes_is_refused_instead_of_snapped(router):
    with pytest.raises(destination_routes.DestinationError) as error:
        router.plan(BETWEEN_POSE, "C2_STRAIGHT", route_epoch=1)
    assert error.value.reason == "start_lane_ambiguous"
    assert "G_V_C_1_2:F0" in str(error.value)
    assert "G_V_C_1_2:F1" in str(error.value)


def test_parking_and_unknown_destinations_are_rejected_explicitly(router):
    with pytest.raises(destination_routes.DestinationError) as parking:
        router.plan(F0_POSE, "PARK_01", route_epoch=1)
    assert parking.value.reason == "unsupported_destination"
    with pytest.raises(destination_routes.DestinationError) as unknown:
        router.plan(F0_POSE, "NOT_A_DESTINATION", route_epoch=1)
    assert unknown.value.reason == "unknown_destination"


def test_every_planned_segment_passed_the_geometry_checks(router):
    result = router.plan(F0_POSE, "LEFT_EXIT_DETOUR", route_epoch=1)
    for segment in result.plan.segments:
        assert segment.geometry["passed"] is True
        assert segment.geometry["steering_within_limit"] is True
        assert segment.geometry["endpoints"]["passed"] is True


# -- parking destinations -----------------------------------------------------

PARK_BAY = "PARK_G_V_D_3_4_L_03"


def test_the_validated_parking_bay_is_forward_only_and_clear(router):
    approach = router.parking_bays[PARK_BAY]
    validation = approach.validation
    assert validation["passed"] is True
    assert validation["forward_only"] is True
    assert validation["final_body_inside_bay"] is True
    assert validation["steering_needed_rad"] <= validation["steering_limit_rad"]
    assert validation["swept_body_clearance_m"] >= 0.25
    assert validation["final_body_clearance_m"] >= 0.30
    assert validation["approach_lane_left_offset_m"] > 0.0


def test_the_parking_route_uses_the_shared_junction_exit_rule(router):
    result = router.plan(F0_POSE, PARK_BAY, route_epoch=1)
    assert result.kind == "parking"
    assert result.classification == "parking_junction_exit_select"
    assert [segment.junction_id for segment in result.plan.segments] == [
        "G_C2", "G_D2", "G_D3"]
    assert [segment.action for segment in result.plan.segments] == [
        "right", "left", "straight"]
    assert result.plan.segments[-1].exit_lane_id == "G_V_D_3_4:F2"
    assert result.parking.approach_lane_id == "G_V_D_3_4:F2"
    for edge in result.route["edges"]:
        assert edge.get("type") not in ("change_left", "change_right")
    # The bay stop is the route goal and the authored entry is on the route.
    assert result.plan.goal_waypoint_id == "PARK_G_V_D_3_4_L_03:016"
    ids = [item["id"] for item in result.route["waypoints"]]
    assert "G_V_D_3_4:F2:00013" in ids


def test_the_catalogue_distinguishes_available_occupied_blocked_and_unvalidated(router):
    catalogue = destination_routes.ui_catalog(router.graph, router.parking_bays)
    by_id = {item["id"]: item for item in catalogue["parking_spaces"]}
    assert by_id["PARK_G_V_D_3_4_L_03"]["available"] is True
    assert by_id["PARK_G_V_D_3_4_L_03"]["label"].startswith("Park:")
    assert by_id["PARK_G_V_D_3_4_L_01"]["available"] is False
    assert by_id["PARK_G_V_D_3_4_L_01"]["reason"] == "occupied"
    assert by_id["PARK_G_V_D_3_4_L_02"]["reason"] == "blocked_approach"
    assert by_id["PARK_G_V_D_3_4_L_00"]["reason"] == "unsupported_bay"
    assert by_id["PARK_G_V_D_3_4_L_00"]["status"] == "available"
    # The same catalogue carries the road goals unchanged.
    assert {item["id"] for item in catalogue["exits"]} == {
        "C2_STRAIGHT", "C2_RIGHT", "C3_RIGHT", "LEFT_EXIT_DETOUR"}


def test_occupied_blocked_and_unvalidated_bays_are_refused_with_a_reason(router):
    with pytest.raises(destination_routes.DestinationError) as occupied:
        router.plan(F0_POSE, "PARK_G_V_D_3_4_L_01", route_epoch=1)
    assert occupied.value.reason == "parking_occupied"
    with pytest.raises(destination_routes.DestinationError) as blocked:
        router.plan(F0_POSE, "PARK_G_V_D_3_4_L_02", route_epoch=1)
    assert blocked.value.reason == "parking_blocked_approach"
    with pytest.raises(destination_routes.DestinationError) as unvalidated:
        router.plan(F0_POSE, "PARK_G_V_D_3_4_L_00", route_epoch=1)
    assert unvalidated.value.reason == "unsupported_destination"
