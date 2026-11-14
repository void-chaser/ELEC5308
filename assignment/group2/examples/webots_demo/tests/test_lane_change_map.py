"""Audits for the generated lane-change rules against the checked-in city map."""
from __future__ import annotations

import copy
import hashlib
import json
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(CONTROLLER), str(TOOLS)]

import generate_grid_roads as grid
import generate_webots_waypoints as waypoint_generator
from lane_change_map import (
    boundary_record,
    directed_permission_ranges,
    sha256_file,
    validate_policy,
    validated_graph_map,
)
from merge_navigation_destinations import merge_navigation_destinations
from navigation_route_planner import graph_with_safe_lane_changes

# The hash chain is bound to the preserved baseline bytes, not to the promoted demo world.
WORLD = ROOT / "examples" / "webots_demo" / "worlds" / "group2_city_demo_baseline.wbt"
POLICY_FILE = WORLD.with_suffix(".lane_change_policy.json")
GRAPH_FILE = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_demo_waypoints.json"
CITY_GRAPH = json.loads(GRAPH_FILE.read_text(encoding="utf-8"))
POLICY = json.loads(POLICY_FILE.read_text(encoding="utf-8"))


def _balanced_body(text: str, pattern: str) -> str:
    match = re.search(pattern, text)
    assert match, f"missing generated shape pattern {pattern}"
    opening = text.find("{", match.start())
    depth = 1
    for index in range(opening + 1, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return text[opening + 1:index]
    raise AssertionError("unclosed generated shape")


def _shape_geometry(text: str, name: str) -> tuple[list[float], list[int]]:
    body = _balanced_body(text, rf"DEF\s+{re.escape(name)}\s+Shape\s*\{{")
    points = re.search(r"coord\s+Coordinate\s*\{\s*point\s*\[(.*?)\]", body, re.DOTALL)
    indices = re.search(r"coordIndex\s*\[(.*?)\]", body, re.DOTALL)
    assert points and indices, name
    return ([float(value) for value in re.findall(waypoint_generator.FLOAT, points.group(1))],
            [int(value) for value in re.findall(r"-?\d+", indices.group(1))])


def test_checked_in_city_roads_and_marking_meshes_match_generator(tmp_path):
    roads, connected = grid.build_roads()
    generated_text = grid.world_text("intersections", roads, connected)
    generated_file = tmp_path / "generated_city.wbt"
    generated_file.write_text(generated_text, encoding="utf-8")
    actual_roads, actual_junctions = waypoint_generator.parse_world(WORLD)
    generated_roads, generated_junctions = waypoint_generator.parse_world(generated_file)

    assert len(actual_roads) == len(generated_roads) == 24
    assert len(actual_junctions) == len(generated_junctions) == 9
    assert actual_junctions == generated_junctions
    for road_id in sorted(generated_roads):
        actual = actual_roads[road_id]
        generated = generated_roads[road_id]
        for key in ("start_junction", "end_junction", "number_of_lanes",
                    "number_of_forward_lanes", "width_m", "speed_mps"):
            assert actual[key] == generated[key]
        for actual_point, generated_point in zip(
            actual["centerline"], generated["centerline"], strict=True,
        ):
            assert actual_point == pytest.approx(generated_point)
        assert actual["number_of_forward_lanes"] == actual["number_of_lanes"] // 2

    actual_text = WORLD.read_text(encoding="utf-8")
    layers = (
        "GRID_ASPHALT", "GRID_YELLOW", "GRID_WHITE", "GRID_ZEBRA",
        "GRID_CURB", "GRID_CONCRETE", "GRID_CURB_VERTICAL",
        "GRID_CONCRETE_VERTICAL", "GRID_CURB_BOTTOM", "GRID_CONCRETE_BOTTOM",
    )
    digests = {}
    for layer in layers:
        actual_geometry = _shape_geometry(actual_text, layer)
        generated_geometry = _shape_geometry(generated_text, layer)
        assert actual_geometry == generated_geometry, layer
        coordinates, indices = actual_geometry
        payload = json.dumps([coordinates, indices], separators=(",", ":")).encode()
        digests[layer] = (len(coordinates) // 3, hashlib.sha256(payload).hexdigest())
    # Verified Phase-3 authored city meshes (also checked byte-for-byte above).
    assert digests["GRID_ASPHALT"][0] == 5844
    assert digests["GRID_YELLOW"][0] == 480
    assert digests["GRID_WHITE"][0] == 8656
    assert digests["GRID_ZEBRA"][0] == 1920
    assert digests["GRID_CURB"][0] == digests["GRID_CONCRETE"][0] == 5684
    # Road.lines is empty in this scene; the mesh is the marking evidence.
    assert len(re.findall(r"(?m)^\s*lines\s*\[\s*\]", actual_text)) == 24
    actual_ego = _balanced_body(actual_text, r"DEF\s+EGO_GROUP2_RED_CAR\s+BmwX5\s*\{")
    generated_ego = _balanced_body(generated_text, r"DEF\s+EGO_GROUP2_RED_CAR\s+BmwX5\s*\{")
    for body in (actual_ego, generated_ego):
        assert re.search(r'controllerArgs\s*\[\s*"navigation_guidance"\s*\]', body)
        assert re.search(r'name\s+"lane_change_truth_receiver"\s+channel\s+42', body)
    assert "DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot" in actual_text
    assert "DEF GRID_LANE_CHANGE_TRUTH_SUPERVISOR Robot" in generated_text
    truth_robot = _balanced_body(actual_text, r"DEF\s+GRID_LANE_CHANGE_TRUTH_SUPERVISOR\s+Robot\s*\{")
    # Webots omits default Emitter fields when saving; omitted values
    # are equivalent to the explicitly generated unlimited (-1) values.
    emitter = _balanced_body(truth_robot, r"Emitter\s*\{")
    for name in ("range", "baudRate"):
        match = re.search(rf"\b{name}\s+(-?\d+(?:\.\d+)?)", emitter)
        assert match is None or float(match.group(1)) == -1.0

    actor_mesh = grid.Mesh()
    grid.road_meshes(actor_mesh, roads, True)
    actor_defs = [f"GRID_PARKED_{index:03d}"
                  for index in range(1, len(actor_mesh.parking_cars) + 1)]
    # The baseline is a byte-identical compatibility copy; the policy keeps the
    # authored world's recorded name.
    assert grid.build_policy(roads, WORLD, actor_defs,
                             source_world_file="group2_city_demo.wbt") == POLICY


def test_lane_change_policy_validates_against_real_city_map_and_world_hash():
    assert validate_policy(POLICY, graph=CITY_GRAPH, world_path=WORLD) == (True, None)
    assert validated_graph_map(CITY_GRAPH, WORLD, POLICY_FILE) == (True, None)
    navigation_file = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
    navigation_graph = json.loads(navigation_file.read_text(encoding="utf-8"))
    assert validated_graph_map(navigation_graph, WORLD, POLICY_FILE) == (True, None)
    assert len(POLICY["roads"]) == 24
    assert len(POLICY["crossings"]) == 152
    assert POLICY["schema_version"] == 2
    assert CITY_GRAPH["lane_change_map"]["boundary_count"] == 152
    assert len(POLICY["actor_defs"]) == 58
    world_actor_defs = re.findall(r"(?m)^DEF\s+(GRID_PARKED_\d{3})\s+", WORLD.read_text(encoding="utf-8"))
    assert sorted(world_actor_defs) == POLICY["actor_defs"]
    assert all(record["marking_type"] == "dashed_white"
               and record["crossing_permission"] == "allowed"
               and record["evidence"]["marking_layer"] == "GRID_WHITE"
               for record in POLICY["crossings"])
    marking_evidence = {entry["boundary_type"]: entry for entry in POLICY["marking_evidence"]}
    assert marking_evidence["same_direction_lane_divider"]["marking_layers"] == ["GRID_WHITE"]
    assert marking_evidence["opposing_traffic_divider"]["crossing_permission"] == "prohibited"
    assert marking_evidence["opposing_traffic_divider"]["marking_layers"] == ["GRID_YELLOW"]
    assert marking_evidence["outer_road_edge_and_curb"]["crossing_permission"] == "prohibited"
    assert marking_evidence["junction_and_crosswalk"]["crossing_permission"] == "prohibited"


def test_directed_white_dash_rules_cover_adjacent_same_direction_pairs_only():
    expected_count = 0
    for lane_id, lane in CITY_GRAPH["lanes"].items():
        for side, key, reverse_key in (
            ("left", "adjacent_left_lane", "adjacent_right_lane"),
            ("right", "adjacent_right_lane", "adjacent_left_lane"),
        ):
            target = lane.get(key)
            if target is None:
                continue
            expected_count += 1
            other = CITY_GRAPH["lanes"][target]
            assert lane["road_id"] == other["road_id"]
            assert lane["direction"] == other["direction"]
            assert other[reverse_key] == lane_id
            rule = boundary_record(CITY_GRAPH, lane_id, target, side)
            assert rule is not None
            assert rule["longitudinal_range_m"][0] >= 20.0
            length = CITY_GRAPH["roads"][lane["road_id"]]["length_m"]
            assert rule["longitudinal_range_m"][1] <= length - 45.0 + 1e-4
    assert expected_count == 152

    forward = "G_V_C_2_3:F0"
    backward = "G_V_C_2_3:B0"
    assert boundary_record(CITY_GRAPH, forward, backward, "left") is None  # double yellow
    assert boundary_record(CITY_GRAPH, forward, "G_V_C_2_3:F2", "left") is None  # non-adjacent
    assert boundary_record(CITY_GRAPH, forward, "G_V_C_2_3:F1", "right") is None  # wrong side
    assert boundary_record(CITY_GRAPH, "G_V_B_1_2:F0", "outside:lane", "left") is None  # curb/unknown


def test_candidate_graph_edges_are_filtered_by_map_range_and_exact_direction():
    all_candidates = [edge for edge in CITY_GRAPH["edges"] if edge["type"].startswith("change_")]
    safe, rejected = graph_with_safe_lane_changes(CITY_GRAPH, allow_changes=True)
    safe_candidates = [edge for edge in safe["edges"] if edge["type"].startswith("change_")]
    denied, denied_count = graph_with_safe_lane_changes(CITY_GRAPH, allow_changes=False)
    assert len(all_candidates) == 5072
    assert len(safe_candidates) > 0
    assert len(safe_candidates) < len(all_candidates)
    assert rejected + len(safe_candidates) == len(all_candidates)
    assert denied_count == len(all_candidates)
    assert not any(edge["type"].startswith("change_") for edge in denied["edges"])
    for edge in safe_candidates:
        source = CITY_GRAPH["waypoints"][edge["from"]]
        target = CITY_GRAPH["waypoints"][edge["to"]]
        assert edge["from_lane_id"] != edge["to_lane_id"]
        assert source["direction"] == target["direction"]
        assert source["road_id"] == target["road_id"]
        boundary = boundary_record(CITY_GRAPH, edge["from_lane_id"], edge["to_lane_id"], edge["crossing_side"])
        assert boundary is not None
        assert boundary["longitudinal_range_m"][0] <= source["road_s_m"] <= boundary["longitudinal_range_m"][1]
        ranges = directed_permission_ranges(boundary, source["direction"])
        assert ranges is not None
        assert ranges[0][0] <= source["road_s_m"] <= ranges[0][1]


def test_directional_interval_contract_reserves_the_full_trajectory_and_wait_space():
    record = next(item for item in CITY_GRAPH["lane_boundaries"]
                  if item["road_id"] == "G_V_C_2_3"
                  and item["direction"] == "F" and item["from_side"] == "left")
    start_f, full_f = directed_permission_ranges(record, "F")
    start_b, full_b = directed_permission_ranges(record, "B")

    assert record["longitudinal_range_m"] == [20.0, 59.0]
    assert start_f == (27.0, 59.0)
    assert full_f == (20.0, 84.0)
    assert start_b == (52.0, 59.0)
    assert full_b == full_f
    assert start_f[0] - record["longitudinal_range_m"][0] == 7.0
    assert start_f[1] + 25.0 == full_f[1]
    assert start_b[0] - 25.0 == full_b[0] + 7.0
    assert start_b[1] - 25.0 >= full_b[0] + 7.0
    assert not start_f[0] <= start_f[0] - 1e-6 <= start_f[1]
    assert not start_f[0] <= start_f[1] + 1e-6 <= start_f[1]
    assert not start_b[0] <= start_b[0] - 1e-6 <= start_b[1]
    assert not start_b[0] <= start_b[1] + 1e-6 <= start_b[1]
    # A B-direction candidate at s=50.514 m could not finish its 25 m
    # trajectory while retaining the seven metre post-crossing reserve.
    assert not start_b[0] <= 50.5143 <= start_b[1]


def test_policy_and_world_hash_changes_fail_closed(tmp_path):
    changed_world = tmp_path / "changed.wbt"
    changed_world.write_bytes(WORLD.read_bytes() + b"# changed\n")
    valid, reason = validate_policy(POLICY, world_path=changed_world)
    assert not valid and reason == "world_hash_mismatch"

    broken_graph = dict(CITY_GRAPH)
    broken_graph["lane_boundaries"] = CITY_GRAPH["lane_boundaries"][:-1]
    valid, reason = validated_graph_map(broken_graph, WORLD, POLICY_FILE)
    assert not valid and reason == "graph_boundary_policy_mismatch"

    missing_evidence = copy.deepcopy(POLICY)
    missing_evidence.pop("marking_evidence")
    valid, reason = validate_policy(missing_evidence, world_path=WORLD)
    assert not valid and reason == "missing_or_conflicting_marking_evidence"

    missing_actors = copy.deepcopy(POLICY)
    missing_actors["actor_defs"] = []
    valid, reason = validate_policy(missing_actors, world_path=WORLD)
    assert not valid and reason == "duplicate_or_malformed_actor_defs"


def test_navigation_destination_merge_preserves_connectors_and_rejects_stale_geometry():
    navigation_file = ROOT / "examples" / "webots_demo" / "waypoints" / "group2_city_navigation_waypoints.json"
    navigation = json.loads(navigation_file.read_text(encoding="utf-8"))
    merged = merge_navigation_destinations(CITY_GRAPH, navigation)
    assert len(merged["waypoints"]) == 11471
    assert len(merged["edges"]) == 16647
    assert merged["summary"]["waypoints"] == len(merged["waypoints"])
    assert merged["summary"]["edges"] == len(merged["edges"])
    assert merged["summary"]["edge_types"]["park"] == 1648
    assert merged["summary"]["edge_types"]["curbside_pull_over"] == 180
    assert merged["lane_change_map"] == CITY_GRAPH["lane_change_map"]

    roads, junctions = waypoint_generator.parse_world(WORLD)
    generated_core = waypoint_generator.generate(
        roads, junctions, 3.0, "left", turn_step=2.0,
        source_world_sha256=sha256_file(WORLD), lane_policy=POLICY,
        lane_policy_file=POLICY_FILE,
    )
    assert len(merge_navigation_destinations(generated_core, navigation)["waypoints"]) == 11471

    changed = copy.deepcopy(navigation)
    first_road = next(iter(changed["roads"].values()))
    first_road["centerline"][0][0] += 1.0
    with pytest.raises(ValueError, match="Road geometry changed"):
        merge_navigation_destinations(CITY_GRAPH, changed)


def test_route_planner_tries_route_without_change_edges_before_map_allowed_edges(monkeypatch):
    import navigation_route_planner as route_planner

    follow = next(edge for edge in CITY_GRAPH["edges"] if edge["type"] == "follow")
    calls = []
    monkeypatch.setattr(route_planner, "nearest_waypoint",
                        lambda graph, x, y, heading, max_snap: follow["from"])

    def no_change_route(graph, start, goal):
        lane_changes = sum(edge["type"].startswith("change_") for edge in graph["edges"])
        calls.append(lane_changes)
        return [start, goal], [follow], 4.0

    monkeypatch.setattr(route_planner, "astar", no_change_route)
    route = route_planner.create_route(
        CITY_GRAPH,
        {"exits": [{"id": "EXIT_TEST", "status": "available", "waypoint_id": follow["to"]}],
         "parking_spaces": []},
        (0.0, 0.0, 0.0),
        "EXIT_TEST",
    )
    assert calls == [0]
    assert not route["route_uses_lane_change_edge"]
    assert route["edges"] == [follow]


def test_route_planner_falls_back_only_to_static_map_allowed_change_edges(monkeypatch):
    import navigation_route_planner as route_planner

    safe_graph, _ = graph_with_safe_lane_changes(CITY_GRAPH)
    safe_edge = next(edge for edge in safe_graph["edges"] if edge["type"].startswith("change_"))
    monkeypatch.setattr(route_planner, "nearest_waypoint",
                        lambda graph, x, y, heading, max_snap: safe_edge["from"])
    attempts = []

    def astar_with_safe_fallback(graph, start, goal):
        has_changes = any(edge["type"].startswith("change_") for edge in graph["edges"])
        attempts.append(has_changes)
        if not has_changes:
            raise ValueError("no route without a lane change")
        return [safe_edge["from"], safe_edge["to"]], [safe_edge], 6.0

    monkeypatch.setattr(route_planner, "astar", astar_with_safe_fallback)
    route = route_planner.create_route(
        CITY_GRAPH,
        {"exits": [{"id": "EXIT_TEST", "status": "available", "waypoint_id": safe_edge["to"]}],
         "parking_spaces": []},
        (0.0, 0.0, 0.0),
        "EXIT_TEST",
    )
    assert attempts == [False, True]
    assert route["route_uses_lane_change_edge"]
    assert route["edges"][0]["crossing_side"] in ("left", "right")


def test_route_planner_keeps_blocked_candidate_typed_for_preboundary_hold(monkeypatch):
    import navigation_route_planner as route_planner

    candidate = next(edge for edge in CITY_GRAPH["edges"] if edge["type"].startswith("change_"))
    disabled_graph = copy.deepcopy(CITY_GRAPH)
    disabled_graph["lane_change_map"]["valid"] = False
    disabled_graph["lane_boundaries"] = []
    monkeypatch.setattr(route_planner, "nearest_waypoint",
                        lambda graph, x, y, heading, max_snap: candidate["from"])
    calls = []

    def raw_fallback(graph, start, goal):
        changes = any(edge["type"].startswith("change_") for edge in graph["edges"])
        calls.append(changes)
        if not changes:
            raise ValueError("route requires a lane change")
        return [candidate["from"], candidate["to"]], [candidate], 8.0

    monkeypatch.setattr(route_planner, "astar", raw_fallback)
    route = route_planner.create_route(
        disabled_graph,
        {"exits": [{"id": "EXIT_TEST", "status": "available", "waypoint_id": candidate["to"]}],
         "parking_spaces": []},
        (0.0, 0.0, 0.0),
        "EXIT_TEST",
    )
    assert calls == [False, False, True]
    assert route["route_uses_lane_change_edge"]
    assert not route["lane_change_map_valid"]
    assert route["edges"][0]["type"].startswith("change_")
    assert "from_lane_id" in route["edges"][0]
