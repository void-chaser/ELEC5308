"""Offline tests for the generated nine-junction exit selection.

The tests use the real committed nine-junction graph and the generated
configuration.  They assert measured geometry and route behaviour, not the
fact that one helper called another.
"""
from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import connector_geometry
import destination_routes
import junction_connection_rules as rules
import junction_exit_graph
import junction_plan
import junction_policy
import start_profiles

from group2_autonomy.core.types import RangeScan

CONFIG = WEBOTS / "config" / "junction_exit_selection_v2.json"
RELEASE = WEBOTS / "config" / "junction_exit_selection_release.json"
V2_COVERAGE = WEBOTS / "waypoints" / "vision_navigation_coverage_v2.json"
START = (-1.75, -300.0, math.pi / 2)


@pytest.fixture(scope="module")
def base_bundle():
    return junction_plan.load_graph()


@pytest.fixture(scope="module")
def selected_bundle():
    return junction_plan.load_graph(exit_selection=True)


def enabled(graph):
    return graph["junction_connections"]["connectors"]


def test_the_base_graph_is_untouched(base_bundle):
    graph, source, sha = base_bundle
    assert "junction_connections" not in graph
    assert source.endswith("group2_city_navigation_waypoints.json")
    assert sha == "95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb"


def test_generated_graph_has_an_enabled_connector_per_junction(selected_bundle):
    graph, source, sha = selected_bundle
    connectors = enabled(graph)
    assert len(connectors) == 14
    assert {item["junction_id"] for item in connectors.values()} == {
        "G_B2", "G_B3", "G_B4", "G_C2", "G_C3", "G_C4", "G_D2", "G_D3", "G_D4"}
    counts = {}
    for item in connectors.values():
        counts[item["junction_id"]] = counts.get(item["junction_id"], 0) + 1
    assert counts["G_B3"] == 2
    assert counts["G_C2"] == 2
    assert counts["G_C3"] == 2
    assert counts["G_C4"] == 2
    assert counts["G_D3"] == 2
    assert source.endswith("junction_exit_selection_v2.json")
    assert sha == graph["junction_connections"]["derived_graph_sha256"]
    assert sha != "95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb"


def test_every_enabled_identity_is_new_and_in_the_x_namespace(selected_bundle):
    graph, _source, _sha = selected_bundle
    base_edges = {edge.get("connector_id") for edge in graph["edges"]
                  if edge.get("rule_version") is None}
    for identity, record in enabled(graph).items():
        assert identity.startswith(record["junction_id"] + ":X")
        assert identity not in base_edges
        assert record["rule_version"] == rules.RULE_VERSION
        assert record["status"] == "route_enabled"


def test_every_enabled_connector_passes_the_vehicle_geometry(selected_bundle):
    graph, _source, _sha = selected_bundle
    for identity, record in enabled(graph).items():
        geometry = connector_geometry.connector_geometry(
            graph, record["junction_id"], record["entry_lane_id"],
            record["exit_lane_id"], identity)
        assert geometry["passed"], (identity, geometry["reasons"])
        assert geometry["steering_within_limit"]
        assert geometry["endpoints"]["passed"]
        assert geometry["swept_body_outside_points"] == 0


def test_c2_two_lane_merge_is_accepted_only_with_the_yield_condition(selected_bundle):
    graph, _source, _sha = selected_bundle
    record = next(item for item in enabled(graph).values()
                  if item["junction_id"] == "G_C2"
                  and item["entry_lane_id"] == "G_V_C_1_2:F0"
                  and item["exit_lane_id"] == "G_V_C_2_3:F2")
    conditions = record["conditions"]
    assert conditions["merge_yield"] is True
    assert "G_V_C_1_2:F1" in conditions["crossed_lanes"]
    assert "G_C2:C00078" in conditions["same_approach_merge_connectors"]
    assert record["lane_change_evidence"]["lane_index_delta"] == 2


def test_b3_left_turn_selects_the_rightmost_exit_with_a_cross_path_yield(selected_bundle):
    graph, _source, _sha = selected_bundle
    record = next(item for item in enabled(graph).values()
                  if item["junction_id"] == "G_B3"
                  and item["entry_lane_id"] == "G_H_3_B_C:B1"
                  and item["exit_lane_id"] == "G_V_B_2_3:B0")
    conditions = record["conditions"]
    assert conditions["merge_yield"] is True
    assert conditions["left_exit_selection"] is True
    assert conditions["yield_connectors"] == ["G_B3:C00033"]
    assert "G_B3:C00026" not in conditions["yield_connectors"]
    assert "G_B3:C00026" in conditions["shared_exit_connectors"]
    assert record["min_radius_m"] == pytest.approx(11.0475, abs=0.01)
    assert record["geometry_sha256"]

def test_c3_left_turn_selects_the_rightmost_exit_for_the_d2_direct_route(selected_bundle):
    """The D2 connector is a left exit selection into the lane the B3 right turn needs.

    Measured on the real geometry: a 9.0534 m minimum radius stays inside the
    0.5 rad steering limit, the swept body has no off-tarmac point, and the path
    crosses no sibling lane.  The only path it shares B0 with in the same NS
    phase is the southbound right turn G_C3:C00107, so that is the yield path.
    The eastbound straight G_C3:C00124 also ends on B0 but is signal-separated.
    """

    graph, _source, _sha = selected_bundle
    record = next(item for item in enabled(graph).values()
                  if item["junction_id"] == "G_C3"
                  and item["entry_lane_id"] == "G_V_C_2_3:F2"
                  and item["exit_lane_id"] == "G_H_3_B_C:B0")
    conditions = record["conditions"]
    assert conditions["merge_yield"] is True
    assert conditions["left_exit_selection"] is True
    assert conditions["yield_connectors"] == ["G_C3:C00107"]
    assert conditions["same_axis_merge_connectors"] == ["G_C3:C00107"]
    assert conditions["shared_exit_connectors"] == ["G_C3:C00107", "G_C3:C00124"]
    assert conditions["signal_separated_merge_connectors"] == ["G_C3:C00124"]
    assert conditions["crossed_lanes"] == []
    assert record["min_radius_m"] == pytest.approx(9.0534, abs=0.01)
    assert record["speed_cap_mps"] == pytest.approx(3.6851, abs=0.001)
    assert record["lane_change_evidence"]["lane_index_delta"] == -2

    base, _base_source, _base_sha = junction_plan.load_graph()
    present = rules.present_records(base)
    keys = {(item["junction"], item["entry_lane"], item["exit_lane"], item["maneuver"])
            for item in present}
    candidate = next(item for item in rules.enumerate_candidates(base, keys)
                     if item["junction"] == "G_C3"
                     and item["entry_lane"] == "G_V_C_2_3:F2"
                     and item["exit_lane"] == "G_H_3_B_C:B0")
    decision = rules.classify_candidate(base, candidate, present)
    assert decision["status"] == "statically_accepted"
    assert decision["reasons"] == []
    assert decision["geometry"]["passed"] is True
    assert decision["geometry"]["steering_within_limit"] is True
    assert decision["geometry"]["swept_body_off_tarmac_points"] == 0


def test_d2_direct_route_uses_c2_c3_b3_b4_to_the_original_bay(selected_bundle):
    """D2 keeps S and the original bay but removes the east D2/D3 detour."""

    graph, source, sha = selected_bundle
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    plan = router.plan(START, "EXIT_G_V_B_4_5", 1)
    identities = [segment.connector_id for segment in plan.plan.segments]
    assert identities == ["G_C2:X08763026", "G_C3:X03760562",
                          "G_B3:C00041", "G_B4:C00050"]
    c3 = plan.plan.segments[1]
    assert c3.junction_id == "G_C3"
    assert c3.action == "left"
    assert c3.exit_lane_id == "G_H_3_B_C:B0"
    assert [item["junction_id"] for item in plan.occurrences] == [
        "G_C2", "G_C3", "G_B3", "G_B4"]
    assert "G_D2" not in {item["junction_id"] for item in plan.occurrences}
    assert "G_D3" not in {item["junction_id"] for item in plan.occurrences}
    assert plan.plan.goal_lane_id == "PARK_G_V_B_4_5_L_04"
    assert plan.parking is not None
    assert plan.parking.destination_id == "PARK_G_V_B_4_5_L_04"
    lanes = []
    for waypoint in plan.route["waypoints"]:
        lane_id = waypoint.get("lane_id")
        if lane_id and (not lanes or lanes[-1] != lane_id):
            lanes.append(lane_id)
    assert "G_H_3_B_C:B0" in lanes
    assert "G_V_B_3_4:F2" in lanes
    assert "G_V_B_4_5:F1" in lanes
    length = sum(math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                 for a, b in __import__("itertools").pairwise(plan.route["waypoints"]))
    assert length == pytest.approx(673.2, abs=0.2)


def test_a_middle_exit_is_released_only_by_an_explicit_middle_exit_record(selected_bundle):
    """The rule admits an extreme exit lane by default; a middle exit needs a release.

    The release manifest is the only place that may grant that, so the assertion
    is over every enabled connector: anything that is not turn-ready must be
    covered by a release record that says so.  The C2 two-lane 2->3 exit is the
    first such release, and it must not be a free-for-all on middle lanes.
    """

    graph, _source, _sha = selected_bundle
    release = json.loads(RELEASE.read_text(encoding="utf-8"))
    middle_release = {(record["junction"], record["entry_lane"], record["exit_lane"])
                      for record in release["released"] if record.get("middle_exit")}
    assert middle_release == {("G_C2", "G_V_C_1_2:F0", "G_V_C_2_3:F1")}
    non_extreme = []
    for record in enabled(graph).values():
        exit_lane = graph["lanes"][record["exit_lane_id"]]
        count = rules.lane_count(graph, exit_lane)
        if rules.is_turn_ready_exit(int(exit_lane["lane_index"]), count):
            continue
        non_extreme.append((record["junction_id"], record["entry_lane_id"],
                            record["exit_lane_id"]))
    assert non_extreme == [("G_C2", "G_V_C_1_2:F0", "G_V_C_2_3:F1")]


def test_c2_middle_exit_is_parallel_to_the_adjacent_straight(selected_bundle):
    """C2 F0->F1 does not cut across the F1 through path, so it needs no yield.

    The adjacent same-approach straight is G_C2:C00078 (F1->F2).  Measured on the
    generated path: no meaningful crossing and 3.457 m between centrelines, which
    is above the 1.88 m swept-body clearance.  The only shared exit is with the
    signal-separated cross-approach right turn, which is recorded, not yielded to.
    """

    graph, _source, _sha = selected_bundle
    record = next(item for item in enabled(graph).values()
                  if item["junction_id"] == "G_C2"
                  and item["entry_lane_id"] == "G_V_C_1_2:F0"
                  and item["exit_lane_id"] == "G_V_C_2_3:F1")
    conditions = record["conditions"]
    assert conditions["merge_yield"] is False
    assert conditions["crossed_lanes"] == []
    assert conditions["yield_connectors"] == []
    assert conditions["same_approach_merge_connectors"] == []
    assert conditions["signal_separated_merge_connectors"] == ["G_C2:C00094"]
    assert record["lane_change_evidence"]["lane_index_delta"] == 1
    assert record["min_radius_m"] == pytest.approx(102.617, abs=0.01)
    assert record["speed_cap_mps"] == 5.0

    base, _base_source, _base_sha = junction_plan.load_graph()
    present = rules.present_records(base)
    keys = {(item["junction"], item["entry_lane"], item["exit_lane"], item["maneuver"])
            for item in present}
    candidate = next(item for item in rules.enumerate_candidates(base, keys)
                     if item["junction"] == "G_C2"
                     and item["entry_lane"] == "G_V_C_1_2:F0"
                     and item["exit_lane"] == "G_V_C_2_3:F1")
    decision = rules.classify_candidate(
        base, candidate, present,
        allowed_middle_exits={("G_C2", "G_V_C_1_2:F0", "G_V_C_2_3:F1")})
    assert decision["status"] == "statically_accepted"
    assert decision["reasons"] == []
    peer = next(item for item in decision["relations"]
                if item["with_connector"] == "G_C2:C00078")
    assert peer["meaningful_crossings"] == 0
    assert peer["min_centerline_distance_m"] == pytest.approx(3.457, abs=0.01)
    assert peer["severity"] == "none"


def test_c4_new_exit_arms_the_merge_gate_against_its_sibling(selected_bundle):
    """A vehicle on the F3 path blocks the new C4 exit; an empty sector releases it.

    The released C4 F2 -> F2 connector shares the parking approach lane with the
    present F3 -> F2 straight (G_C4:C00130), so its conditions name that
    connector as the yield path.  The check below drives the real merge gate with
    the real sibling geometry: one lidar return inside the sibling band must
    produce a conflict, and the same scan without it must be clear.
    """

    import types

    graph, _source, _sha = selected_bundle
    record = next(
        item
        for item in enabled(graph).values()
        if item["junction_id"] == "G_C4"
        and item["entry_lane_id"] == "G_V_C_3_4:F2"
        and item["exit_lane_id"] == "G_V_C_4_5:F2"
    )
    conditions = record["conditions"]
    assert conditions["merge_yield"] is True
    assert conditions["yield_connectors"] == ["G_C4:C00130"]
    assert conditions["same_approach_merge_entry_lanes"] == ["G_V_C_3_4:F3"]

    sibling = junction_plan.merge_path_points(graph, "G_C4:C00130")
    assert len(sibling) > 10
    segment = types.SimpleNamespace(
        conditions=conditions, connector_id=record["id"], junction_id="G_C4")

    entry = graph["lanes"]["G_V_C_3_4:F2"]
    stop = graph["waypoints"][entry["waypoint_ids"][-1]]
    state = types.SimpleNamespace(
        position=(float(stop["x"]), float(stop["y"])),
        heading_rad=float(stop["heading_rad"]), timestamp=1.0)

    def policy_with(ranges):
        policy = object.__new__(junction_policy.JunctionDrivePolicy)
        policy.lane_world = {"merge:G_C4:C00130": sibling}
        policy._detections = ()
        policy._range_scan = RangeScan(
            timestamp=1.0, angle_min_rad=-math.pi / 2,
            angle_increment_rad=math.pi / 179, ranges_m=tuple(ranges),
            max_range_m=80.0, mount_forward_m=3.91)
        policy._observation_stamp = 1.0
        policy._observation_fresh = True
        return policy

    clear = policy_with([math.inf] * 180)._merge_state(state, segment)
    assert clear["state"] == "clear", clear

    # A vehicle-sized cluster of returns inside the sibling band is a conflict.
    conflicts = []
    for start in range(178):
        ranges = [math.inf] * 180
        for index in range(start, start + 3):
            ranges[index] = 8.0
        hit = policy_with(ranges)._merge_state(state, segment)
        if hit["state"] == "conflict":
            conflicts.append((start, hit.get("lane_id")))
    assert conflicts, "no beam cluster inside the sibling lane produced a conflict"
    assert {lane for _start, lane in conflicts} == {"merge:G_C4:C00130"}

    # No scan at all must not be read as clear.
    policy = policy_with([math.inf] * 180)
    policy._range_scan = None
    assert policy._merge_state(state, segment)["state"] == "unknown"


def test_c3_d2_left_exit_arms_the_merge_gate_against_the_same_phase_right_turn(
        selected_bundle):
    """The new C3 left exit yields to G_C3:C00107 through the real merge gate.

    The City Demo has no second moving vehicle in the D2 run, so this is the
    policy-level conflict test: the real C00107 path is armed as the yield path,
    a covered empty sector is clear, and a vehicle-sized lidar cluster placed on
    that path is a conflict.  A missing scan stays unknown, never clear.
    """

    graph, _source, _sha = selected_bundle
    record = next(item for item in enabled(graph).values()
                  if item["junction_id"] == "G_C3"
                  and item["entry_lane_id"] == "G_V_C_2_3:F2"
                  and item["exit_lane_id"] == "G_H_3_B_C:B0")
    sibling = junction_plan.merge_path_points(graph, "G_C3:C00107")
    assert len(sibling) > 10
    segment = types.SimpleNamespace(
        conditions=record["conditions"], connector_id=record["id"],
        junction_id="G_C3")
    entry = graph["lanes"]["G_V_C_2_3:F2"]
    stop = graph["waypoints"][entry["waypoint_ids"][-1]]
    state = types.SimpleNamespace(
        position=(float(stop["x"]), float(stop["y"])),
        heading_rad=float(stop["heading_rad"]), timestamp=1.0)

    def policy_with(ranges):
        policy = object.__new__(junction_policy.JunctionDrivePolicy)
        policy.lane_world = {"merge:G_C3:C00107": sibling}
        policy._detections = ()
        policy._range_scan = RangeScan(
            timestamp=1.0, angle_min_rad=-math.pi / 2,
            angle_increment_rad=math.pi / 179, ranges_m=tuple(ranges),
            max_range_m=80.0, mount_forward_m=3.91)
        policy._observation_stamp = 1.0
        policy._observation_fresh = True
        return policy

    clear = policy_with([math.inf] * 180)._merge_state(state, segment)
    assert clear["state"] == "clear", clear
    assert clear["coverage"][0]["lane_id"] == "merge:G_C3:C00107"
    assert clear["coverage"][0]["covered"] is True

    # Place a three-beam vehicle cluster on the sibling path, not in free space.
    local = junction_policy.world_to_vehicle(state, sibling)
    point = next(item for item in local if 8.0 <= item[0] <= 40.0)
    angle = math.atan2(point[1] - 0.0, point[0] - 3.91)
    beam = min(range(180), key=lambda index: abs(-math.pi / 2
                                                  + index * math.pi / 179 - angle))
    ranges = [math.inf] * 180
    for index in (beam - 1, beam, beam + 1):
        ranges[index] = math.hypot(point[0] - 3.91, point[1])
    conflict = policy_with(ranges)._merge_state(state, segment)
    assert conflict["state"] == "conflict", conflict
    assert conflict["lane_id"] == "merge:G_C3:C00107"

    off_path = [math.inf] * 180
    off_path[0] = 10.0
    assert policy_with(off_path)._merge_state(state, segment)["state"] == "clear"

    policy = policy_with([math.inf] * 180)
    policy._range_scan = None
    assert policy._merge_state(state, segment)["state"] == "unknown"


def test_rule_rejects_a_crossing_whose_lane_owns_a_different_exit(base_bundle):
    graph, _source, _sha = base_bundle
    present = rules.present_records(graph)
    keys = {(item["junction"], item["entry_lane"], item["exit_lane"],
             item["maneuver"]) for item in present}
    candidate = next(item for item in rules.enumerate_candidates(graph, keys)
                     if item["junction"] == "G_C4"
                     and item["entry_lane"] == "G_V_C_3_4:F0"
                     and item["exit_lane"] == "G_V_C_4_5:F2")
    decision = rules.classify_candidate(graph, candidate, present)
    assert decision["status"] == "rejected"
    assert any(reason.startswith("crosses_owned_lane") for reason in decision["reasons"])


def test_the_generated_config_is_reproducible_and_bound_to_the_base(config_digest=(0,)):
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    release = json.loads(RELEASE.read_text(encoding="utf-8"))
    assert config["rule_version"] == rules.RULE_VERSION
    assert release["rule_version"] == rules.RULE_VERSION
    assert config["base_graph_sha256"] == \
        "95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb"
    assert config["release_manifest_sha256"] == junction_exit_graph.sha256(
        RELEASE.read_bytes())
    assert len(config["connectors"]) == 93
    assert sum(1 for item in config["connectors"]
               if item["status"] == "route_enabled") == 14
    assert sum(1 for item in config["connectors"]
               if item["status"] == "candidate_unverified") == 79


def test_configuration_from_a_different_base_graph_is_refused(base_bundle):
    graph, _source, _sha = base_bundle
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    with pytest.raises(junction_exit_graph.ExitSelectionError):
        junction_exit_graph.apply_exit_selection(
            graph, config, "0" * 64, base_graph_sha256="1" * 64)


def test_tampered_geometry_digest_is_refused(base_bundle):
    graph, _source, sha = base_bundle
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    config = json.loads(json.dumps(config))
    for item in config["connectors"]:
        if item["status"] == "route_enabled":
            item["nodes"][0][0] += 0.5
            break
    with pytest.raises(junction_exit_graph.ExitSelectionError):
        junction_exit_graph.apply_exit_selection(
            graph, config, "0" * 64, base_graph_sha256=sha)


def test_main_routes_use_the_new_exit_only_where_it_shortens_the_route(selected_bundle, base_bundle):
    selected, source, sha = selected_bundle
    base, base_source, base_sha = base_bundle
    new_router = destination_routes.DestinationRouter(
        selected, graph_source=source, graph_sha256=sha)
    base_router = destination_routes.DestinationRouter(
        base, graph_source=base_source, graph_sha256=base_sha)
    import itertools

    def length(plan):
        ways = plan.route["waypoints"]
        return sum(math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                   for a, b in itertools.pairwise(ways))

    changed = {}
    for record in destination_routes.main_exits():
        before = base_router.plan(START, record["id"], 1)
        after = new_router.plan(START, record["id"], 1)
        changed[record["id"]] = (round(length(before), 1), round(length(after), 1),
                                 [segment.connector_id for segment in after.plan.segments])
    assert changed["EXIT_G_H_3_A_B"][1] == pytest.approx(518.6, abs=0.2)
    assert changed["EXIT_G_H_3_A_B"][0] == pytest.approx(1100.7, abs=0.2)
    assert any(":X" in identity for identity in changed["EXIT_G_H_3_A_B"][2])
    assert changed["EXIT_G_H_2_A_B"][1] == pytest.approx(652.9, abs=0.2)
    assert changed["EXIT_G_H_2_A_B"][2][1] == "G_C3:C00105"
    assert any(identity.startswith("G_B3:X")
               for identity in changed["EXIT_G_H_2_A_B"][2])
    for identity in ("EXIT_G_V_B_1_2", "EXIT_G_V_C_4_5", "EXIT_G_H_4_A_B"):
        assert changed[identity][1] < changed[identity][0]
    for identity in ("EXIT_G_V_D_1_2", "EXIT_G_V_D_4_5", "EXIT_G_H_2_D_E",
                     "EXIT_G_H_4_D_E"):
        assert changed[identity][1] == pytest.approx(changed[identity][0], abs=0.2)


def test_each_probe_route_uses_its_declared_connector(selected_bundle):
    graph, source, sha = selected_bundle
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    probes = graph["junction_connections"]["probes"]
    assert len(probes) == 8
    for identity, probe in sorted(probes.items()):
        plan = router.plan(tuple(probe["start_pose"]), "PROBE:" + identity, 1)
        used = [segment.connector_id for segment in plan.plan.segments]
        assert probe["connector_id"] in used, (identity, used)
        assert plan.plan.goal_waypoint_id == probe["goal_waypoint_id"]
        assert plan.plan.goal_lane_id == probe["goal_lane_id"]


def test_probe_start_profiles_match_the_generated_config(selected_bundle):
    graph, _source, _sha = selected_bundle
    probes = graph["junction_connections"]["probes"]
    assert set(start_profiles.PROBE_PROFILE_IDS) == set(probes)
    for identity, probe in probes.items():
        profile = start_profiles.PROBE_PROFILES[identity]
        assert profile.pose == pytest.approx(tuple(probe["start_pose"]), abs=1e-9)
        assert profile.lane_id == probe["start_lane_id"]
        lane = graph["lanes"][probe["start_lane_id"]]
        assert probe["goal_waypoint_id"] in graph["lanes"][probe["goal_lane_id"]]["waypoint_ids"]
        assert lane is not None


def test_ambiguous_start_between_lanes_is_refused(selected_bundle):
    graph, source, sha = selected_bundle
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    with pytest.raises(destination_routes.DestinationError) as error:
        router.plan((-3.5, -300.0, math.pi / 2), "EXIT_G_V_D_1_2", 1)
    assert error.value.reason in ("start_lane_ambiguous", "start_lane_offset")


def test_repeated_junction_is_reported_not_skipped(selected_bundle):
    graph, source, sha = selected_bundle
    router = destination_routes.DestinationRouter(
        graph, graph_source=source, graph_sha256=sha)
    plan = router.plan(START, "EXIT_G_H_3_A_B", 1)
    c2 = [item for item in plan.occurrences if item["junction_id"] == "G_C2"]
    assert len(c2) == 1
    assert c2[0]["occurrence"] == 1


def _merge_policy(*, scan=True, stamp=1.0, fresh=True, detections=()):
    lane = ((0.0, 3.5), (50.0, 3.5))
    segment = type("Segment", (), {
        "conditions": {"merge_yield": True, "crossed_lanes": [],
                       "same_approach_merge_entry_lanes": ["SIBLING"]},
        "connector_id": "G_X:X1", "junction_id": "G_X"})()
    policy = object.__new__(junction_policy.JunctionDrivePolicy)
    policy.lane_world = {"SIBLING": lane}
    policy._detections = tuple(detections)
    policy._range_scan = (RangeScan(
        timestamp=1.0, angle_min_rad=-math.pi / 2,
        angle_increment_rad=math.pi / 179, ranges_m=(math.inf,) * 180,
        max_range_m=80.0, mount_forward_m=3.91) if scan else None)
    policy._observation_stamp = stamp
    policy._observation_fresh = fresh
    state = type("State", (), {"position": (0.0, 0.0, 0.0),
                              "heading_rad": 0.0, "timestamp": 1.0})()
    return policy, segment, state


def test_merge_gate_clear_needs_a_fresh_covering_scan():
    policy, segment, state = _merge_policy()
    assert policy._merge_state(state, segment)["state"] == "clear"
    policy._detections = ()
    policy._range_scan = None
    assert policy._merge_state(state, segment)["state"] == "unknown"
    policy, segment, state = _merge_policy(stamp=0.0)
    assert policy._merge_state(state, segment)["state"] == "unknown"
    # A reused camera frame keeps its original timestamp; freshness is the
    # observation age, not the cache flag.
    policy, segment, state = _merge_policy(fresh=False)
    assert policy._merge_state(state, segment)["state"] == "clear"


def test_merge_gate_conflict_and_unknown_geometry():
    policy, segment, state = _merge_policy()
    detection = type("Detection", (), {
        "distance_m": 10.0, "lateral_bounds_m": (2.5, 4.5),
        "is_fresh": True, "class_name": "vehicle"})()
    policy._detections = (detection,)
    hit = policy._merge_state(state, segment)
    assert hit["state"] == "conflict"
    assert hit["lane_id"] == "SIBLING"
    detection.lateral_bounds_m = (10.0, 12.0)
    assert policy._merge_state(state, segment)["state"] == "clear"
    detection.lateral_bounds_m = None
    clear = policy._merge_state(state, segment)
    assert clear["state"] == "clear"
    assert clear["unlocated_detections"]
    policy._range_scan = None
    assert policy._merge_state(state, segment)["state"] == "unknown"
    policy, segment, state = _merge_policy()
    policy.lane_world = {}
    assert policy._merge_state(state, segment)["state"] == "unknown"


def test_v2_coverage_binds_the_derived_graph(selected_bundle):
    _graph, _source, sha = selected_bundle
    matrix = json.loads(V2_COVERAGE.read_text(encoding="utf-8"))
    assert matrix["graph"]["sha256"] == sha
    assert matrix["rules"]["route_policy"] == "vision_road_no_lane_change_v2"
    destinations = matrix["profiles"]["vision_default"]["destinations"]
    assert len(destinations) == 16
    statuses = {record["status"] for record in destinations.values()}
    assert statuses <= {"plan_executable", "drive_verified"}
    for destination_id in destination_routes.MAIN_EXIT_IDS:
        assert destinations[destination_id]["status"] in (
            "plan_executable", "drive_verified")
