"""Fail-closed negative matrix for the directed lane-boundary policy (#23).

Every case mutates exactly one thing in a deep copy of the real, checked-in
policy or graph, and then asserts the whole chain denies:

    validate_policy(...) -> (False, <specific reason>)
    attach_policy(...)   -> lane_change_map.valid is False, lane_boundaries empty
    graph_with_safe_lane_changes(...) -> no change_left / change_right edge

A denial may never be a raised exception: an exception is "unknown", and
unknown is not a permission. Several cases below exist only to hold that line.

The positive half of the file is parameterised over all 152 real crossings, so
the two directions, both sides and the adjacency rule are all exercised
against the shipped map rather than a synthetic one.
"""
from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path[:0] = [str(CONTROLLER), str(TOOLS)]

from lane_change_map import (
    POLICY_SCHEMA_VERSION,
    attach_policy,
    boundary_record,
    directed_permission_ranges,
    validate_policy,
    validated_graph_map,
)
from navigation_route_planner import graph_with_safe_lane_changes

WEBOTS = ROOT / "examples" / "webots_demo"
# Hashes were recorded from the preserved baseline world, not the promoted demo world.
WORLD = WEBOTS / "worlds" / "group2_city_demo_baseline.wbt"
POLICY_FILE = WORLD.with_suffix(".lane_change_policy.json")
GRAPH_FILE = WEBOTS / "waypoints" / "group2_city_demo_waypoints.json"
POLICY = json.loads(POLICY_FILE.read_text(encoding="utf-8"))
GRAPH = json.loads(GRAPH_FILE.read_text(encoding="utf-8"))
CROSSING_IDS = [record["id"] for record in POLICY["crossings"]]


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def policy_clone():
    return copy.deepcopy(POLICY)


def record_for(policy, crossing_id):
    return next(item for item in policy["crossings"] if item["id"] == crossing_id)


def assert_denied(policy, reason, *, graph=GRAPH, world=WORLD):
    """The policy must be rejected with exactly this reason, by return value."""
    valid, got = validate_policy(policy, graph=graph, world_path=world)
    assert valid is False, "policy was accepted but must be denied"
    assert got == reason, f"expected reason {reason!r}, got {got!r}"


def assert_no_downstream_permission(policy):
    """attach_policy must publish an empty boundary list, not a partial one."""
    attached = dict(GRAPH)
    attach_policy(attached, policy, POLICY_FILE)
    assert attached["lane_change_map"]["valid"] is False
    assert attached["lane_change_map"]["reason"]
    assert attached["lane_boundaries"] == []
    safe, _removed = graph_with_safe_lane_changes(attached, allow_changes=True)
    assert not any(edge["type"].startswith("change_") for edge in safe["edges"])
    denied, _ = graph_with_safe_lane_changes(attached, allow_changes=False)
    assert not any(edge["type"].startswith("change_") for edge in denied["edges"])


def deny_everywhere(policy, reason):
    assert_denied(policy, reason)
    assert_no_downstream_permission(policy)


def assert_type_error_does_not_escape(callable_):
    """A malformed field must come back as a denial, never as an exception."""
    result = callable_()
    assert isinstance(result, tuple) and len(result) == 2
    valid, reason = result
    assert valid is False
    assert isinstance(reason, str) and reason


# ---------------------------------------------------------------------------
# A. opposite direction
# ---------------------------------------------------------------------------
def test_crossing_to_the_opposing_carriageway_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["to_lane_id"] = "G_V_B_2_3:B0"
    deny_everywhere(policy, "crossing_direction_mismatch")


def test_crossing_from_the_opposing_carriageway_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:B0->G_V_B_2_3:B1:left")
    crossing["from_lane_id"] = "G_V_B_2_3:F0"
    deny_everywhere(policy, "crossing_direction_mismatch")


# ---------------------------------------------------------------------------
# B. curb / out of range
# ---------------------------------------------------------------------------
def test_lane_index_beyond_the_carriageway_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["to_lane_id"] = "G_V_B_2_3:F9"
    deny_everywhere(policy, "crossing_lane_index_out_of_range")


def test_negative_lane_index_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["from_lane_id"] = "G_V_B_2_3:F-1"
    crossing["to_lane_id"] = "G_V_B_2_3:F0"
    deny_everywhere(policy, "crossing_lane_index_out_of_range")


def test_crossing_on_the_outer_edge_stripe_offset_is_denied():
    # A two-lane carriageway has exactly one interior divider at 3.5 m; the
    # 7.0 m offset is the outer lane edge and must not carry a crossing.
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["boundary_offset_from_road_center_m"] = 7.0
    deny_everywhere(policy, "boundary_offset_mismatch")


# ---------------------------------------------------------------------------
# C. non-adjacent
# ---------------------------------------------------------------------------
def test_skipping_one_lane_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_D_3_4:F0->G_V_D_3_4:F1:left")
    crossing["to_lane_id"] = "G_V_D_3_4:F2"
    deny_everywhere(policy, "non_adjacent_lane_pair")


def test_skipping_one_lane_in_the_b_direction_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_D_3_4:B0->G_V_D_3_4:B1:left")
    crossing["to_lane_id"] = "G_V_D_3_4:B2"
    deny_everywhere(policy, "non_adjacent_lane_pair")


# ---------------------------------------------------------------------------
# D. left / right swapped
# ---------------------------------------------------------------------------
def test_declared_side_must_match_the_lane_order():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["from_side"] = "right"
    deny_everywhere(policy, "crossing_side_mismatch")


def test_b_direction_side_swap_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_H_4_A_B:B0->G_H_4_A_B:B1:left")
    crossing["from_side"] = "right"
    deny_everywhere(policy, "crossing_side_mismatch")


def test_wrong_from_lane_index_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    crossing["from_lane_index"] = 1
    deny_everywhere(policy, "crossing_side_mismatch")


def test_side_flipped_boundary_offset_sign_is_denied():
    policy = policy_clone()
    crossing = record_for(policy, "G_V_B_2_3:B0->G_V_B_2_3:B1:left")
    crossing["boundary_offset_from_road_center_m"] = -3.5 + 7.0
    deny_everywhere(policy, "boundary_offset_mismatch")


# ---------------------------------------------------------------------------
# E. junction / interval
# ---------------------------------------------------------------------------
def test_interval_starting_inside_the_junction_exclusion_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["longitudinal_range_m"] = [10.0, 59.0]
    deny_everywhere(policy, "longitudinal_range_invalid_or_near_junction")


def test_interval_ending_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["longitudinal_range_m"] = [59.0, 59.0]
    deny_everywhere(policy, "longitudinal_range_invalid_or_near_junction")


def test_interval_reaching_the_far_exclusion_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["longitudinal_range_m"] = [20.0, 70.0]
    deny_everywhere(policy, "longitudinal_range_invalid_or_near_junction")


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_interval_is_denied(bad):
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["longitudinal_range_m"] = [20.0, bad]
    deny_everywhere(policy, "longitudinal_range_invalid_or_near_junction")


def test_non_finite_boundary_offset_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")[
        "boundary_offset_from_road_center_m"] = float("nan")
    deny_everywhere(policy, "boundary_offset_mismatch")


# ---------------------------------------------------------------------------
# F. marking type and permission
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("marking", ["double_yellow_solid", "solid_white",
                                     "zebra_and_stop_line", "dashed_yellow",
                                     "DASHED_WHITE", "cyan"])
def test_any_marking_other_than_dashed_white_is_denied(marking):
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["marking_type"] = marking
    deny_everywhere(policy, "unknown_or_forbidden_crossing_record")


@pytest.mark.parametrize("permission", ["prohibited", "unknown", "ALLOWED",
                                       "candidate", None, True, 1])
def test_any_permission_other_than_the_allowed_literal_is_denied(permission):
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")[
        "crossing_permission"] = permission
    deny_everywhere(policy, "unknown_or_forbidden_crossing_record")


def test_default_unknown_permission_must_stay_prohibited():
    policy = policy_clone()
    policy["policy"]["other_or_unknown"] = "allowed"
    deny_everywhere(policy, "invalid_default_policy")


def test_candidate_marking_must_stay_dashed_white():
    policy = policy_clone()
    policy["policy"]["candidate_allowed_marking"] = "solid_white"
    deny_everywhere(policy, "invalid_candidate_marking")


@pytest.mark.parametrize("key", ["double_yellow", "curb"])
def test_forbidden_boundary_policy_cannot_be_relaxed(key):
    policy = policy_clone()
    policy["policy"][key] = "allowed"
    deny_everywhere(policy, "invalid_forbidden_boundary_policy")


# ---------------------------------------------------------------------------
# G. evidence
# ---------------------------------------------------------------------------
def test_missing_marking_evidence_is_denied():
    policy = policy_clone()
    del policy["marking_evidence"]
    deny_everywhere(policy, "missing_or_conflicting_marking_evidence")


def test_tampered_marking_evidence_is_denied():
    policy = policy_clone()
    policy["marking_evidence"][0]["rule"] = "dashes are optional"
    deny_everywhere(policy, "missing_or_conflicting_marking_evidence")


def test_extra_marking_evidence_entry_is_denied():
    policy = policy_clone()
    policy["marking_evidence"].append(copy.deepcopy(policy["marking_evidence"][0]))
    deny_everywhere(policy, "missing_or_conflicting_marking_evidence")


def test_crossing_without_mesh_evidence_is_denied():
    policy = policy_clone()
    del record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["evidence"]
    deny_everywhere(policy, "missing_mesh_evidence")


def test_crossing_evidence_of_the_wrong_kind_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["evidence"]["kind"] = "manual_review"
    deny_everywhere(policy, "missing_mesh_evidence")


def test_crossing_evidence_with_a_foreign_world_hash_is_denied():
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["evidence"][
        "source_world_sha256"] = "0" * 64
    deny_everywhere(policy, "crossing_world_hash_mismatch")


@pytest.mark.parametrize("field,value", [
    ("generator", ""),
    ("marking_layer", "GRID_YELLOW"),
    ("marking_layer", None),
])
def test_incomplete_mesh_evidence_is_denied(field, value):
    policy = policy_clone()
    record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")["evidence"][field] = value
    deny_everywhere(policy, "incomplete_mesh_evidence")


# ---------------------------------------------------------------------------
# H. conflicts
# ---------------------------------------------------------------------------
def test_duplicate_crossing_id_is_denied():
    policy = policy_clone()
    clone = copy.deepcopy(record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left"))
    policy["crossings"].append(clone)
    deny_everywhere(policy, "duplicate_crossing")


def test_duplicate_directed_triple_under_a_new_id_is_denied():
    policy = policy_clone()
    clone = copy.deepcopy(record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left"))
    clone["id"] = "G_V_B_2_3:F0->G_V_B_2_3:F1:left:copy"
    policy["crossings"].append(clone)
    deny_everywhere(policy, "duplicate_crossing")


def test_boundary_record_returns_none_when_the_triple_is_ambiguous():
    graph = dict(GRAPH)
    duplicate = copy.deepcopy(GRAPH["lane_boundaries"][0])
    graph["lane_boundaries"] = list(GRAPH["lane_boundaries"]) + [duplicate]
    first = GRAPH["lane_boundaries"][0]
    assert boundary_record(graph, first["from_lane_id"], first["to_lane_id"],
                           first["from_side"]) is None


def test_boundary_record_returns_none_for_unknown_lanes():
    assert boundary_record(GRAPH, "G_V_B_2_3:F0", "outside:lane", "left") is None
    assert boundary_record(GRAPH, "G_V_B_2_3:F0", "G_V_B_2_3:B0", "left") is None
    assert boundary_record(GRAPH, "G_V_B_2_3:F0", "G_V_B_2_3:F1", "straight") is None
    assert boundary_record(GRAPH, None, "G_V_B_2_3:F1", "left") is None


# ---------------------------------------------------------------------------
# I. staleness
# ---------------------------------------------------------------------------
def test_world_changed_by_one_byte_is_denied(tmp_path):
    changed = tmp_path / "changed.wbt"
    original = WORLD.read_bytes()
    changed.write_bytes(original[:-1] + bytes([original[-1] ^ 0x01]))
    assert changed.stat().st_size == len(original)
    assert_denied(POLICY, "world_hash_mismatch", world=changed)


def test_policy_changed_by_one_byte_is_denied(tmp_path):
    changed = tmp_path / "changed.lane_change_policy.json"
    original = POLICY_FILE.read_bytes()
    # One byte, same length, still valid JSON: only the hash can catch this.
    mutated = original.replace(b"white_dashes_only_v2", b"white_dashes_only_vX")
    assert len(mutated) == len(original) and mutated != original
    changed.write_bytes(mutated)
    json.loads(changed.read_text(encoding="utf-8"))
    valid, reason = validated_graph_map(GRAPH, WORLD, changed)
    assert (valid, reason) == (False, "policy_hash_mismatch")


def test_graph_boundaries_out_of_step_with_policy_are_denied():
    graph = dict(GRAPH)
    graph["lane_boundaries"] = list(GRAPH["lane_boundaries"])[:-1]
    assert validated_graph_map(graph, WORLD, POLICY_FILE) == (
        False, "graph_boundary_policy_mismatch")


def test_unsupported_schema_version_is_denied():
    policy = policy_clone()
    policy["schema_version"] = POLICY_SCHEMA_VERSION + 1
    deny_everywhere(policy, "unsupported_policy_schema")


@pytest.mark.parametrize("version", [None, "2", 1, 0, True])
def test_any_other_schema_version_is_denied(version):
    policy = policy_clone()
    policy["schema_version"] = version
    assert_denied(policy, "unsupported_policy_schema")


def test_missing_policy_file_is_denied(tmp_path):
    valid, reason = validated_graph_map(GRAPH, WORLD, tmp_path / "absent.json")
    assert (valid, reason) == (False, "world_or_policy_unavailable")


def test_invalid_lane_change_map_metadata_is_denied():
    graph = dict(GRAPH)
    graph["lane_change_map"] = {**GRAPH["lane_change_map"], "valid": False,
                                "reason": "upstream_denied"}
    assert validated_graph_map(graph, WORLD, POLICY_FILE) == (False, "upstream_denied")


# ---------------------------------------------------------------------------
# J. malformed types must deny, never raise
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("mutate", [
    lambda policy: policy.__setitem__("crossings", "not-a-list"),
    lambda policy: policy.__setitem__("roads", {"G_V_B_2_3": {}}),
    lambda policy: policy.__setitem__("actor_defs", "not-a-list"),
    lambda policy: policy.__setitem__("policy", None),
    lambda policy: policy.__setitem__("policy", []),
    lambda policy: policy.__setitem__("crossings", [None]),
    lambda policy: policy.__setitem__("crossings", ["not-a-dict"]),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("from_lane_id", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("from_side", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("longitudinal_range_m", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("longitudinal_range_m", [20]),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("longitudinal_range_m", [None, None]),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("longitudinal_range_m", ["twenty", 59.0]),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("boundary_offset_from_road_center_m", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("boundary_offset_from_road_center_m", "3.5"),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("from_lane_index", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("direction", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("road_id", None),
    lambda policy: record_for(policy, "G_V_B_2_3:F0->G_V_B_2_3:F1:left")
    .__setitem__("road_id", "G_V_C_3_4"),
])
def test_malformed_policy_field_denies_and_never_raises(mutate):
    policy = policy_clone()
    mutate(policy)
    assert_type_error_does_not_escape(
        lambda: validate_policy(policy, graph=GRAPH, world_path=WORLD))
    assert_no_downstream_permission(policy)


@pytest.mark.parametrize("mutate,reason", [
    (lambda policy: policy["roads"][0].__setitem__("lanes_each_way", "x"),
     "malformed_road_record"),
    (lambda policy: policy["roads"][0].__setitem__("lanes_each_way", None),
     "malformed_road_record"),
    (lambda policy: policy["roads"][0].__setitem__("length_m", None),
     "malformed_road_record"),
    (lambda policy: policy["roads"][0].__setitem__("length_m", "x"),
     "malformed_road_record"),
    (lambda policy: policy["roads"][0].__setitem__("road_id", "G_V_Z_9_9"),
     "road_id_mismatch"),
])
def test_malformed_road_record_denies_and_never_raises(mutate, reason):
    policy = policy_clone()
    mutate(policy)
    assert_denied(policy, reason)
    assert_no_downstream_permission(policy)


@pytest.mark.parametrize("candidate", [None, [], "policy", 7, True])
def test_policy_that_is_not_an_object_is_denied(candidate):
    assert_denied(candidate, "unsupported_policy_schema")


def test_attach_policy_never_raises_on_a_broken_policy():
    for candidate in (None, [], {}, {"schema_version": 2}, "nope"):
        attached = dict(GRAPH)
        attach_policy(attached, candidate, POLICY_FILE)
        assert attached["lane_change_map"]["valid"] is False
        assert attached["lane_boundaries"] == []


# ---------------------------------------------------------------------------
# K. positive coverage of every shipped crossing
# ---------------------------------------------------------------------------
def test_the_matrix_covers_two_directions_two_sides_of_adjacent_lanes():
    counts = {}
    for record in POLICY["crossings"]:
        key = (record["direction"], record["from_side"])
        counts[key] = counts.get(key, 0) + 1
        target = int(record["to_lane_id"].rsplit(":", 1)[1][1:])
        source = int(record["from_lane_id"].rsplit(":", 1)[1][1:])
        assert abs(target - source) == 1
    assert counts == {("F", "left"): 38, ("F", "right"): 38,
                      ("B", "left"): 38, ("B", "right"): 38}
    assert sum(counts.values()) == 152


@pytest.mark.parametrize("crossing_id", CROSSING_IDS)
def test_every_shipped_crossing_resolves_both_directions(crossing_id):
    record = record_for(POLICY, crossing_id)
    resolved = boundary_record(GRAPH, record["from_lane_id"],
                               record["to_lane_id"], record["from_side"])
    assert resolved is not None
    # The graph carries the world hash inside each record's evidence, so compare
    # the identity and geometry fields rather than the whole dictionary.
    for key in ("id", "road_id", "direction", "from_lane_id", "to_lane_id",
                "from_lane_index", "from_side",
                "boundary_offset_from_road_center_m", "longitudinal_range_m",
                "marking_type", "crossing_permission"):
        assert resolved[key] == record[key], key
    for direction in ("F", "B"):
        ranges = directed_permission_ranges(record, direction)
        assert ranges is not None
        start_range, sweep = ranges
        assert start_range[0] < start_range[1]
        assert sweep[0] == pytest.approx(20.0)
        assert sweep[1] == pytest.approx(record["longitudinal_range_m"][1] + 25.0)
        assert sweep[1] <= GRAPH["roads"][record["road_id"]]["length_m"] - 20.0 + 1e-9
    # The mirrored direction is a different record, with the other side.
    mirrored = boundary_record(GRAPH, record["to_lane_id"], record["from_lane_id"],
                               "right" if record["from_side"] == "left" else "left")
    assert mirrored is not None
    assert mirrored["id"] != record["id"]
    assert mirrored["direction"] == record["direction"]


def test_every_shipped_crossing_has_a_usable_start_waypoint():
    safe, removed = graph_with_safe_lane_changes(GRAPH, allow_changes=True)
    used = set()
    for edge in safe["edges"]:
        if edge["type"].startswith("change_"):
            used.add((edge["from_lane_id"], edge["to_lane_id"], edge["crossing_side"]))
    shipped = {(record["from_lane_id"], record["to_lane_id"], record["from_side"])
               for record in POLICY["crossings"]}
    assert used == shipped
    assert removed == 5072 - len([e for e in safe["edges"]
                                  if e["type"].startswith("change_")])
