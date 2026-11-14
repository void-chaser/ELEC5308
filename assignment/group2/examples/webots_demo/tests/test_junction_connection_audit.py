"""Offline checks for the junction-connection audit vocabulary.

The audit must explain a present connector and an absent candidate with the same
functions. These tests pin the two calibration cases:

* the graph's own lane drop at G_C4 (C00128 / C00129) merges into one exit lane
  and touches at the mouth - it must stay classified as a merge, not a conflict;
* the review's C2 candidate (F0 -> F2) sweeps across the F1 lane and must be
  classified from that measured crossing, not from a lane-index difference.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import audit_junction_connections as audit

GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
C4_LANE_DROP = ("G_C4:C00128", "G_C4:C00129")
C2_ENTRY = "G_V_C_1_2:F0"
C2_EXIT = "G_V_C_2_3:F2"
C2_CONFLICT = "G_C2:C00078"


@pytest.fixture(scope="module")
def city_graph():
    return json.loads(GRAPH_PATH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def c4_records(city_graph):
    return audit.build_records(city_graph, junctions={"G_C4"})


@pytest.fixture(scope="module")
def c4_classification(city_graph, c4_records):
    return audit.classify_present(city_graph, c4_records)


def _relation_between(records, first, second, graph):
    a = next(record for record in records if record["connector"] == first)
    b = next(record for record in records if record["connector"] == second)
    return audit.relation(a, b, graph), audit.relation(b, a, graph)


def _c2_candidates(city_graph, present):
    keys = {(row["junction"], row["entry_lane"], row["exit_lane"],
             row["maneuver"]) for row in present}
    return audit.build_candidates(city_graph, keys, junctions={"G_C2"})


def test_the_c4_lane_drop_is_a_merge_in_both_directions(city_graph, c4_records):
    forward, backward = _relation_between(c4_records, *C4_LANE_DROP, city_graph)
    for value in (forward, backward):
        assert value["severity"] == "merge"
        assert value["shared_exit"] is True
        assert value["same_approach"] is True
        assert value["meaningful_crossings"] == 0
        assert value["min_centerline_distance_m"] < audit.VEHICLE_WIDTH_M


def test_the_c4_merge_is_not_reported_as_a_conflict(c4_classification):
    assert "conflict" not in c4_classification["severity_counts"]
    for row in c4_classification["rows"]:
        if row["connector"] in C4_LANE_DROP:
            assert row["adjacent_lane_crossings"] == []
            severities = {item["severity"] for item in row["interactions"]}
            assert "conflict" not in severities


def test_no_present_connector_crosses_an_adjacent_lane(city_graph):
    records = audit.build_records(city_graph)
    crossing = [row["connector"] for row in records if row["adjacent_crossings"]]
    assert crossing == []


def test_the_c2_candidate_is_rejected_by_a_measured_crossing(city_graph):
    present = audit.build_records(city_graph, junctions={"G_C2"})
    candidates = _c2_candidates(city_graph, present)
    target = next(item for item in candidates
                  if item["entry_lane"] == C2_ENTRY and item["exit_lane"] == C2_EXIT)
    target = audit.verdict_for(city_graph, target, present)
    assert target["lane_geometry"]["lane_change_evidence"] is True
    assert target["lane_geometry"]["crosses_adjacent_lane_centrelines"] == ["G_V_C_1_2:F1"]
    assert target["lane_geometry"]["lateral_offset_at_exit_m"] == pytest.approx(7.0)
    assert target["verdict"] == "potential_conflict"
    conflicts = [item for item in target["interactions"]
                 if item["severity"] == "conflict"]
    assert [item["with_connector"] for item in conflicts] == [C2_CONFLICT]
    assert conflicts[0]["min_centerline_distance_m"] < audit.VEHICLE_WIDTH_M


def test_a_one_lane_drift_without_crossing_is_policy_only(city_graph):
    present = audit.build_records(city_graph, junctions={"G_C2"})
    candidates = _c2_candidates(city_graph, present)
    target = next(item for item in candidates
                  if item["entry_lane"] == C2_ENTRY
                  and item["exit_lane"] == "G_V_C_2_3:F1")
    target = audit.verdict_for(city_graph, target, present)
    assert target["lane_geometry"]["index_delta"] == 1
    assert target["lane_geometry"]["lateral_offset_at_exit_m"] == pytest.approx(3.5)
    assert target["lane_geometry"]["lane_change_evidence"] is False
    assert target["verdict"] == "policy_excluded"


def test_the_same_relation_function_explains_present_and_candidate_pairs(city_graph):
    present = audit.build_records(city_graph, junctions={"G_C2"})
    candidates = _c2_candidates(city_graph, present)
    target = next(item for item in candidates
                  if item["entry_lane"] == C2_ENTRY and item["exit_lane"] == C2_EXIT)
    target = audit.verdict_for(city_graph, target, present)
    other = next(row for row in present if row["connector"] == C2_CONFLICT)
    assert audit.relation(target, other, city_graph)["severity"] == "conflict"
    c4 = audit.build_records(city_graph, junctions={"G_C4"})
    forward, _backward = _relation_between(c4, *C4_LANE_DROP, city_graph)
    assert forward["severity"] == "merge"


def test_policy_only_candidates_are_not_geometry_failures(city_graph):
    present = audit.build_records(city_graph, junctions={"G_C2", "G_C4"})
    keys = {(row["junction"], row["entry_lane"], row["exit_lane"],
             row["maneuver"]) for row in present}
    candidates = audit.build_candidates(city_graph, keys, junctions={"G_C2", "G_C4"})
    checked = [audit.verdict_for(city_graph, item, present) for item in candidates]
    assert checked
    for item in checked:
        if item["geometry"]["passed"]:
            assert item["classification"]["geometry_failed"] is False
            assert item["verdict"] != "geometry_failure"


def test_the_distance_metric_is_not_a_verdict(city_graph):
    present = audit.build_records(city_graph, junctions={"G_C4"})
    close_pairs = [
        value for value in (
            audit.relation(a, b, city_graph)
            for a in present for b in present if a["connector"] != b["connector"])
        if value["min_centerline_distance_m"] < audit.VEHICLE_WIDTH_M]
    assert close_pairs
    assert all(value["severity"] != "conflict" for value in close_pairs)
