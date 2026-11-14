"""Robot Window destination contract: real catalogue -> real bridge -> payload.

The regression this pins: `destination_routes.ui_catalog()` emitted
`available: True` and a label, while `WebotsMapBridge._make_map()` derived
availability from a `status` field that the normal-entry catalogue never had and
dropped the label, so every destination reached the window as unavailable.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WEBOTS = ROOT / "examples" / "webots_demo"
for _path in (WEBOTS / "controllers" / "group2_demo", WEBOTS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import destination_routes
import junction_plan
import webots_map_bridge


def _payload():
    graph, _source, _sha = junction_plan.load_graph()
    catalogue = destination_routes.ui_catalog(graph)
    return webots_map_bridge.WebotsMapBridge._make_map(graph, catalogue)


def _by_id(payload):
    return {item["id"]: item for item in payload["destinations"]}


def test_supported_road_goals_and_parking_bays_survive_the_bridge():
    payload = _payload()
    assert payload["kind"] == "map"
    entries = _by_id(payload)
    road = entries["C2_RIGHT"]
    assert road["available"] is True
    assert road["kind"] == "road"
    assert road["label"].startswith("Right at G_C2")
    bay = entries["PARK_G_V_D_3_4_L_03"]
    assert bay["available"] is True
    assert bay["kind"] == "parking"
    assert bay["label"].startswith("Park:")
    assert bay["status"] == "available"
    assert bay["reason"] == "available"


def test_unavailable_bays_keep_their_distinct_reason_and_cannot_go():
    payload = _payload()
    entries = _by_id(payload)
    assert entries["PARK_G_V_D_3_4_L_01"]["available"] is False
    assert entries["PARK_G_V_D_3_4_L_01"]["reason"] == "occupied"
    assert entries["PARK_G_V_D_3_4_L_02"]["reason"] == "blocked_approach"
    assert entries["PARK_G_V_D_3_4_L_00"]["reason"] == "unsupported_bay"

    # The exact rule the window applies before it sends "navigate".
    def can_go(destination_id):
        return any(item["id"] == destination_id and item["available"]
                   for item in payload["destinations"])

    assert can_go("C2_RIGHT") is True
    assert can_go("PARK_G_V_D_3_4_L_03") is True
    assert can_go("PARK_G_V_D_3_4_L_01") is False
    assert can_go("PARK_G_V_D_3_4_L_02") is False
    assert can_go("PARK_G_V_D_3_4_L_00") is False
    assert can_go("NOT_A_DESTINATION") is False


def test_no_destination_available_flag_was_forced_true():
    payload = _payload()
    assert len(payload["parking"]) == 6
    assert sum(1 for item in payload["parking"] if item["available"]) == 1
    assert all(isinstance(item["available"], bool)
               for item in payload["destinations"])
    # No duplicate ids: a duplicate would make the window's first match win.
    ids = [item["id"] for item in payload["destinations"]]
    assert len(ids) == len(set(ids))


def test_the_eleven_main_exits_reach_the_window_in_their_own_group():
    payload = _payload()
    assert len(payload["original_exits"]) == 11
    original = {item["id"]: item for item in payload["original_exits"]}
    assert "EXIT_G_V_C_1_2" not in original
    assert original["EXIT_G_V_B_1_2"]["group"] == "original_exit"
    assert original["EXIT_G_V_B_1_2"]["parking_space_id"] == "PARK_G_V_B_1_2_R_04"
    assert original["EXIT_G_V_B_1_2"]["label"].startswith("D1")
    assert original["EXIT_G_V_B_1_2"]["main_index"] == 1
    assert original["EXIT_G_V_B_1_2"]["available"] is False
    # Without a coverage matrix an EXIT is not selectable, and the reason is
    # explicit rather than a silent "available".
    assert original["EXIT_G_V_B_1_2"]["reason"] == "coverage_matrix_missing"
    ids = [item["id"] for item in payload["destinations"]]
    assert len(ids) == len(set(ids))
    assert all(item.get("group") for item in payload["destinations"])


def test_legacy_status_catalogue_still_maps_availability():
    legacy = {"id": "LEGACY_BAY", "x": 1.0, "y": 2.0, "status": "available"}
    payload = webots_map_bridge.WebotsMapBridge._destination_payload(
        legacy, "parking")
    assert payload["available"] is True
    assert payload["label"] == "LEGACY_BAY"
    assert payload["kind"] == "parking"
    closed = {"id": "LEGACY_OFF", "x": 1.0, "y": 2.0, "status": "occupied"}
    payload = webots_map_bridge.WebotsMapBridge._destination_payload(
        closed, "parking")
    assert payload["available"] is False
    assert payload["reason"] == "occupied"
