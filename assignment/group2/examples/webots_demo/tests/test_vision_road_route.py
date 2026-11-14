"""Offline checks for the experimental no-lane-change junction route policy.

The representative connections and the consecutive-junction handover use the
real city navigation graph. The rejection cases use a small generated junction
built with the same generator. These tests drive no vehicle and no Webots world.
"""

from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import generate_webots_waypoints as gw
import vision_road_route as vrr
from navigation_route_planner import create_route

GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
DEST_PATH = WEBOTS / "waypoints" / "grid_destinations.json"
START_WAYPOINT = "G_V_B_1_2:F0:00000"  # real start lane, forward lane 0 of G_V_B_1_2
EXIT_ID = "EXIT_G_V_B_1_2"


@pytest.fixture(scope="module")
def city_graph():
    return json.loads(GRAPH_PATH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def exit_goal():
    catalogue = json.loads(DEST_PATH.read_text(encoding="utf-8"))
    entry = next(item for item in catalogue["exits"] if item["id"] == EXIT_ID)
    return entry["waypoint_id"]


def _pose(graph, waypoint_id):
    node = graph["waypoints"][waypoint_id]
    return node["x"], node["y"], node["heading_rad"]


def _lane_count(graph, lane):
    road = graph["roads"][lane["road_id"]]
    if lane["direction"] == "F":
        return road["number_of_forward_lanes"]
    return road["number_of_lanes"] - road["number_of_forward_lanes"]


def _connectors_in_route_order(route):
    """One record per connector instance, in the order the route crosses them."""
    ordered = []
    last = None
    for record in route["connectors"]:
        key = (record["connector_id"], record["from_lane_id"], record["to_lane_id"])
        if key != last:
            ordered.append(record)
        last = key
    return ordered


@pytest.fixture(scope="module")
def representative_route(city_graph, exit_goal):
    return vrr.create_vision_road_route(city_graph, _pose(city_graph, START_WAYPOINT), exit_goal)


def _mini_graph():
    """Three-road junction J with a 3-lane westbound approach, 3-lane eastbound exit."""
    roads = {
        "H_W": {"id": "H_W", "name": "H_W", "start_junction": "", "end_junction": "J",
                "number_of_lanes": 3, "number_of_forward_lanes": 3, "width_m": 10.5,
                "speed_mps": 13.9, "centerline": [(-60.0, 0.0, 0.0), (-6.0, 0.0, 0.0)]},
        "H_E": {"id": "H_E", "name": "H_E", "start_junction": "J", "end_junction": "",
                "number_of_lanes": 3, "number_of_forward_lanes": 3, "width_m": 10.5,
                "speed_mps": 13.9, "centerline": [(6.0, 0.0, 0.0), (60.0, 0.0, 0.0)]},
        "V_N": {"id": "V_N", "name": "V_N", "start_junction": "", "end_junction": "J",
                "number_of_lanes": 2, "number_of_forward_lanes": 2, "width_m": 7.0,
                "speed_mps": 13.9, "centerline": [(0.0, -60.0, 0.0), (0.0, -6.0, 0.0)]},
    }
    junctions = {"J": {"id": "J", "x": 0.0, "y": 0.0, "connected_road_ids": ["H_W", "H_E", "V_N"]}}
    return gw.generate(roads, junctions, step=5.0, traffic_side="left", turn_step=3.0)


# ---------------------------------------------------------------------------
# Representative connections on the real city graph
# ---------------------------------------------------------------------------


def test_route_uses_no_change_edges_and_removes_them_before_search(city_graph, exit_goal):
    route = vrr.create_vision_road_route(city_graph, _pose(city_graph, START_WAYPOINT), exit_goal)
    assert route["route_uses_lane_change_edge"] is False
    assert route["lane_change_edges_removed_before_search"] > 0
    assert not any(edge["type"].startswith("change_") for edge in route["edges"])
    assert route["start_id"] == START_WAYPOINT
    assert route["goal_id"] == exit_goal


def test_every_connector_on_route_has_traceable_identity_and_is_accepted(
    city_graph, representative_route
):
    connectors = _connectors_in_route_order(representative_route)
    assert connectors, "the representative route must cross at least one junction"
    for record in connectors:
        assert record["accepted"] is True
        assert record["reason"] == "accepted"
        assert record["policy_id"] == vrr.POLICY_ID
        assert record["connector_id"] is not None
        assert record["connector_id"].startswith(record["junction_id"] + ":C")
        assert record["from_lane_id"] in city_graph["lanes"]
        assert record["to_lane_id"] in city_graph["lanes"]
        assert record["maneuver"] in ("straight", "left", "right")


def test_right_turn_enters_rightmost_lane(city_graph, representative_route):
    rights = [c for c in _connectors_in_route_order(representative_route)
              if c["maneuver"] == "right"]
    assert rights, "the representative route includes a right turn at G_B2"
    for record in rights:
        assert city_graph["lanes"][record["from_lane_id"]]["lane_index"] == 0


def test_left_turns_enter_and_exit_leftmost_lanes(city_graph):
    lefts = [edge for edge in city_graph["edges"]
             if edge["type"] == "left" and edge.get("junction_id") == "G_B2"]
    assert lefts
    accepted = [e for e in lefts if vrr.connector_applicability(city_graph, e)["accepted"]]
    assert accepted, "G_B2 has no accepted left connector"
    for edge in accepted:
        entry = city_graph["lanes"][edge["from_lane_id"]]
        exit_lane = city_graph["lanes"][edge["to_lane_id"]]
        assert entry["lane_index"] == _lane_count(city_graph, entry) - 1
        assert exit_lane["lane_index"] == _lane_count(city_graph, exit_lane) - 1


# Explicit allow-list: the two representative connectors on a validation junction
# ---------------------------------------------------------------------------

SCENE_PATH = WEBOTS / "scenarios" / "junction_validation_J3.json"
ALLOW_PATH = WEBOTS / "tools" / "junction_connector_allowlist.json"


def _build_scene(allow, *, roads_override=None):
    """Generate the validation junction and the two-junction layout with the real generator."""
    scene = json.loads(SCENE_PATH.read_text(encoding="utf-8"))
    roads = {}
    for rid, r in scene["roads"].items():
        roads[rid] = {"id": rid, "name": rid, "start_junction": r["start_junction"],
                      "end_junction": r["end_junction"], "number_of_lanes": r["lanes"],
                      "number_of_forward_lanes": r["forward_lanes"], "width_m": r["width_m"],
                      "speed_mps": r["speed_mps"],
                      "centerline": [(x, y, 0.0) for x, y in r["centreline_m"]]}
    junctions = {jid: {"id": jid, "x": j["x"], "y": j["y"], "connected_road_ids": j["connected_road_ids"]}
                 for jid, j in scene["junctions"].items()}
    return gw.generate(roads, junctions, step=scene["step_m"], traffic_side=scene["traffic_side"],
                       turn_step=scene["turn_step_m"], experimental_connectors=allow)


@pytest.fixture(scope="module")
def allowlist():
    return gw.load_experimental_connectors(ALLOW_PATH)


@pytest.fixture(scope="module")
def j3_graph(allowlist):
    return _build_scene(allowlist)


def _allow_rationale(allowlist, road, lane, maneuver, to_road, to_lane):
    entry = next(e for e in allowlist if e["from_road"] == road and e["from_lane"] == lane
                 and e["maneuver"] == maneuver and e["to_road"] == to_road and e["to_lane"] == to_lane)
    return entry["rationale"]


def _lane_pose(graph, lane_id):
    w = graph["waypoints"][graph["lanes"][lane_id]["waypoint_ids"][0]]
    return (w["x"], w["y"], w["heading_rad"])


def _lane_goal(graph, lane_id):
    return graph["waypoints"][graph["lanes"][lane_id]["waypoint_ids"][-1]]["id"]


def _connector_set(route):
    return {(c["maneuver"], c["from_lane_id"], c["to_lane_id"]) for c in route["connectors"]}


def test_representative_straight_middle_to_left_exit_is_generated_allowed_and_geometric(j3_graph, allowlist):
    """Middle entry continues straight onto the left exit lane (index 2 of 3)."""
    edge = next(e for e in j3_graph["edges"]
                if e.get("junction_id") == "J" and e["type"] == "straight"
                and e["from_lane_id"] == "H_W:F1" and e["to_lane_id"] == "H_E:F2")
    assert edge["experimental_rule"] == _allow_rationale(allowlist, "H_W", 1, "straight", "H_E", 2)
    record = vrr.connector_applicability(j3_graph, edge, allowlist)
    assert record["accepted"] is True and record["basis"].startswith("explicit_allowlist")
    assert j3_graph["lanes"]["H_E:F2"]["lane_index"] == 2


def test_representative_left_turn_from_left_entry_to_middle_exit_is_generated_allowed_and_geometric(
        j3_graph, allowlist):
    edge = next(e for e in j3_graph["edges"]
                if e.get("junction_id") == "J" and e["type"] == "left"
                and e["from_lane_id"] == "H_W:F2" and e["to_lane_id"] == "V_S:F1")
    assert edge["experimental_rule"] == _allow_rationale(allowlist, "H_W", 2, "left", "V_S", 1)
    record = vrr.connector_applicability(j3_graph, edge, allowlist)
    assert record["accepted"] is True
    assert j3_graph["lanes"]["V_S:F1"]["lane_index"] == 1


def test_representative_connectors_pass_the_fixed_geometry_thresholds(j3_graph):
    """Thresholds come from the scene file, which was fixed before the run."""
    acc = json.loads(SCENE_PATH.read_text(encoding="utf-8"))["acceptance"]
    for entry, exit_, maneuver, turn in (("H_W:F1", "H_E:F2", "straight", 0.0),
                                         ("H_W:F2", "V_S:F1", "left", 90.0)):
        ids = [e for e in j3_graph["edges"] if e.get("junction_id") == "J"
               and e["from_lane_id"] == entry and e["to_lane_id"] == exit_ and e["type"] == maneuver]
        cid = "J:C" + min({e["to"].split(":C")[1][:5] for e in ids if ":C" in e["to"]})
        nodes = [j3_graph["waypoints"][n] for n in sorted(n for n in j3_graph["waypoints"] if n.startswith(cid + ":"))]
        last = nodes[-1]
        ex = j3_graph["waypoints"][j3_graph["lanes"][exit_]["waypoint_ids"][0]]
        gap = math.hypot(ex["x"] - last["x"], ex["y"] - last["y"])
        jump = ((ex["heading_deg"] - last["heading_deg"] + 180) % 360) - 180
        steps = [abs(((b["heading_deg"] - a["heading_deg"] + 180) % 360) - 180)
                 for a, b in itertools.pairwise(nodes)]
        radius = max(math.hypot(p["x"], p["y"]) for p in nodes)
        turned = ((nodes[-1]["heading_deg"] - nodes[0]["heading_deg"] + 180) % 360) - 180
        assert radius <= acc["max_connector_radius_m"]
        assert gap <= acc["max_end_gap_m"]
        assert abs(jump) <= acc["max_end_heading_jump_deg"]
        assert max(steps) <= acc["max_heading_step_deg"]
        assert abs(turned - turn) <= (acc["straight_turn_tolerance_deg"] if maneuver == "straight"
                                      else acc["left_turn_tolerance_deg"])


def test_unlisted_lateral_connector_is_rejected_even_if_present_in_the_graph(j3_graph, allowlist):
    """Middle entry to the right exit is a lateral connector that is not on the allow-list."""
    unlisted = dict(next(e for e in j3_graph["edges"]
                         if e.get("junction_id") == "J" and e["type"] == "straight"
                         and e["from_lane_id"] == "H_W:F1" and e["to_lane_id"] == "H_E:F2"),
                    to_lane_id="H_E:F0")
    record = vrr.connector_applicability(j3_graph, unlisted, allowlist)
    assert record["accepted"] is False
    assert record["reason"] in ("experimental_connector_not_on_allowlist",
                                "label_mismatch:geometry_implies_straight")


def test_generator_without_allowlist_does_not_create_the_representative_connectors(allowlist):
    """The allow-list is the only way the restored candidates appear. Nothing else is relaxed."""
    graph = _build_scene(())
    pairs = {(e["from_lane_id"], e["to_lane_id"], e["type"]) for e in graph["edges"]
             if e.get("junction_id") == "J" and e["type"] in ("straight", "left", "right")}
    assert ("H_W:F1", "H_E:F2", "straight") not in pairs
    assert ("H_W:F2", "V_S:F1", "left") not in pairs


@pytest.mark.parametrize("mutation, reason_prefix", [
    ("wrong_entry_lane", "label_mismatch"),
    ("wrong_junction", "junction_unknown"),
    ("no_identity", "connector_identity_missing"),
    ("forged_straight_label", "label_mismatch"),
    ("forged_left_label", "label_mismatch"),
])
def test_forged_or_inconsistent_connectors_are_rejected(j3_graph, allowlist, mutation, reason_prefix):
    edge = dict(next(e for e in j3_graph["edges"] if e.get("junction_id") == "J"
                     and e["type"] == "straight" and e["from_lane_id"] == "H_W:F1"
                     and e["to_lane_id"] == "H_E:F2"))
    if mutation == "wrong_entry_lane":
        # A real entry lane of J, but not the one this connector was generated from. The
        # geometry from V_N:F1 to H_E:F2 is not a straight, so the label check refuses it.
        edge["from_lane_id"] = "V_N:F1"
    elif mutation == "wrong_junction":
        edge["junction_id"] = "NOT_A_JUNCTION"
    elif mutation == "no_identity":
        edge["from"], edge["to"] = "H_W:F1:00000", "H_W:F1:00001"
    elif mutation == "forged_straight_label":
        edge["type"] = "straight"
        edge["to_lane_id"] = "V_S:F1"  # a left-turn exit under a straight label
    elif mutation == "forged_left_label":
        edge = dict(next(e for e in j3_graph["edges"] if e.get("junction_id") == "J"
                         and e["type"] == "left" and e["from_lane_id"] == "H_W:F2"
                         and e["to_lane_id"] == "V_S:F1"), type="left", to_lane_id="H_E:F2")
    record = vrr.connector_applicability(j3_graph, edge, allowlist)
    assert record["accepted"] is False
    assert record["reason"].startswith(reason_prefix)


def test_entry_lane_that_leaves_the_junction_is_rejected_as_not_attached(j3_graph, allowlist):
    """H_E:F0 leaves J (it is an exit), so it cannot be the entry of a connector at J."""
    edge = dict(next(e for e in j3_graph["edges"] if e.get("junction_id") == "J"
                     and e["type"] == "straight" and e["from_lane_id"] == "H_W:F1"
                     and e["to_lane_id"] == "H_E:F2"), from_lane_id="H_E:F0")
    record = vrr.connector_applicability(j3_graph, edge, allowlist)
    assert record["accepted"] is False
    assert record["reason"] == "lane_not_attached_to_junction"


def test_wrong_direction_start_cannot_enter_a_junction_connector(j3_graph, allowlist):
    """V_S:F0 is an exit of J (it leaves the junction northbound), so it cannot feed a connector at J."""
    with pytest.raises(vrr.VisionRoutePolicyError, match="unreachable without lane change"):
        vrr.create_vision_road_route(j3_graph, _lane_pose(j3_graph, "V_S:F0"),
                                     _lane_goal(j3_graph, "H_E:F2"), allowlist=allowlist)


def test_route_to_the_left_exit_uses_the_allowed_middle_to_left_straight_only(j3_graph, allowlist):
    route = vrr.create_vision_road_route(j3_graph, _lane_pose(j3_graph, "H_W:F1"),
                                         _lane_goal(j3_graph, "H_E:F2"), allowlist=allowlist)
    assert _connector_set(route) == {("straight", "H_W:F1", "H_E:F2")}
    assert route["route_uses_lane_change_edge"] is False


def test_unreachable_without_a_lane_change_fails_explicitly_and_does_not_switch_lanes(j3_graph, allowlist):
    """Left entry to middle exit needs a lateral swap onto a middle-lane start, which is not allowed."""
    with pytest.raises(vrr.VisionRoutePolicyError, match="unreachable without lane change"):
        vrr.create_vision_road_route(j3_graph, _lane_pose(j3_graph, "H_W:F1"),
                                     _lane_goal(j3_graph, "V_S:F2"), allowlist=allowlist)


def test_start_lane_is_kept_and_not_snapped_to_an_adjacent_lane(j3_graph, allowlist):
    with pytest.raises(vrr.VisionRoutePolicyError):
        vrr.create_vision_road_route(j3_graph, _lane_pose(j3_graph, "H_W:F1"),
                                     _lane_goal(j3_graph, "H_E:F0"), allowlist=allowlist)
    # A route from the start lane is still produced from that same lane when it is reachable.
    route = vrr.create_vision_road_route(j3_graph, _lane_pose(j3_graph, "H_W:F2"),
                                         _lane_goal(j3_graph, "V_S:F1"), allowlist=allowlist)
    assert j3_graph["waypoints"][route["start_id"]]["lane_id"] == "H_W:F2"


# ---------------------------------------------------------------------------
# Two consecutive junctions: the first exit prepares the second action
# ---------------------------------------------------------------------------


def _two_junction_graph():
    """J1 at x=0 and J2 at x=120 on one east-west road, each three lanes, with north exits."""
    R, E = 60.0, 23.0

    def road(rid, start, end, pts):
        return {"id": rid, "name": rid, "start_junction": start, "end_junction": end,
                "number_of_lanes": 3, "number_of_forward_lanes": 3, "width_m": 10.5,
                "speed_mps": 13.9, "centerline": [(x, y, 0.0) for x, y in pts]}

    roads = {
        "W_IN": road("W_IN", "", "J1", [(-R, 0.0), (-E, 0.0)]),
        "MID": road("MID", "J1", "J2", [(E, 0.0), (120.0 - E, 0.0)]),
        "E_OUT": road("E_OUT", "J2", "", [(120.0 + E, 0.0), (120.0 + R, 0.0)]),
        "N_J2": road("N_J2", "J2", "", [(120.0, E), (120.0, R)]),
        "N_J1": road("N_J1", "J1", "", [(0.0, E), (0.0, R)]),
        "S_J1": road("S_J1", "", "J1", [(0.0, -R), (0.0, -E)]),
        "S_J2": road("S_J2", "", "J2", [(120.0, -R), (120.0, -E)]),
    }
    junctions = {
        "J1": {"id": "J1", "x": 0.0, "y": 0.0, "connected_road_ids": ["W_IN", "MID", "N_J1", "S_J1"]},
        "J2": {"id": "J2", "x": 120.0, "y": 0.0, "connected_road_ids": ["MID", "E_OUT", "N_J2", "S_J2"]},
    }
    return gw.generate(roads, junctions, step=2.0, traffic_side="left", turn_step=0.5,
                       experimental_connectors=[])


@pytest.fixture(scope="module")
def two_junction_graph():
    return _two_junction_graph()


def test_first_exit_lane_is_the_second_junctions_entry_for_the_next_action(two_junction_graph):
    """J1 straight onto its left exit MID:F2 prepares J2's left turn, which needs MID:F2."""
    route = vrr.create_vision_road_route(two_junction_graph, _lane_pose(two_junction_graph, "W_IN:F2"),
                                         _lane_goal(two_junction_graph, "N_J2:F2"))
    connectors = _connectors_in_route_order(route)
    assert [c["junction_id"] for c in connectors] == ["J1", "J2"]
    assert connectors[0]["to_lane_id"] == connectors[1]["from_lane_id"] == "MID:F2"
    assert connectors[1]["maneuver"] == "left"
    assert route["route_uses_lane_change_edge"] is False


def test_consecutive_junctions_reach_the_east_exit_through_the_left_lane_only(two_junction_graph):
    route = vrr.create_vision_road_route(two_junction_graph, _lane_pose(two_junction_graph, "W_IN:F2"),
                                         _lane_goal(two_junction_graph, "E_OUT:F2"))
    connectors = _connectors_in_route_order(route)
    assert [(c["junction_id"], c["maneuver"]) for c in connectors] == [("J1", "straight"), ("J2", "straight")]
    assert connectors[0]["to_lane_id"] == connectors[1]["from_lane_id"] == "MID:F2"


def test_lane_change_is_refused_between_the_two_junctions(two_junction_graph):
    """From the middle entry, reaching the left-most east exit needs a lateral swap on MID: refused."""
    with pytest.raises(vrr.VisionRoutePolicyError, match="unreachable without lane change"):
        vrr.create_vision_road_route(two_junction_graph, _lane_pose(two_junction_graph, "W_IN:F1"),
                                     _lane_goal(two_junction_graph, "E_OUT:F2"))


def test_unlisted_shortcut_is_removed_before_the_search_not_rejected_after(j3_graph, allowlist):
    """An unlisted connector that the unfiltered search would prefer is removed before the search.

    The shortcut is injected with the real cubic-curve geometry and tagged as an experiment, so it is
    a genuine connector that is simply not on the allow-list. The route policy must not use it.
    """
    import copy
    graph = copy.deepcopy(j3_graph)
    start_node = graph["waypoints"][graph["lanes"]["H_W:F1"]["waypoint_ids"][-1]]
    target_node = graph["waypoints"][graph["lanes"]["H_E:F2"]["waypoint_ids"][0]]
    points = gw.cubic_curve((start_node["x"], start_node["y"], start_node["z"]), start_node["heading_rad"],
                            (target_node["x"], target_node["y"], target_node["z"]),
                            target_node["heading_rad"], 0.5)
    previous = start_node["id"]
    for index, point in enumerate(points[1:-1], 1):
        node_id = f"J:C99999:{index:04d}"
        graph["waypoints"][node_id] = {"id": node_id, "x": point[0], "y": point[1], "z": point[2],
                                       "heading_rad": 0.0, "heading_deg": 0.0, "kind": "straight",
                                       "road_id": None, "lane_id": None, "lane_index": None,
                                       "direction": None, "speed_mps": 8.0, "junction_id": "J",
                                       "maneuver": "straight", "from_lane_id": "H_W:F1",
                                       "to_lane_id": "H_E:F0", "next": [], "previous": []}
        graph["edges"].append({"from": previous, "to": node_id, "type": "straight", "speed_mps": 8.0,
                               "junction_id": "J", "from_lane_id": "H_W:F1", "to_lane_id": "H_E:F0",
                               "experimental_rule": "unlisted_probe"})
        previous = node_id
    graph["edges"].append({"from": previous, "to": graph["lanes"]["H_E:F0"]["waypoint_ids"][0],
                           "type": "straight", "speed_mps": 8.0, "junction_id": "J",
                           "from_lane_id": "H_W:F1", "to_lane_id": "H_E:F0",
                           "experimental_rule": "unlisted_probe"})
    goal = _lane_goal(graph, "H_E:F0")
    # Without the policy, the search may use the probe; with it, the probe is never used.
    with pytest.raises(vrr.VisionRoutePolicyError):
        vrr.create_vision_road_route(graph, _lane_pose(graph, "H_W:F1"), goal, allowlist=allowlist)
    assert not any(e.get("experimental_rule") == "unlisted_probe"
                   for e in vrr.usable_edges(graph, allowlist))



# Unreachable goals fail explicitly and never fall back to change edges
# ---------------------------------------------------------------------------


def test_goal_reachable_only_through_change_edges_raises_explicitly(city_graph):
    """Strip all connectors and follows: only change edges remain. The policy must
    report unreachable rather than route through a change edge."""
    stripped = dict(city_graph)
    stripped["edges"] = [e for e in city_graph["edges"]
                         if e["type"].startswith("change_")]
    goal = "G_V_B_2_3:F0:00010"
    with pytest.raises(vrr.VisionRoutePolicyError, match="unreachable without lane change"):
        vrr.create_vision_road_route(stripped, _pose(city_graph, START_WAYPOINT), goal)


def test_unknown_goal_is_rejected_explicitly(city_graph):
    with pytest.raises(vrr.VisionRoutePolicyError, match="absent"):
        vrr.create_vision_road_route(city_graph, _pose(city_graph, START_WAYPOINT), "NO_SUCH")


def test_start_pose_on_the_reverse_lane_stays_on_the_reverse_lane(city_graph):
    """A pose on the opposite-direction lane starts on that lane, never on the forward lane.

    Nearest-waypoint snapping rejects waypoints whose heading differs by more
    than 65 degrees, so the start cannot be moved to the neighbouring forward
    lane to manufacture reachability.
    """
    reverse_start = "G_V_B_1_2:B0:00000"
    node = city_graph["waypoints"][reverse_start]
    pose = (node["x"], node["y"], node["heading_rad"])
    route = vrr.create_vision_road_route(city_graph, pose, "G_V_B_1_2:B0:00010")
    assert route["start_id"] == reverse_start
    assert city_graph["lanes"][node["lane_id"]]["direction"] == "B"
    assert route["route_uses_lane_change_edge"] is False


# ---------------------------------------------------------------------------
# Consecutive junctions: the exit of one junction prepares the next action
# ---------------------------------------------------------------------------


def test_exit_lane_of_one_junction_is_entry_lane_of_the_next(representative_route):
    """The G_B2 right turn exits onto G_H_2_B_C:F2, which is the entry of G_C2's left."""
    connectors = _connectors_in_route_order(representative_route)
    by_junction = {}
    for record in connectors:
        by_junction.setdefault(record["junction_id"], record)
    first = by_junction["G_B2"]
    second = by_junction["G_C2"]
    assert first["maneuver"] == "right"
    assert second["maneuver"] == "left"
    assert first["to_lane_id"] == second["from_lane_id"] == "G_H_2_B_C:F2"


def test_route_chain_has_no_gap_between_consecutive_connectors(city_graph, representative_route):
    """The route leaves one connector on an exit lane and enters the next from
    that same lane, unless it runs along an ordinary road between the two."""
    connectors = _connectors_in_route_order(representative_route)
    assert len(connectors) >= 2
    edges = representative_route["edges"]
    for previous, current in itertools.pairwise(connectors):
        exit_lane = previous["to_lane_id"]
        entry_lane = current["from_lane_id"]
        if exit_lane == entry_lane:
            continue
        # Otherwise the route must travel the exit lane forward to the entry
        # lane: every edge between them is a follow edge on one road.
        between = []
        recording = False
        for edge in edges:
            if edge.get("to_lane_id") == exit_lane or edge.get("from_lane_id") == exit_lane:
                recording = True
            if recording:
                between.append(edge)
            if edge.get("from_lane_id") == entry_lane and recording:
                break
        assert between, "connectors are not chained through the route"
        assert all(e["type"] == "follow" or e["type"] in ("straight", "left", "right")
                   for e in between)
        assert not any(e["type"].startswith("change_") for e in between)


# ---------------------------------------------------------------------------
# Legacy create_route keeps its existing behaviour and fields
# ---------------------------------------------------------------------------


def test_legacy_route_policy_is_unchanged_and_keeps_its_fields(city_graph):
    catalogue = json.loads(DEST_PATH.read_text(encoding="utf-8"))
    legacy = create_route(city_graph, catalogue, _pose(city_graph, START_WAYPOINT), EXIT_ID)
    for key in ("lane_change_edges_excluded_from_no_change_route",
                "lane_change_edges_rejected_by_map",
                "route_uses_lane_change_edge",
                "turn_entry_lanes_checked"):
        assert key in legacy
    # The legacy router does not carry the experimental policy identity.
    assert "policy_id" not in legacy
