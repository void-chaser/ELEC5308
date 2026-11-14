"""Offline checks for the soft straight-lane preference (issue #54).

The preference is a tie-break among legal, executable routes of the *same*
corridor. These tests pin the lane rule, prove that the real B4 vision-road
entry applies it, and prove that an upcoming turn, a parking approach or a
missing alternative keeps the baseline route. They drive no vehicle and no
Webots world.
"""

from __future__ import annotations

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

import destination_routes
import generate_webots_waypoints as gw
import junction_plan
import vision_road_route as vrr

#: The declared B4 start profile pose (start_profiles.`vision_default`).
START_POSE = (-1.75, -300.0, math.pi / 2)
#: Roads used by the lane-rule checks below.
FOUR_LANE_ROAD = "G_H_2_C_D"      # 4 forward lanes: F0 kerb ... F3 leftmost
TWO_LANE_ROAD = "G_H_4_C_D"       # 2 forward lanes: F0 kerb, F1 left through


@pytest.fixture(scope="module")
def selected_graph():
    graph, source, sha256 = junction_plan.load_graph(exit_selection=True)
    return graph, source, sha256


@pytest.fixture(scope="module")
def router(selected_graph):
    graph, source, sha256 = selected_graph
    return destination_routes.DestinationRouter(graph, graph_source=source,
                                                graph_sha256=sha256)


@pytest.fixture(scope="module")
def cost_model(selected_graph):
    from route_cost_model import RouteCostModel

    graph, _source, _sha256 = selected_graph
    return RouteCostModel.from_graph(graph)


def _plan(router, destination_id):
    return router.plan(START_POSE, destination_id, 1)


def _chain(plan):
    return [(segment.junction_id, segment.connector_id, segment.action,
             segment.entry_lane_id, segment.exit_lane_id)
            for segment in plan.plan.segments]


def _lane_roads(graph, route):
    """Directed-road sequence of a route, ignoring repeated waypoints in a lane."""
    sequence = []
    for waypoint in route["waypoints"]:
        lane_id = waypoint.get("lane_id")
        if not lane_id:
            continue
        lane = graph["lanes"].get(lane_id)
        if lane is None:      # a parking-bay waypoint carries the bay id
            continue
        entry = (lane["road_id"], lane["direction"])
        if not sequence or sequence[-1] != entry:
            sequence.append(entry)
    return sequence


def _simple_chain(*lane_ids):
    """A chain whose judged lanes are lane_ids[:-1] (the last one is the goal)."""
    return [{"to_lane_id": lane_id, "maneuver": "straight"} for lane_id in lane_ids]


# ---------------------------------------------------------------------------
# The lane rule itself
# ---------------------------------------------------------------------------


def test_preferred_through_lane_indices_state_the_issue_rule():
    # 0 is the kerb lane of the direction of travel.
    assert vrr.preferred_through_lane_indices(1) == (0,)
    # Two lanes: the left through lane.
    assert vrr.preferred_through_lane_indices(2) == (1,)
    # Three lanes: the middle lane.
    assert vrr.preferred_through_lane_indices(3) == (1,)
    # Four lanes: both central lanes.
    assert vrr.preferred_through_lane_indices(4) == (1, 2)
    # A wider road keeps the same "as central as the map allows" reading.
    assert vrr.preferred_through_lane_indices(5) == (2,)
    assert vrr.preferred_through_lane_indices(6) == (2, 3)


def test_a_four_lane_road_prefers_both_middle_lanes(selected_graph):
    graph, _source, _sha256 = selected_graph
    preferred = [f"{FOUR_LANE_ROAD}:F{index}" for index in range(4)]
    lanes = [vrr.lane_preference_records(graph, _simple_chain(lane, "G_H_2_D_E:F1"))[0]
             for lane in preferred]
    assert [lane["lane_count"] for lane in lanes] == [4, 4, 4, 4]
    assert [lane["preferred"] for lane in lanes] == [False, True, True, False]
    assert all(lane["preferred_indices"] == [1, 2] for lane in lanes)


def test_a_two_lane_road_prefers_the_left_through_lane(selected_graph):
    graph, _source, _sha256 = selected_graph
    lanes = [vrr.lane_preference_records(
        graph, _simple_chain(f"{TWO_LANE_ROAD}:F{index}", "G_H_4_D_E:F0"))[0]
        for index in range(2)]
    assert [lane["lane_count"] for lane in lanes] == [2, 2]
    assert [lane["preferred"] for lane in lanes] == [False, True]
    assert all(lane["preferred_indices"] == [1] for lane in lanes)


def test_the_goal_lane_and_a_turn_lane_are_not_judged(selected_graph):
    graph, _source, _sha256 = selected_graph
    # The final lane is fixed by the destination: it is never judged.
    final_only = [{"to_lane_id": f"{FOUR_LANE_ROAD}:F3", "maneuver": "straight"}]
    assert vrr.lane_preference_records(graph, final_only) == []
    # A lane whose next movement is a turn is fixed by the maneuver rule.
    before_turn = [{"to_lane_id": f"{FOUR_LANE_ROAD}:F3", "maneuver": "straight"},
                   {"to_lane_id": f"{FOUR_LANE_ROAD}:F3", "maneuver": "left"}]
    assert vrr.lane_preference_records(graph, before_turn) == []


def test_both_central_lanes_are_preferred_and_continuity_breaks_the_tie(selected_graph):
    graph, _source, _sha256 = selected_graph
    # Two consecutive straight lanes on the same four-lane road: keeping the same
    # index is the continuity tie-break when both central lanes are suitable.
    keep = vrr.lane_preference_records(
        graph, _simple_chain(f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F1",
                             f"{FOUR_LANE_ROAD}:F1"))
    shift = vrr.lane_preference_records(
        graph, _simple_chain(f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F2",
                             f"{FOUR_LANE_ROAD}:F2"))
    keep_score = vrr.lane_preference_score(keep)
    shift_score = vrr.lane_preference_score(shift)
    assert keep_score["preferred"] == shift_score["preferred"] == 2
    assert keep_score["index_changes"] == 0
    assert shift_score["index_changes"] == 1
    # Same travel time, so only the continuity tie-break separates them.
    assert vrr.lane_preference_rank(keep_score, 0, 100.0) > vrr.lane_preference_rank(
        shift_score, 0, 100.0)
    # The lateral shape is a separate check over the whole straight run: out to
    # the second middle lane and back is one reversal, staying in one is none.
    together = vrr.straight_run_lane_sequences(
        graph, _simple_chain(f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F1",
                             f"{FOUR_LANE_ROAD}:F1"))
    zig_zag = vrr.straight_run_lane_sequences(
        graph, _simple_chain(f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F2",
                             f"{FOUR_LANE_ROAD}:F1"))
    assert together[0]["lane_ids"] == [
        f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F1"]
    assert together[0]["reversals"] == 0
    assert zig_zag[0]["lane_ids"] == [
        f"{FOUR_LANE_ROAD}:F1", f"{FOUR_LANE_ROAD}:F2", f"{FOUR_LANE_ROAD}:F1"]
    assert zig_zag[0]["reversals"] == 1
    assert vrr.adds_a_lateral_reversal([0], [1]) is True
    assert vrr.adds_a_lateral_reversal([1], [1]) is False


def test_a_lane_count_change_does_not_hide_a_lateral_move(selected_graph):
    """The same lane index on roads with a different lane count is a lateral move.

    The map numbers lanes from the right of the direction of travel, so index 1 of
    three lanes sits further left than index 1 of four lanes. Comparing indices
    would call that "no move"; comparing the normalised position keeps the real
    direction, which is what the reversal check needs.
    """
    graph, _source, _sha256 = selected_graph
    narrow = vrr.lane_position(graph, "G_V_C_4_5:F1")
    wide = vrr.lane_position(graph, "G_V_C_3_4:F1")
    assert (narrow["lane_index"], narrow["lane_count"]) == (1, 3)
    assert (wide["lane_index"], wide["lane_count"]) == (1, 4)
    assert narrow["normalised_lateral"] > wide["normalised_lateral"]
    # A run whose lane count shrinks and grows again is one lateral reversal:
    # F2 of three lanes -> F2 of four lanes -> F2 of three lanes.
    zig_zag = vrr.straight_run_lane_sequences(graph, [
        {"from_lane_id": "G_V_C_2_3:F2", "to_lane_id": "G_V_C_3_4:F2",
         "maneuver": "straight"},
        {"from_lane_id": "G_V_C_3_4:F2", "to_lane_id": "G_V_C_4_5:F2",
         "maneuver": "straight"},
    ])
    assert zig_zag[0]["lane_ids"] == ["G_V_C_2_3:F2", "G_V_C_3_4:F2", "G_V_C_4_5:F2"]
    assert zig_zag[0]["normalised_lateral"] == [1.0, 0.666667, 1.0]
    assert zig_zag[0]["reversals"] == 1


# ---------------------------------------------------------------------------
# The real B4 entry: the two-lane positive case (D11)
# ---------------------------------------------------------------------------


def test_the_b4_entry_moves_d11_onto_the_left_through_lane(router):
    baseline = router.plan(START_POSE, "EXIT_G_H_4_D_E", 1)
    preference = baseline.route["lane_preference"]
    assert preference["enabled"] is True
    assert preference["rule_version"] == vrr.LANE_PREFERENCE_RULE_VERSION
    assert preference["applied"] is True
    assert _chain(baseline) == [
        ("G_C2", "G_C2:C00073", "straight", "G_V_C_1_2:F0", "G_V_C_2_3:F0"),
        ("G_C3", "G_C3:C00101", "straight", "G_V_C_2_3:F0", "G_V_C_3_4:F0"),
        ("G_C4", "G_C4:C00127", "right", "G_V_C_3_4:F0", "G_H_4_C_D:F1"),
        ("G_D4", "G_D4:C00224", "straight", "G_H_4_C_D:F1", "G_H_4_D_E:F0"),
    ]
    # The kerb lane of the two-lane road was the search optimum; the left
    # through lane is preferred and still reaches the same parking bay.
    assert preference["baseline"]["connector_ids"][2] == "G_C4:C00126"
    assert preference["baseline"]["lanes"][1]["lane_id"] == "G_H_4_C_D:F0"
    assert preference["baseline"]["lanes"][1]["preferred"] is False
    assert preference["chosen"]["score"]["preferred"] == 1
    chosen_lane = preference["chosen"]["connector_ids"]
    assert chosen_lane[2] == "G_C4:C00127"
    # The physical travel time grows only by the connector geometry difference.
    delta = (baseline.route["estimated_travel_time_s"]
             - preference["baseline"]["estimated_travel_time_s"])
    assert delta == pytest.approx(0.43, abs=0.01)
    assert delta <= vrr.LANE_PREFERENCE_ETA_TOLERANCE_S
    # The parking approach lane and the declared goal are unchanged.
    assert baseline.parking is not None
    assert baseline.parking.approach_lane_id == "G_H_4_D_E:F0"
    assert _chain(baseline)[-1][4] == baseline.parking.approach_lane_id


def test_the_reported_eta_is_the_physical_time_of_the_chosen_route(selected_graph, router,
                                                                  cost_model):
    graph, _source, _sha256 = selected_graph
    plan = _plan(router, "EXIT_G_H_4_D_E")
    seconds = 0.0
    for edge in plan.route["edges"]:
        length = math.hypot(
            graph["waypoints"][edge["to"]]["x"] - graph["waypoints"][edge["from"]]["x"],
            graph["waypoints"][edge["to"]]["y"] - graph["waypoints"][edge["from"]]["y"])
        seconds += cost_model.edge_time_s(edge, length)
    assert plan.route["estimated_travel_time_s"] == pytest.approx(round(seconds, 2), abs=0.01)
    chosen = plan.route["lane_preference"]["chosen"]
    assert chosen["estimated_travel_time_s"] == plan.route["estimated_travel_time_s"]
    assert chosen["eta_delta_s"] == pytest.approx(0.43, abs=0.01)


# ---------------------------------------------------------------------------
# The constraints that outrank the preference
# ---------------------------------------------------------------------------


def test_the_parking_approach_lane_beats_the_middle_lane(router, selected_graph):
    """D7: the middle lanes of the four-lane road cannot reach the left bay."""
    graph, _source, _sha256 = selected_graph
    plan = _plan(router, "EXIT_G_H_2_D_E")
    preference = plan.route["lane_preference"]
    assert preference["applied"] is False
    assert _chain(plan)[0] == ("G_C2", "G_C2:C00077", "right",
                               "G_V_C_1_2:F0", "G_H_2_C_D:F3")
    # The route keeps the leftmost lane of the four-lane road only because the
    # bay's approach lane is the leftmost lane of the next road.
    assert plan.parking is not None
    assert plan.parking.approach_lane_id == "G_H_2_D_E:F2"
    blocked = preference["blocked_choices"]
    assert len(blocked) == 1
    assert blocked[0]["junction_id"] == "G_C2"
    assert blocked[0]["preferred_indices"] == [1, 2]
    refused = {item["connector_id"]: item for item in blocked[0]["alternatives"]}
    assert refused["G_C2:C00075"]["exit_lane_id"] == "G_H_2_C_D:F1"
    assert refused["G_C2:C00076"]["exit_lane_id"] == "G_H_2_C_D:F2"
    assert all(item["keeps_the_declared_route"] is False for item in refused.values())
    # The plan still enters the bay from its declared approach lane.
    entry = graph["waypoints"][plan.parking.entry_waypoint_id]
    assert entry["lane_id"] == plan.parking.approach_lane_id


def test_an_upcoming_left_turn_keeps_its_entry_lane(router):
    """D10: the left turn keeps the leftmost entry lane, not a central one.

    The D2 C3 left exit changed D10's shortest route: the left turn is now at
    C3 (F2 -> B0), followed by the B3 right turn and the B4 left turn.  The
    constraint is the same one the old C4-left case tested: an upcoming turn
    fixes the entry lane, so the soft straight-lane preference must not move the
    vehicle into a middle lane.  This route has no judged straight run at all,
    so the preference is not applied.
    """
    plan = _plan(router, "EXIT_G_H_4_A_B")
    preference = plan.route["lane_preference"]
    assert preference["applied"] is False
    assert preference["reason"] == "no_consecutive_straight_lane_to_prefer"
    chain = _chain(plan)
    assert chain[0] == ("G_C2", "G_C2:X08763026", "straight",
                        "G_V_C_1_2:F0", "G_V_C_2_3:F2")
    assert chain[1] == ("G_C3", "G_C3:X03760562", "left",
                        "G_V_C_2_3:F2", "G_H_3_B_C:B0")
    assert chain[2] == ("G_B3", "G_B3:C00041", "right",
                        "G_H_3_B_C:B0", "G_V_B_3_4:F2")
    assert chain[3] == ("G_B4", "G_B4:C00051", "left",
                        "G_V_B_3_4:F2", "G_H_4_A_B:B3")


def test_d3_positions_into_the_left_lane_only_after_c4(router):
    """D3: the middle lane at C2 and C3, the parking approach lane only at C4.

    S -> C2 -> G_V_C_2_3:F1 (middle of three)
      -> C3 -> G_V_C_3_4:F2 (one of the two central lanes of four)
      -> C4 -> G_V_C_4_5:F2 (the bay's approach lane, leftmost of three)
      -> PARK_G_V_C_4_5_L_04

    The search itself now returns this route: the C2 middle exit is a released
    connector and the whole corridor is the minimum-time one, so the preference
    has nothing left to improve and the plan is not a preference substitution.
    """

    plan = _plan(router, "EXIT_G_V_C_4_5")
    preference = plan.route["lane_preference"]
    assert preference["applied"] is False
    assert preference["reason"] == "baseline_already_uses_preferred_through_lanes"

    chain = _chain(plan)
    assert [item[:3] for item in chain] == [
        ("G_C2", chain[0][1], "straight"),
        ("G_C3", "G_C3:C00103", "straight"),
        ("G_C4", chain[2][1], "straight"),
    ]
    # The two new exits are generated connectors; C3 reuses the map's own pair.
    assert chain[0][1].startswith("G_C2:X")
    assert chain[2][1].startswith("G_C4:X")
    assert [item[3:] for item in chain] == [
        ("G_V_C_1_2:F0", "G_V_C_2_3:F1"),
        ("G_V_C_2_3:F1", "G_V_C_3_4:F2"),
        ("G_V_C_3_4:F2", "G_V_C_4_5:F2"),
    ]

    judged = preference["baseline"]["lanes"]
    assert [(item["lane_id"], item["lane_index"], item["lane_count"])
            for item in judged] == [("G_V_C_2_3:F1", 1, 3), ("G_V_C_3_4:F2", 2, 4)]
    assert all(item["preferred"] for item in judged)
    assert [item["normalised_lateral"] for item in judged] == [0.5, 0.666667]

    # One straight run, drifting left once: no reversal, no ordinary-road change.
    run = preference["baseline"]["straight_runs"][0]
    assert run["lane_ids"] == ["G_V_C_1_2:F0", "G_V_C_2_3:F1",
                               "G_V_C_3_4:F2", "G_V_C_4_5:F2"]
    assert run["normalised_lateral"] == [0.0, 0.5, 0.666667, 1.0]
    assert run["reversals"] == 0

    # Same destination semantics: the declared bay and its approach lane.
    assert plan.parking is not None
    assert plan.parking.destination_id == "PARK_G_V_C_4_5_L_04"
    assert plan.parking.approach_lane_id == "G_V_C_4_5:F2"
    assert chain[-1][4] == plan.parking.approach_lane_id


def test_d3_without_the_released_middle_exit_keeps_a_legal_route():
    """The fallback: no released exit selection means the map's own route stands.

    The base graph has no C2 middle exit, so D3 cannot make the three-lane
    positioning move.  It must still plan a legal, executable route to the same
    bay instead of failing, and the preference must not invent a connector.
    """

    graph, source, sha256 = junction_plan.load_graph()
    router = destination_routes.DestinationRouter(graph, graph_source=source,
                                                  graph_sha256=sha256)
    plan = router.plan(START_POSE, "EXIT_G_V_C_4_5", 1)
    chain = _chain(plan)
    assert chain[-1][3:] == ("G_V_C_3_4:F3", "G_V_C_4_5:F2")
    assert plan.parking is not None
    assert plan.parking.destination_id == "PARK_G_V_C_4_5_L_04"
    # No generated exit-selection connector may appear on the fallback route.
    assert all(not item[1].split(":")[1].startswith("X") for item in chain)
    preference = plan.route["lane_preference"]
    assert preference["applied"] is False
    assert preference["baseline"]["connector_ids"] == [item[1] for item in chain]


def test_a_slower_candidate_is_refused_by_the_tolerance(router, monkeypatch):
    monkeypatch.setattr(vrr, "LANE_PREFERENCE_ETA_TOLERANCE_S", 0.0)
    plan = _plan(router, "EXIT_G_H_4_D_E")
    preference = plan.route["lane_preference"]
    assert preference["applied"] is False
    assert preference["reason"] == "no_same_corridor_candidate_improves_the_through_lane"
    assert preference["baseline"]["connector_ids"][2] == "G_C4:C00126"
    # The middle-lane exits also give D11 alternative chains on this corridor;
    # the one that is only slower must still be refused by the tolerance.
    slower = [candidate for candidate in preference["candidates"]
              if candidate["reason"] == "slower_than_the_tolerance"]
    assert [(item["connector_ids"][2], item["eta_delta_s"]) for item in slower] == [
        ("G_C4:C00127", 0.43)]
    assert all(candidate["accepted"] is False for candidate in preference["candidates"])


# ---------------------------------------------------------------------------
# The preference never buys a lane with a new corridor, junction or detour
# ---------------------------------------------------------------------------


def test_the_preference_never_changes_the_corridor_of_any_demo_destination(
        selected_graph, router):
    graph, _source, _sha256 = selected_graph
    changed = []
    for record in destination_routes.main_exits():
        goal = record["goal_waypoint_id"]
        plain = vrr.create_vision_road_route(
            graph, START_POSE, goal, connector_filter=vrr.junction_exit_connector,
            lane_preference=False)
        preferred = vrr.create_vision_road_route(
            graph, START_POSE, goal, connector_filter=vrr.junction_exit_connector,
            lane_preference=True)
        # Same directed-road corridor and the same junction sequence.
        assert _lane_roads(graph, preferred) == _lane_roads(graph, plain)
        assert vrr.connector_chain_of_edges(preferred["edges"]).__len__() == \
            vrr.connector_chain_of_edges(plain["edges"]).__len__()
        assert [(item["junction_id"], item["maneuver"])
                for item in vrr.connector_chain_of_edges(preferred["edges"])] == \
            [(item["junction_id"], item["maneuver"])
             for item in vrr.connector_chain_of_edges(plain["edges"])]
        # No road lane change appears, and the route does not get longer than
        # the tolerance allows.
        assert not [edge for edge in preferred["edges"]
                    if str(edge.get("type", "")).startswith("change_")]
        assert (preferred["estimated_travel_time_s"] - plain["estimated_travel_time_s"]
                <= vrr.LANE_PREFERENCE_ETA_TOLERANCE_S + 1e-9)
        if [edge.get("connector_id") for edge in preferred["edges"]] != \
                [edge.get("connector_id") for edge in plain["edges"]]:
            changed.append(record["id"])
    # Exactly the two-lane positive case changes on this release.
    assert changed == ["EXIT_G_H_4_D_E"]


def test_the_legacy_caller_default_keeps_the_old_route(selected_graph):
    graph, _source, _sha256 = selected_graph
    goal = "G_H_4_D_E:F0:00016"
    route = vrr.create_vision_road_route(graph, START_POSE, goal)
    assert route["lane_preference"] == {
        "rule_version": vrr.LANE_PREFERENCE_RULE_VERSION,
        "enabled": False,
        "applied": False,
        "reason": "lane_preference_not_requested_by_the_caller",
    }
    ids = [vision["connector_id"] for vision in vrr.connector_chain_of_edges(route["edges"])]
    assert ids[:3] == ["G_C2:C00073", "G_C3:C00101", "G_C4:C00126"]

# ---------------------------------------------------------------------------
# A lateral shift out and back is not "preferring the middle lane"
# ---------------------------------------------------------------------------
#: Junction x positions of the straight-corridor fixture below.
CORRIDOR_J2_X = 120.0


def _corridor_road(road_id, start_junction, end_junction, lanes, points):
    return {
        "id": road_id, "name": road_id,
        "start_junction": start_junction, "end_junction": end_junction,
        "number_of_lanes": lanes, "number_of_forward_lanes": lanes,
        "width_m": 3.5 * lanes, "speed_mps": 13.9,
        "centerline": [(x, y, 0.0) for x, y in points],
    }


def _straight_corridor_graph():
    """Two junctions on one straight corridor, three three-lane roads.

    The generator emits exactly one straight exit per entry lane, so the extra
    straight connectors a released map carries are reproduced explicitly here:
    one from W_IN:F0 to MID:F1 and one from MID:F1 to E_OUT:F0. Two legal routes
    then share the corridor and the declared goal lane:

        baseline   W_IN:F0 -> MID:F0 -> E_OUT:F0
        candidate  W_IN:F0 -> MID:F1 -> E_OUT:F0
    """
    radius, edge = 60.0, 23.0
    roads = {
        "W_IN": _corridor_road("W_IN", "", "J1", 3, [(-radius, 0.0), (-edge, 0.0)]),
        "MID": _corridor_road("MID", "J1", "J2", 3,
                              [(edge, 0.0), (CORRIDOR_J2_X - edge, 0.0)]),
        "E_OUT": _corridor_road("E_OUT", "J2", "", 3,
                                [(CORRIDOR_J2_X + edge, 0.0),
                                 (CORRIDOR_J2_X + radius, 0.0)]),
        "N_J1": _corridor_road("N_J1", "J1", "", 2, [(0.0, edge), (0.0, radius)]),
        "N_J2": _corridor_road("N_J2", "J2", "", 2,
                               [(CORRIDOR_J2_X, edge), (CORRIDOR_J2_X, radius)]),
    }
    junctions = {
        "J1": {"id": "J1", "x": 0.0, "y": 0.0,
               "connected_road_ids": ["W_IN", "MID", "N_J1"]},
        "J2": {"id": "J2", "x": CORRIDOR_J2_X, "y": 0.0,
               "connected_road_ids": ["MID", "E_OUT", "N_J2"]},
    }
    return gw.generate(roads, junctions, step=2.0, traffic_side="left",
                       turn_step=0.5, experimental_connectors=[])


def _add_straight_connector(graph, junction_id, entry_lane_id, exit_lane_id,
                            connector_id):
    """Add one extra straight connector shaped like a released map connector.

    It keeps the entry lane's heading at the entry end and the exit lane's
    heading at the exit end, so the geometry implies a straight movement and the
    accepted connector policy admits it. The interior node sits slightly off the
    axis, so the extra lateral move also costs a little time and the baseline
    stays the search optimum.
    """
    entry = graph["lanes"][entry_lane_id]
    exit_lane = graph["lanes"][exit_lane_id]
    entry_node = graph["waypoints"][entry["waypoint_ids"][-1]]
    exit_node = graph["waypoints"][exit_lane["waypoint_ids"][0]]
    interior_id = connector_id + ":0001"
    graph["waypoints"][interior_id] = {
        "id": interior_id,
        "x": (entry_node["x"] + exit_node["x"]) / 2.0,
        "y": (entry_node["y"] + exit_node["y"]) / 2.0 + 0.6,
        "z": entry_node.get("z", 0.0),
        "heading_rad": entry_node["heading_rad"],
        "heading_deg": math.degrees(entry_node["heading_rad"]),
        "kind": "straight", "road_id": None, "lane_id": None, "lane_index": None,
        "direction": None, "junction_id": junction_id, "maneuver": "straight",
        "from_lane_id": entry_lane_id, "to_lane_id": exit_lane_id,
        "next": [], "previous": [],
        "speed_mps": entry_node.get("speed_mps", 8.0),
    }
    for start, end in ((entry_node["id"], interior_id), (interior_id, exit_node["id"])):
        graph["edges"].append({
            "from": start, "to": end, "type": "straight",
            "speed_mps": entry_node.get("speed_mps", 8.0),
            "junction_id": junction_id,
            "from_lane_id": entry_lane_id, "to_lane_id": exit_lane_id,
        })
    return connector_id


def _lane_sequence(graph, node_ids):
    lanes = []
    for node in node_ids:
        lane = graph["waypoints"][node].get("lane_id")
        if lane and (not lanes or lanes[-1] != lane):
            lanes.append(lane)
    return lanes


def _corridor_routes(graph):
    """Legal edge set, the search optimum and the preference decision."""
    from plan_waypoint_route import astar
    from route_cost_model import RouteCostModel

    free = {**graph, "edges": vrr.usable_edges(graph, (), None)}
    start_id = graph["lanes"]["W_IN:F0"]["waypoint_ids"][0]
    goal_id = graph["lanes"]["E_OUT:F0"]["waypoint_ids"][-1]
    model = RouteCostModel.from_graph(free, cache=False)
    ids, edges, seconds = astar(free, start_id, goal_id, cost_model=model)
    chosen_ids, chosen_edges, chosen_seconds, record = vrr.apply_lane_preference(
        free, ids, edges, seconds, cost_model=model, start_id=start_id, goal_id=goal_id)
    return free, (ids, edges, seconds), (chosen_ids, chosen_edges, chosen_seconds), record


def _connector_ids(edges):
    return [item["connector_id"] for item in vrr.connector_chain_of_edges(edges)]


@pytest.fixture()
def corridor():
    graph = _straight_corridor_graph()
    _add_straight_connector(graph, "J1", "W_IN:F0", "MID:F1", "J1:C99001")
    _add_straight_connector(graph, "J2", "MID:F1", "E_OUT:F0", "J2:C99002")
    return graph


def test_the_corridor_fixture_offers_the_baseline_and_one_middle_lane_candidate(corridor):
    _free, plain, _chosen, record = _corridor_routes(corridor)
    assert _lane_sequence(corridor, plain[0]) == ["W_IN:F0", "MID:F0", "E_OUT:F0"]
    assert "J1:C99001" not in _connector_ids(plain[1])
    assert [item["connector_ids"] for item in record["candidates"]] == [
        ["J1:C99001", "J2:C99002"]]


def test_a_shift_out_and_back_is_refused_even_though_it_prefers_a_middle_lane(corridor):
    """The candidate walks to the middle lane and back: that is a zig-zag.

    Both routes are legal, share the corridor and the declared goal lane, and the
    candidate stays inside the 1.0 s ETA tolerance. It must still be refused, and
    the record must say why: the extra lateral reversal of its straight run.
    """
    _free, plain, chosen, record = _corridor_routes(corridor)
    baseline_ids = _connector_ids(plain[1])

    assert _connector_ids(chosen[1]) == baseline_ids
    assert record["applied"] is False

    candidate = next(item for item in record["candidates"]
                     if "J1:C99001" in item["connector_ids"])
    # A genuine, reachable, in-tolerance candidate - not a rejected edge.
    assert candidate["accepted"] is False
    assert candidate["reason"] == "adds_a_lateral_zig_zag"
    assert candidate["connector_ids"] == ["J1:C99001", "J2:C99002"]
    assert candidate["estimated_travel_time_s"] > 0.0
    assert 0.0 <= candidate["eta_delta_s"] <= vrr.LANE_PREFERENCE_ETA_TOLERANCE_S
