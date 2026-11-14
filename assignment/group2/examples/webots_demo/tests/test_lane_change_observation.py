"""Target-lane geometry and Webots-only traffic-truth integration tests."""
from __future__ import annotations

import copy
import json
import math
import sys
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
TRUTH_CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "lane_change_truth"
TOOLS = ROOT / "examples" / "webots_demo" / "tools"
sys.path[:0] = [str(CONTROLLER), str(TRUTH_CONTROLLER), str(TOOLS)]

from lane_change_map import directed_permission_ranges, permission_record_key
from lane_change_observation import (
    ActorSnapshot,
    TargetLaneObservationBuilder,
    TruthActor,
    WebotsTruthSnapshotReader,
    parse_truth_snapshot,
)
from lane_change_truth import make_snapshot
from navigation_guidance import to_vehicle_frame

from group2_autonomy.planning.lane_change import LaneChangePlanner

GRAPH = json.loads((ROOT / "examples/webots_demo/waypoints/group2_city_demo_waypoints.json").read_text(encoding="utf-8"))
ACTOR_IDS = tuple(GRAPH["lane_change_map"]["actor_defs"])
NOW = 10.0


def _edge(direction="F", side="left", road_prefix="G_V_C_2_3"):
    return next(record for record in GRAPH["lane_boundaries"]
                if record["direction"] == direction and record["from_side"] == side
                and record["road_id"].startswith(road_prefix))


def _point_at(lane_id: str, station: float) -> tuple[float, float]:
    lane = GRAPH["lanes"][lane_id]
    nodes = [GRAPH["waypoints"][wid] for wid in lane["waypoint_ids"]]
    for a, b in pairwise(nodes):
        sa, sb = float(a["road_s_m"]), float(b["road_s_m"])
        if min(sa, sb) - 1e-7 <= station <= max(sa, sb) + 1e-7:
            t = (station - sa) / (sb - sa)
            return (float(a["x"]) + t * (float(b["x"]) - float(a["x"])),
                    float(a["y"]) + t * (float(b["y"]) - float(a["y"])))
    raise AssertionError(f"station {station} is not on {lane_id}")


def _request_for_edge(record, station, *, route_epoch=1):
    ranges = directed_permission_ranges(record, record["direction"])
    assert ranges is not None
    start_range, crossing_range = ranges
    candidates = [edge for edge in GRAPH["edges"]
                  if edge.get("from_lane_id") == record["from_lane_id"]
                  and edge.get("to_lane_id") == record["to_lane_id"]
                  and edge.get("type") == f"change_{record['from_side']}"
                  and edge.get("crossing_side") == record["from_side"]
                  and start_range[0] <= float(GRAPH["waypoints"][edge["from"]]["road_s_m"])
                  <= start_range[1]]
    edge = min(candidates, key=lambda item: abs(
        float(GRAPH["waypoints"][item["from"]]["road_s_m"]) - station
    ))
    route_edge_key = (f"{route_epoch}:0:{edge['from']}->{edge['to']}:{edge['type']}")
    return {
        "from_lane_id": record["from_lane_id"],
        "to_lane_id": record["to_lane_id"],
        "crossing_side": record["from_side"],
        "type": edge["type"],
        "distance_to_m": 0.0,
        "route_epoch": route_epoch,
        "edge_key": route_edge_key,
        "from_waypoint_id": edge["from"],
        "to_waypoint_id": edge["to"],
        "boundary_permission_key": permission_record_key(record),
        "permission_range_m": tuple(record["longitudinal_range_m"]),
        "crossing_range_m": crossing_range,
        "source_road_s_m": float(GRAPH["waypoints"][edge["from"]]["road_s_m"]),
        "direction": record["direction"],
    }


def _fixture(edge_record=None, *, direction="F", side="left", station=None):
    record = edge_record or _edge(direction, side)
    source_id, target_id = record["from_lane_id"], record["to_lane_id"]
    low, high = record["longitudinal_range_m"]
    station = (low + high) / 2 if station is None else station
    request = _request_for_edge(record, station)
    if low <= station <= high:
        station = request["source_road_s_m"]
    source = _point_at(source_id, station)
    target = _point_at(target_id, station)
    src_lane = GRAPH["lanes"][source_id]
    src_nodes = [GRAPH["waypoints"][wid] for wid in src_lane["waypoint_ids"]]
    heading_node = min(src_nodes, key=lambda node: abs(float(node["road_s_m"]) - station))
    state = SimpleNamespace(
        position=source,
        heading_rad=float(heading_node["heading_rad"]),
        speed_mps=5.0,
        timestamp=NOW,
    )
    actor_positions = {
        actor_id: TruthActor(actor_id, 100000.0 + i * 10.0, 100000.0, 0.0, 0.0, 0.0)
        for i, actor_id in enumerate(ACTOR_IDS)
    }
    snapshot = ActorSnapshot(
        source="webots_supervisor_world_truth", timestamp_s=NOW, sequence=8,
        actors=tuple(actor_positions.values()), actor_ids=ACTOR_IDS,
        expected_actor_ids=ACTOR_IDS, coverage_valid=True,
    )
    builder = TargetLaneObservationBuilder(GRAPH, map_valid=True, expected_actor_ids=ACTOR_IDS)
    return record, request, state, snapshot, builder, station, source, target


def _put_actor(snapshot: ActorSnapshot, actor_id: str, x: float, y: float,
               vx: float = 0.0, vy: float = 0.0) -> ActorSnapshot:
    actor = TruthActor(actor_id, x, y, 0.0, vx, vy)
    actors = tuple(actor if item.def_name == actor_id else item for item in snapshot.actors)
    return ActorSnapshot(snapshot.source, snapshot.timestamp_s, snapshot.sequence,
                         actors, snapshot.actor_ids, snapshot.expected_actor_ids,
                         snapshot.coverage_valid, snapshot.reason)


@pytest.mark.parametrize(("direction", "side"), [("F", "left"), ("F", "right"),
                                                  ("B", "left"), ("B", "right")])
def test_city_target_lane_offset_sign_and_current_pose_update(direction, side):
    record, request, state, snapshot, builder, _station, source, target = _fixture(
        direction=direction, side=side
    )
    initial = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot)
    expected_sign = 1.0 if side == "left" else -1.0
    assert initial.denial_reason is None
    assert initial.observation.lane_geometry_valid
    assert initial.observation.boundary_crossing_allowed
    assert initial.observation.lateral_offset_m == pytest.approx(expected_sign * 3.5, abs=0.25)
    assert initial.observation.from_lane_id == record["from_lane_id"]
    assert initial.observation.to_lane_id == record["to_lane_id"]
    assert initial.observation.change_side == side

    # The current pose, not a fixed 3.5 m manoeuvre-start constant, defines it.
    halfway = ((source[0] + target[0]) / 2.0, (source[1] + target[1]) / 2.0)
    moving_state = SimpleNamespace(**vars(state) | {"position": halfway})
    moving = builder.build(request, moving_state, now_s=NOW, actor_snapshot=snapshot,
                           active_change=True)
    assert moving.denial_reason is None
    assert moving.observation.lateral_offset_m == pytest.approx(expected_sign * 1.75, abs=0.25)


def test_world_to_vehicle_transform_matches_left_positive_convention():
    assert to_vehicle_frame(0.0, 5.0, 0.0, 0.0, math.pi / 2) == pytest.approx((5.0, 0.0))
    assert to_vehicle_frame(-5.0, 0.0, 0.0, 0.0, math.pi / 2) == pytest.approx((0.0, 5.0))
    _record, request, state, snapshot, builder, _station, _source, target = _fixture(
        direction="F", side="left"
    )
    built = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot)
    target_local = to_vehicle_frame(target[0], target[1], *state.position, state.heading_rad)
    assert target_local[1] > 0.0
    assert built.observation.lateral_offset_m == pytest.approx(target_local[1], abs=0.25)


def test_offset_approaches_zero_from_each_side_as_ego_moves():
    for side, direction_sign in (("left", 1.0), ("right", -1.0)):
        _, request, state, snapshot, builder, _, source, target = _fixture(side=side)
        for fraction in (0.0, 0.5, 0.9):
            position = (source[0] + fraction * (target[0] - source[0]),
                        source[1] + fraction * (target[1] - source[1]))
            pose = SimpleNamespace(**vars(state) | {"position": position})
            built = builder.build(request, pose, now_s=NOW, actor_snapshot=snapshot,
                                  active_change=True)
            assert built.denial_reason is None
            assert built.observation.lateral_offset_m == pytest.approx(
                direction_sign * 3.5 * (1.0 - fraction), abs=0.25
            )


def test_invalid_or_conflicting_lane_geometry_fails_closed():
    _record, request, state, snapshot, builder, _station, _, _ = _fixture(direction="F", side="left")

    for position, heading, timestamp, expected in (
        ((math.nan, 0.0), state.heading_rad, NOW, "vehicle_pose_invalid"),
        (state.position, state.heading_rad, NOW - 0.2, "vehicle_pose_stale"),
        ((state.position[0] + 1.8, state.position[1]), state.heading_rad, NOW,
         "vehicle_not_localized_in_source_lane"),
    ):
        pose = SimpleNamespace(position=position, heading_rad=heading, speed_mps=5.0,
                               timestamp=timestamp)
        result = builder.build(request, pose, now_s=NOW, actor_snapshot=snapshot)
        assert result.denial_reason == expected
        assert not result.observation.lane_geometry_valid

    conflicting_visual = SimpleNamespace(confidence=0.95,
                                          centreline=((5.0, 2.0), (10.0, 2.0), (15.0, 2.0)))
    result = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot,
                           lane_result=conflicting_visual)
    assert result.denial_reason == "visual_map_conflict"
    assert not result.observation.lane_geometry_valid

    wrong_request = dict(request, to_lane_id="G_V_C_2_3:B0")
    result = builder.build(wrong_request, state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason in {
        "route_edge_or_permission_identity_mismatch",
        "directed_boundary_permission_missing",
    }


def test_junction_range_and_curved_road_are_rejected():
    record = _edge("F", "left")
    low, _ = record["longitudinal_range_m"]
    _, request, state, snapshot, builder, _, _, _ = _fixture(record, station=3.0)
    result = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "outside_permitted_road_s_range"

    curved_graph = copy.deepcopy(GRAPH)
    source_id, target_id = record["from_lane_id"], record["to_lane_id"]
    mid = (low + record["longitudinal_range_m"][1]) / 2.0
    for lane_id in (source_id, target_id):
        ids = curved_graph["lanes"][lane_id]["waypoint_ids"]
        points = []
        for waypoint_id in ids:
            node = curved_graph["waypoints"][waypoint_id]
            node["x"] += 0.02 * (float(node["road_s_m"]) - mid) ** 2
            points.append((float(node["x"]), float(node["y"])))
        for i, waypoint_id in enumerate(ids):
            a, b = points[max(0, i - 1)], points[min(len(points) - 1, i + 1)]
            curved_graph["waypoints"][waypoint_id]["heading_rad"] = math.atan2(b[1] - a[1], b[0] - a[0])
    curved_builder = TargetLaneObservationBuilder(curved_graph, map_valid=True,
                                                  expected_actor_ids=ACTOR_IDS)
    _, curved_request, curved_pose, curved_snapshot, _, curved_station, _, _ = _fixture(
        record, station=mid
    )
    source_nodes = [curved_graph["waypoints"][wid]
                    for wid in curved_graph["lanes"][source_id]["waypoint_ids"]]
    curved_pose.heading_rad = min(
        source_nodes, key=lambda node: abs(float(node["road_s_m"]) - curved_station)
    )["heading_rad"]
    result = curved_builder.build(curved_request, curved_pose, now_s=NOW,
                                  actor_snapshot=curved_snapshot)
    assert result.denial_reason == "lane_change_planner_requires_local_straight"


def test_b_direction_start_without_full_trajectory_space_is_rejected_before_execution():
    record, request, state, snapshot, builder, _, _, _ = _fixture(
        direction="B", side="left", station=50.5
    )
    candidate = next(edge for edge in GRAPH["edges"]
                     if edge.get("from_lane_id") == record["from_lane_id"]
                     and edge.get("to_lane_id") == record["to_lane_id"]
                     and edge.get("type") == "change_left"
                     and abs(float(GRAPH["waypoints"][edge["from"]]["road_s_m"])
                             - 50.5143) < 0.05)
    impossible = dict(
        request,
        from_waypoint_id=candidate["from"],
        to_waypoint_id=candidate["to"],
        edge_key=f"1:0:{candidate['from']}->{candidate['to']}:change_left",
        source_road_s_m=float(GRAPH["waypoints"][candidate["from"]]["road_s_m"]),
    )
    result = builder.build(impossible, state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "route_edge_start_interval_invalid"
    assert not result.observation.lane_geometry_valid


@pytest.mark.parametrize(("direction", "side"), [
    ("F", "left"), ("F", "right"), ("B", "left"), ("B", "right"),
])
def test_frozen_25m_change_remains_permitted_inside_reserved_crossing_zone(direction, side):
    """The map's 25 m reserve is downstream of the source-start interval."""
    record = _edge(direction, side)
    low, high = map(float, record["longitudinal_range_m"])
    if direction == "F":
        start_station = high - 1.0
        progress_sign = 1.0
    else:
        start_station = low + 26.0
        progress_sign = -1.0
    record, request, _state, snapshot, builder, start_station, _, _ = _fixture(
        record, station=start_station
    )
    request_station = float(request["source_road_s_m"])
    trajectory_progress = 25.0
    next_station = request_station + progress_sign * trajectory_progress
    source = _point_at(record["from_lane_id"], next_station)
    target = _point_at(record["to_lane_id"], next_station)
    t = trajectory_progress / 25.0
    blend = 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5
    position = (source[0] + (target[0] - source[0]) * blend,
                source[1] + (target[1] - source[1]) * blend)
    source_lane = GRAPH["lanes"][record["from_lane_id"]]
    source_nodes = [GRAPH["waypoints"][waypoint_id]
                    for waypoint_id in source_lane["waypoint_ids"]]
    nearest = min(source_nodes,
                  key=lambda node: abs(float(node["road_s_m"]) - next_station))
    progressed_state = SimpleNamespace(
        position=position, heading_rad=float(nearest["heading_rad"]),
        speed_mps=5.0, timestamp=NOW + 1.0,
    )
    fresh_snapshot = replace(snapshot, timestamp_s=NOW + 1.0, sequence=9)
    result = builder.build(request, progressed_state, now_s=NOW + 1.0,
                           actor_snapshot=fresh_snapshot, active_change=True)

    assert request["permission_range_m"] == tuple(record["longitudinal_range_m"])
    assert result.denial_reason is None
    assert result.observation.observed_source_road_s_m == pytest.approx(next_station, abs=0.25)


def test_same_lane_pair_at_a_different_map_edge_cannot_reuse_position_evidence():
    record, request, state, snapshot, builder, _, _, _ = _fixture(
        direction="F", side="left"
    )
    candidates = [
        edge for edge in GRAPH["edges"]
        if edge.get("type") == "change_left"
        and edge.get("from_lane_id") == record["from_lane_id"]
        and edge.get("to_lane_id") == record["to_lane_id"]
        and edge.get("crossing_side") == "left"
        and record["longitudinal_range_m"][0] + 7.0
        <= float(GRAPH["waypoints"][edge["from"]]["road_s_m"])
        <= record["longitudinal_range_m"][1]
    ]
    other = next(edge for edge in candidates
                 if abs(float(GRAPH["waypoints"][edge["from"]]["road_s_m"])
                        - request["source_road_s_m"]) > 10.0)
    other_s = float(GRAPH["waypoints"][other["from"]]["road_s_m"])
    wrong_location = dict(
        request,
        edge_key=f"{request['route_epoch']}:different:{other['from']}->{other['to']}",
        from_waypoint_id=other["from"],
        to_waypoint_id=other["to"],
        source_road_s_m=other_s,
    )
    result = builder.build(wrong_location, state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "outside_permitted_road_s_range"

    reversed_request = dict(request, from_lane_id=request["to_lane_id"],
                            to_lane_id=request["from_lane_id"],
                            crossing_side="right", type="change_right")
    result = builder.build(reversed_request, state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "route_edge_or_permission_identity_mismatch"


def test_target_lane_front_rear_both_clearance_and_lane_assignment():
    record, request, state, snapshot, builder, station, _source, _target = _fixture(
        direction="F", side="left"
    )
    direction = record["direction"]
    ahead_station = station + 25.0 if direction == "F" else station - 25.0
    behind_station = station - 30.0 if direction == "F" else station + 30.0
    front_xy = _point_at(record["to_lane_id"], ahead_station)
    rear_xy = _point_at(record["to_lane_id"], behind_station)
    front_id, rear_id, adjacent_id = ACTOR_IDS[:3]

    front_only = _put_actor(snapshot, front_id, *front_xy)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=front_only)
    assert built.observation.nearest_front_gap_m == pytest.approx(25.0, abs=0.5)
    assert built.observation.front_coverage_valid and not built.observation.front_clear
    assert built.observation.rear_coverage_valid and built.observation.rear_clear

    rear_only = _put_actor(snapshot, rear_id, *rear_xy)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=rear_only)
    assert built.observation.nearest_rear_gap_m == pytest.approx(30.0, abs=0.5)
    assert built.observation.rear_coverage_valid and not built.observation.rear_clear
    assert built.observation.front_coverage_valid and built.observation.front_clear

    both = _put_actor(_put_actor(snapshot, front_id, *front_xy), rear_id, *rear_xy)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=both)
    assert built.observation.nearest_front_gap_m == pytest.approx(25.0, abs=0.5)
    assert built.observation.nearest_rear_gap_m == pytest.approx(30.0, abs=0.5)

    third_lane = GRAPH["lanes"][record["to_lane_id"]].get("adjacent_left_lane")
    if third_lane is not None:
        adjacent_xy = _point_at(third_lane, ahead_station)
        other_lane = _put_actor(snapshot, adjacent_id, *adjacent_xy)
        built = builder.build(request, state, now_s=NOW, actor_snapshot=other_lane)
        assert built.observation.front_clear
        assert built.observation.nearest_front_gap_m is None


def test_rear_vehicle_blocking_ttc_and_missing_stale_truth_reject():
    record, request, state, snapshot, builder, station, _, _ = _fixture(direction="B", side="right")
    rear_station = station + 10.0  # road_s decreases in travel direction B
    rear_xy = _point_at(record["to_lane_id"], rear_station)
    tangent_heading = state.heading_rad
    rear_speed = 10.0
    rearspeed = (rear_speed * math.cos(tangent_heading), rear_speed * math.sin(tangent_heading))
    blocked = _put_actor(snapshot, ACTOR_IDS[0], *rear_xy, *rearspeed)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=blocked)
    assert built.observation.nearest_rear_gap_m == pytest.approx(10.0, abs=0.5)
    assert built.observation.rear_closing_speed_mps == pytest.approx(5.0, abs=0.2)
    assert not LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)

    stale = ActorSnapshot(snapshot.source, NOW - 1.0, snapshot.sequence, snapshot.actors,
                          snapshot.actor_ids, snapshot.expected_actor_ids, True)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=stale)
    assert built.denial_reason == "truth_snapshot_stale"
    assert not built.observation.front_coverage_valid
    assert not LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)

    incomplete = ActorSnapshot(snapshot.source, NOW, snapshot.sequence, snapshot.actors[:-1],
                               snapshot.actor_ids[:-1], snapshot.expected_actor_ids, False,
                               "truth_coverage_incomplete")
    built = builder.build(request, state, now_s=NOW, actor_snapshot=incomplete)
    assert built.denial_reason == "truth_coverage_incomplete"
    assert not built.observation.rear_coverage_valid

    inconsistent = ActorSnapshot(snapshot.source, NOW, snapshot.sequence, snapshot.actors[:-1],
                                 snapshot.actor_ids, snapshot.expected_actor_ids, True)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=inconsistent)
    assert built.denial_reason == "truth_actor_payload_mismatch"


@pytest.mark.parametrize(("direction", "side"), [
    ("F", "left"), ("F", "right"), ("B", "left"), ("B", "right"),
])
def test_f_b_left_right_signed_gaps_velocity_projection_nearest_and_adjacent_lane(
        direction, side):
    record, request, state, snapshot, builder, station, _, _ = _fixture(
        direction=direction, side=side
    )
    travel_station_sign = 1.0 if direction == "F" else -1.0
    front_station = station + travel_station_sign * 25.0
    rear_station = station - travel_station_sign * 30.0
    extra_front_station = station + travel_station_sign * 38.0
    front_xy = _point_at(record["to_lane_id"], front_station)
    rear_xy = _point_at(record["to_lane_id"], rear_station)
    extra_front_xy = _point_at(record["to_lane_id"], extra_front_station)
    tangent = (math.cos(state.heading_rad), math.sin(state.heading_rad))
    actors = snapshot
    actors = _put_actor(actors, ACTOR_IDS[0], *front_xy, tangent[0] * 4.0, tangent[1] * 4.0)
    actors = _put_actor(actors, ACTOR_IDS[1], *rear_xy, tangent[0] * 6.0, tangent[1] * 6.0)
    actors = _put_actor(actors, ACTOR_IDS[2], *extra_front_xy, tangent[0] * 5.0, tangent[1] * 5.0)
    # A vehicle in the adjacent source lane at the same station is not a
    # target-lane obstacle, even for B lanes where road_s decreases in travel.
    adjacent_xy = _point_at(record["from_lane_id"], front_station)
    actors = _put_actor(actors, ACTOR_IDS[3], *adjacent_xy)

    built = builder.build(request, state, now_s=NOW, actor_snapshot=actors)
    assert built.denial_reason is None
    assert built.observation.from_lane_id == record["from_lane_id"]
    assert built.observation.to_lane_id == record["to_lane_id"]
    assert built.observation.nearest_front_gap_m == pytest.approx(25.0, abs=0.5)
    assert built.observation.front_closing_speed_mps == pytest.approx(1.0, abs=0.2)
    assert built.observation.nearest_rear_gap_m == pytest.approx(30.0, abs=0.5)
    assert built.observation.rear_closing_speed_mps == pytest.approx(1.0, abs=0.2)
    assert LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)


@pytest.mark.parametrize(("direction", "side", "traffic_side"), [
    ("F", "left", "front"), ("F", "right", "rear"),
    ("B", "left", "rear"), ("B", "right", "front"),
])
def test_gap_over_15m_with_2s_ttc_independently_denies_front_and_rear(
        direction, side, traffic_side):
    record, request, state, snapshot, builder, station, _, _ = _fixture(
        direction=direction, side=side
    )
    travel_station_sign = 1.0 if direction == "F" else -1.0
    is_front = traffic_side == "front"
    traffic_gap_m = 20.0
    traffic_station = station + travel_station_sign * traffic_gap_m * (1 if is_front else -1)
    traffic_xy = _point_at(record["to_lane_id"], traffic_station)
    ego_speed = 15.0 if is_front else 5.0
    actor_speed = 5.0 if is_front else 15.0
    state.speed_mps = ego_speed
    tangent = (math.cos(state.heading_rad), math.sin(state.heading_rad))
    actor_id = ACTOR_IDS[0]
    traffic = _put_actor(snapshot, actor_id, *traffic_xy,
                         tangent[0] * actor_speed, tangent[1] * actor_speed)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=traffic)

    assert built.denial_reason is None
    if is_front:
        assert built.observation.nearest_front_gap_m == pytest.approx(traffic_gap_m, abs=0.5)
        assert built.observation.front_closing_speed_mps == pytest.approx(10.0, abs=0.2)
        assert not LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)
        assert LaneChangePlanner().denial_reason(
            built.observation, current_time_s=NOW
        ) == "front_ttc_below_3s"
    else:
        assert built.observation.nearest_rear_gap_m == pytest.approx(traffic_gap_m, abs=0.5)
        assert built.observation.rear_closing_speed_mps == pytest.approx(10.0, abs=0.2)
        assert not LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)
        assert LaneChangePlanner().denial_reason(
            built.observation, current_time_s=NOW
        ) == "rear_ttc_below_3s"


@pytest.mark.parametrize("traffic_side", ["front", "rear"])
def test_clearance_exactly_15m_passes_gap_floor_and_14m_rejects(traffic_side):
    for gap_m, expected_reason in ((15.5, None), (14.0, f"{traffic_side}_gap_below_minimum")):
        record, request, state, snapshot, builder, station, _, _ = _fixture(
            direction="F", side="left"
        )
        is_front = traffic_side == "front"
        traffic_station = station + (gap_m if is_front else -gap_m)
        traffic_xy = _point_at(record["to_lane_id"], traffic_station)
        tangent = (math.cos(state.heading_rad), math.sin(state.heading_rad))
        traffic = _put_actor(snapshot, ACTOR_IDS[0], *traffic_xy, *[5.0 * v for v in tangent])
        built = builder.build(request, state, now_s=NOW, actor_snapshot=traffic)
        assert built.denial_reason is None
        assert LaneChangePlanner().denial_reason(
            built.observation, current_time_s=NOW
        ) == expected_reason


def test_target_lane_assignment_ambiguity_and_same_station_actor_fail_closed():
    record, request, state, snapshot, builder, station, _, _ = _fixture(
        direction="F", side="left"
    )
    target = _point_at(record["to_lane_id"], station + 20.0)
    lane = GRAPH["lanes"][record["to_lane_id"]]
    nodes = [GRAPH["waypoints"][wid] for wid in lane["waypoint_ids"]]
    nearest = min(nodes, key=lambda n: abs(float(n["road_s_m"]) - station - 20.0))
    heading = float(nearest["heading_rad"])
    ambiguous_xy = (target[0] - math.sin(heading) * 2.0,
                    target[1] + math.cos(heading) * 2.0)
    ambiguous = _put_actor(snapshot, ACTOR_IDS[0], *ambiguous_xy)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=ambiguous)
    assert built.denial_reason == "target_lane_actor_assignment_ambiguous"
    assert not LaneChangePlanner().is_safe(built.observation, current_time_s=NOW)

    same_station = _put_actor(snapshot, ACTOR_IDS[0], *_point_at(record["to_lane_id"], station))
    built = builder.build(request, state, now_s=NOW, actor_snapshot=same_station)
    assert built.observation.nearest_front_gap_m == pytest.approx(0.0, abs=0.2)
    assert LaneChangePlanner().denial_reason(
        built.observation, current_time_s=NOW
    ) == "front_gap_below_minimum"


def test_full_truth_coverage_has_no_lidar_range_or_occlusion_gap():
    record = _edge("F", "left", "G_V_B_4_5")
    record, request, state, snapshot, builder, station, _, _ = _fixture(record, station=21.0)
    far_station = station + 85.0  # beyond the front Sick LMS291's 80 m maximum range
    far_xy = _point_at(record["to_lane_id"], far_station)
    far_truth = _put_actor(snapshot, ACTOR_IDS[0], *far_xy)
    # Another parked vehicle exactly overlaps it in the ego view. Supervisor
    # truth still returns both world nodes; no optical visibility is inferred.
    far_truth = _put_actor(far_truth, ACTOR_IDS[1], *far_xy)
    result = builder.build(request, state, now_s=NOW, actor_snapshot=far_truth)
    assert result.observation.front_coverage_valid
    assert result.observation.nearest_front_gap_m == pytest.approx(85.0, abs=1.0)


def test_truth_packet_schema_freshness_registry_and_receiver_fail_closed():
    actors = [{"def": actor_id, "x_m": 1.0e4 + i, "y_m": 1.0e4,
               "yaw_rad": 0.0, "vx_mps": 0.0, "vy_mps": 0.0}
              for i, actor_id in enumerate(ACTOR_IDS)]
    packet = {
        "schema_version": 2, "source": "webots_supervisor_world_truth",
        "session_id": "session-a",
        "sequence": 1, "timestamp_s": NOW, "coverage_valid": True,
        "actor_ids": list(ACTOR_IDS), "expected_actor_ids": list(ACTOR_IDS),
        "scene_actor_ids": list(ACTOR_IDS), "missing_actor_ids": [],
        "unregistered_actor_ids": [], "inventory_error": None,
        "actors": actors,
    }
    valid = parse_truth_snapshot(json.dumps(packet), expected_actor_ids=ACTOR_IDS, now_s=NOW)
    assert valid.coverage_valid
    assert valid.timestamp_s == NOW
    assert not parse_truth_snapshot(json.dumps(packet), expected_actor_ids=ACTOR_IDS,
                                    now_s=NOW + 1.0).coverage_valid
    packet["actor_ids"] = list(ACTOR_IDS[:-1])
    assert not parse_truth_snapshot(packet, expected_actor_ids=ACTOR_IDS, now_s=NOW).coverage_valid
    packet["actor_ids"] = list(ACTOR_IDS)
    assert parse_truth_snapshot(
        dict(packet, inventory_error="scene_vehicle_inventory_unavailable"),
        expected_actor_ids=ACTOR_IDS, now_s=NOW,
    ).reason == "truth_actor_registry_mismatch"
    incomplete_schema = dict(packet)
    incomplete_schema.pop("missing_actor_ids")
    assert parse_truth_snapshot(
        incomplete_schema, expected_actor_ids=ACTOR_IDS, now_s=NOW,
    ).reason == "truth_actor_arrays_missing"
    assert parse_truth_snapshot(
        '{"schema_version":2,"schema_version":2}',
        expected_actor_ids=ACTOR_IDS, now_s=NOW,
    ).reason == "truth_packet_not_json"
    deeply_nested = "[" * 1200 + "0" + "]" * 1200
    # Python 3.11 raises RecursionError while decoding (not_json); 3.12+ decodes
    # the list and the schema check rejects it. Both are fail-closed.
    assert parse_truth_snapshot(
        deeply_nested, expected_actor_ids=ACTOR_IDS, now_s=NOW,
    ).reason in {"truth_schema_invalid", "truth_packet_not_json"}

    class Receiver:
        def __init__(self, message):
            self.messages = [message]
        def enable(self, _step):
            pass
        def getQueueLength(self):
            return len(self.messages)
        def getString(self):
            return self.messages[0]
        def nextPacket(self):
            self.messages.pop(0)

    class Driver:
        def __init__(self, receiver):
            self.receiver = receiver
        def getDevice(self, _name):
            return self.receiver
        def getBasicTimeStep(self):
            return 10

    stale_packet = dict(packet, timestamp_s=NOW - 1.0)
    stale_reader = WebotsTruthSnapshotReader(Driver(Receiver(json.dumps(stale_packet))), ACTOR_IDS)
    assert not stale_reader.read(NOW).coverage_valid
    assert not WebotsTruthSnapshotReader(Driver(None), ACTOR_IDS).read(NOW).coverage_valid


def test_supervisor_publisher_reads_real_pose_velocity_and_labels_truth_source():
    class Field:
        def __init__(self, value):
            self.value = value
        def getSFString(self):
            return self.value
        def getSFVec3f(self):
            return self.value
        def getSFRotation(self):
            return self.value

    class Node:
        def __init__(self, def_name="GRID_PARKED_001", type_name="ToyotaPriusSimple"):
            self.def_name = def_name
            self.type_name = type_name

        def getDef(self):
            return self.def_name

        def getTypeName(self):
            return self.type_name

        def getBaseTypeName(self):
            return "Vehicle"

        def getProto(self):
            return None

        def getField(self, name):
            values = {
                "translation": (3.0, 4.0, 0.0),
                "rotation": (0.0, 0.0, 1.0, math.pi / 2),
            }
            return Field(values.get(name, ""))
        def getVelocity(self):
            return (1.0, -2.0, 0.0, 0.0, 0.0, 0.0)

    class Supervisor:
        def __init__(self, nodes):
            self.nodes = nodes

        def getFromDef(self, _name):
            return next((node for node in self.nodes if node.def_name == _name), None)

        def getRoot(self):
            class Children:
                def __init__(self, nodes):
                    self.nodes = nodes
                def getCount(self):
                    return len(self.nodes)
                def getMFNode(self, index):
                    return self.nodes[index]
            class Root:
                def __init__(self, nodes):
                    self.nodes = nodes
                def getField(self, _name):
                    return Children(self.nodes)
            return Root(self.nodes)
        def getTime(self):
            return NOW

    supervisor = Supervisor([Node()])
    snapshot = make_snapshot(supervisor, ["GRID_PARKED_001"], 9)
    assert snapshot["source"] == "webots_supervisor_world_truth"
    assert snapshot["coverage_valid"]
    assert snapshot["timestamp_s"] == NOW
    assert snapshot["actors"][0] == {
        "def": "GRID_PARKED_001", "x_m": 3.0, "y_m": 4.0,
        "yaw_rad": pytest.approx(math.pi / 2), "vx_mps": 1.0, "vy_mps": -2.0,
    }
    missing = make_snapshot(Supervisor([Node()]), ["MISSING"], 10)
    assert not missing["coverage_valid"]


def test_scene_inventory_detects_unregistered_supported_vehicle_and_bad_registry():
    class VehicleNode:
        def __init__(self, name):
            self.name = name
        def getDef(self):
            return self.name
        def getTypeName(self):
            return "ToyotaPriusSimple"
        def getBaseTypeName(self):
            return "Vehicle"
        def getProto(self):
            return None
        def getField(self, _name):
            raise RuntimeError("not needed for unregistered node")

    class Children:
        def __init__(self, nodes):
            self.nodes = nodes
        def getCount(self):
            return len(self.nodes)
        def getMFNode(self, index):
            return self.nodes[index]

    class Supervisor:
        def __init__(self, nodes):
            self.nodes = nodes
        def getRoot(self):
            return SimpleNamespace(getField=lambda _name: Children(self.nodes))
        def getFromDef(self, _name):
            return None
        def getTime(self):
            return NOW

    snapshot = make_snapshot(
        Supervisor([VehicleNode("GRID_PARKED_001"), VehicleNode("UNREGISTERED_REAR")]),
        ["GRID_PARKED_001"], 10,
    )
    assert not snapshot["coverage_valid"]
    assert snapshot["unregistered_actor_ids"] == ["UNREGISTERED_REAR"]
    assert not make_snapshot(Supervisor([]), [], 11)["coverage_valid"]
    assert not make_snapshot(Supervisor([]), ["X", "X"], 12)["coverage_valid"]


def test_receiver_enforces_monotone_packets_batch_fail_closed_and_ttl_recovery():
    base = {
        "schema_version": 2, "source": "webots_supervisor_world_truth",
        "session_id": "session-a", "timestamp_s": NOW, "coverage_valid": True,
        "actor_ids": list(ACTOR_IDS), "expected_actor_ids": list(ACTOR_IDS),
        "scene_actor_ids": list(ACTOR_IDS), "missing_actor_ids": [],
        "unregistered_actor_ids": [], "inventory_error": None,
        "actors": [{"def": actor_id, "x_m": 10000.0 + index, "y_m": 10000.0,
                     "yaw_rad": 0.0, "vx_mps": 0.0, "vy_mps": 0.0}
                    for index, actor_id in enumerate(ACTOR_IDS)],
    }

    def packet(sequence, timestamp, **overrides):
        return json.dumps(dict(base, sequence=sequence, timestamp_s=timestamp, **overrides))

    class Receiver:
        def __init__(self):
            self.messages = []
        def enable(self, _step):
            pass
        def getQueueLength(self):
            return len(self.messages)
        def getString(self):
            return self.messages[0]
        def nextPacket(self):
            self.messages.pop(0)

    receiver = Receiver()
    reader = WebotsTruthSnapshotReader(
        SimpleNamespace(getDevice=lambda _name: receiver, getBasicTimeStep=lambda: 10), ACTOR_IDS
    )
    not_received = reader.read(NOW)
    assert not_received.reason == "truth_packet_not_received"
    assert not_received.source is None
    assert not_received.timestamp_s is None
    assert not_received.sequence is None
    receiver.messages.append(packet(1, NOW))
    first = reader.read(NOW)
    assert first.coverage_valid and first.sequence == 1 and first.timestamp_s == NOW
    assert reader.read(NOW + 0.10).coverage_valid  # cached packet retains original source time
    assert reader.read(NOW + 0.151).reason == "truth_snapshot_stale_or_future"

    receiver.messages.append(packet(1, NOW))
    duplicate = reader.read(NOW + 0.01)
    assert duplicate.reason == "truth_sequence_duplicate"
    assert duplicate.sequence == 1 and duplicate.timestamp_s == NOW
    assert reader.read(NOW + 0.02).reason == "truth_sequence_duplicate"  # bad evidence is latched
    receiver.messages.append(packet(2, NOW + 0.03))
    assert reader.read(NOW + 0.03).coverage_valid  # a newer packet clears the latch

    conflicting = dict(base, sequence=2, timestamp_s=NOW + 0.03)
    conflicting["actors"] = list(conflicting["actors"])
    conflicting["actors"][0] = dict(conflicting["actors"][0], x_m=99999.0)
    receiver.messages.append(json.dumps(conflicting))
    assert reader.read(NOW + 0.04).reason == "truth_sequence_conflict"
    receiver.messages.append(packet(3, NOW + 0.05))
    assert reader.read(NOW + 0.05).coverage_valid

    bad_coverage = dict(base, sequence=5, timestamp_s=NOW + 0.07,
                        coverage_valid=False, unregistered_actor_ids=["EXTRA_CAR"])
    receiver.messages.extend([packet(4, NOW + 0.06), json.dumps(bad_coverage)])
    assert reader.read(NOW + 0.07).reason == "truth_actor_registry_mismatch"
    assert reader.read(NOW + 0.08).reason == "truth_actor_registry_mismatch"
    receiver.messages.append(packet(6, NOW + 0.09))
    assert reader.read(NOW + 0.09).coverage_valid

    receiver.messages.extend([packet(8, NOW + 0.11), packet(7, NOW + 0.10)])
    out_of_order = reader.read(NOW + 0.11)
    assert out_of_order.reason == "truth_sequence_out_of_order"
    assert out_of_order.sequence == 7 and out_of_order.timestamp_s == NOW + 0.10
    assert reader.read(NOW + 0.12).reason == "truth_sequence_out_of_order"
    receiver.messages.append(packet(9, NOW + 0.13))
    assert reader.read(NOW + 0.13).coverage_valid


def test_receiver_requires_new_publisher_session_handshake_after_reset():
    base = {
        "schema_version": 2, "source": "webots_supervisor_world_truth",
        "session_id": "first", "sequence": 1, "timestamp_s": NOW,
        "coverage_valid": True, "actor_ids": list(ACTOR_IDS),
        "expected_actor_ids": list(ACTOR_IDS), "scene_actor_ids": list(ACTOR_IDS),
        "missing_actor_ids": [], "unregistered_actor_ids": [], "inventory_error": None,
        "actors": [{"def": actor_id, "x_m": 1.0, "y_m": 1.0, "yaw_rad": 0.0,
                    "vx_mps": 0.0, "vy_mps": 0.0} for actor_id in ACTOR_IDS],
    }

    class Receiver:
        def __init__(self): self.messages = []
        def enable(self, _step): pass
        def getQueueLength(self): return len(self.messages)
        def getString(self): return self.messages[0]
        def nextPacket(self): self.messages.pop(0)

    receiver = Receiver()
    reader = WebotsTruthSnapshotReader(
        SimpleNamespace(getDevice=lambda _name: receiver, getBasicTimeStep=lambda: 10), ACTOR_IDS
    )
    receiver.messages.append(json.dumps(base))
    assert reader.read(NOW).coverage_valid
    reset = dict(base, session_id="second", sequence=0, timestamp_s=NOW + 0.01)
    receiver.messages.append(json.dumps(reset))
    assert reader.read(NOW + 0.01).reason == "truth_session_changed_rehandshake"
    reset["sequence"] = 1
    reset["timestamp_s"] = NOW + 0.02
    receiver.messages.append(json.dumps(reset))
    assert reader.read(NOW + 0.02).coverage_valid


def _active_pose_on_frozen_path(direction, side, progress_m, heading_bias_rad=0.0):
    """Ego exactly on the frozen quintic path, heading = path tangent + bias."""
    record, request, _state, snapshot, builder, _, _, _ = _fixture(direction=direction, side=side)
    start = float(request["source_road_s_m"])
    sign = 1.0 if direction == "F" else -1.0
    station = start + sign * progress_m
    source = _point_at(record["from_lane_id"], station)
    target = _point_at(record["to_lane_id"], station)
    u = progress_m / 25.0
    blend = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    position = (source[0] + (target[0] - source[0]) * blend,
                source[1] + (target[1] - source[1]) * blend)
    lane_nodes = [GRAPH["waypoints"][wid]
                  for wid in GRAPH["lanes"][record["from_lane_id"]]["waypoint_ids"]]
    tangent = float(min(lane_nodes, key=lambda n: abs(float(n["road_s_m"]) - station))["heading_rad"])
    slope = 3.5 / 25.0 * (30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4)
    path_heading = tangent + (1.0 if side == "left" else -1.0) * math.atan(slope)
    pose = SimpleNamespace(position=position, heading_rad=path_heading + heading_bias_rad,
                           speed_mps=4.0, timestamp=NOW + 1.0)
    active_request = dict(request, execution_start_source_road_s_m=start)
    fresh = replace(snapshot, timestamp_s=NOW + 1.0, sequence=9)
    return record, active_request, request, pose, fresh, builder, tangent, path_heading


@pytest.mark.parametrize(("direction", "side"), [("F", "left"), ("F", "right"),
                                                  ("B", "left"), ("B", "right")])
@pytest.mark.parametrize("progress_m", [10.17, 12.5, 15.0])
def test_active_change_heading_is_checked_against_frozen_trajectory(direction, side, progress_m):
    """Regression for city-lane-completion-long-20261022-a at 13.20 s.

    The quintic plan requires ~13.7-14.7 deg of yaw mid-manoeuvre. Accurate
    tracking must stay accepted; the same yaw toward the wrong side, a large
    over-yaw and a reversed vehicle must still fail closed.
    """
    _, active_request, _, pose, fresh, builder, tangent, path_heading = \
        _active_pose_on_frozen_path(direction, side, progress_m)
    assert abs(math.degrees(path_heading - tangent)) > 12.0  # old lane-tangent gate tripped here
    good = builder.build(active_request, pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                         active_change=True)
    assert good.denial_reason is None
    assert good.observation.observation_timestamp_s == pytest.approx(NOW + 1.0)
    assert abs(good.diagnostics["ego_heading_error_rad"]) < math.radians(0.5)

    mirrored = SimpleNamespace(**vars(pose) | {"heading_rad": tangent - (path_heading - tangent)})
    for bad_pose in (
        mirrored,
        SimpleNamespace(**vars(pose) | {"heading_rad": path_heading + math.copysign(
            math.radians(13.0), path_heading - tangent)}),
        SimpleNamespace(**vars(pose) | {"heading_rad": tangent + math.pi}),
    ):
        bad = builder.build(active_request, bad_pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                            active_change=True)
        assert bad.denial_reason == "vehicle_or_lane_direction_incompatible"
        assert bad.observation.observation_timestamp_s is None


# Real numbers from docs/issue22-evidence/runs/city-lane-completion-long-20261022-a,
# ego_trace.jsonl at simulation_time_s = 13.20: the first cycle the pre-fix gate
# rejected with vehicle_or_lane_direction_incompatible. The pose is the recorded
# one; every other field is copied from that row or from navigation/current_route.json.
LONG_RUN_1320_POSE_M = (-152.79774057774803, -74.27567241337815)
LONG_RUN_1320_HEADING_RAD = 1.780717818
LONG_RUN_1320_EXECUTION_START_M = 42.549471061478165
LONG_RUN_1320_EDGE_KEY = "1:5:G_V_B_2_3:F0:00016->G_V_B_2_3:F1:00018:change_left"
LONG_RUN_1320_PERMISSION_KEY = (
    "66830a36652d5e283ced8add1aa0c30cc18b093877c609332569ddf68054e75c"
)
NAVIGATION_GRAPH = json.loads(
    (ROOT / "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json")
    .read_text(encoding="utf-8")
)


def _long_run_1320_request():
    record = next(
        boundary for boundary in NAVIGATION_GRAPH["lane_boundaries"]
        if boundary["from_lane_id"] == "G_V_B_2_3:F0"
        and boundary["to_lane_id"] == "G_V_B_2_3:F1"
    )
    _start_range, crossing_range = directed_permission_ranges(record, "F")
    request = {
        "from_lane_id": "G_V_B_2_3:F0",
        "to_lane_id": "G_V_B_2_3:F1",
        "crossing_side": "left",
        "type": "change_left",
        "distance_to_m": 0.0,
        "route_epoch": 1,
        "edge_key": LONG_RUN_1320_EDGE_KEY,
        "from_waypoint_id": "G_V_B_2_3:F0:00016",
        "to_waypoint_id": "G_V_B_2_3:F1:00018",
        "boundary_permission_key": permission_record_key(record),
        "permission_range_m": tuple(record["longitudinal_range_m"]),
        "crossing_range_m": crossing_range,
        "source_road_s_m": float(
            NAVIGATION_GRAPH["waypoints"]["G_V_B_2_3:F0:00016"]["road_s_m"]
        ),
        "direction": "F",
        "execution_start_source_road_s_m": LONG_RUN_1320_EXECUTION_START_M,
    }
    actor_ids = tuple(NAVIGATION_GRAPH["lane_change_map"]["actor_defs"])
    actors = tuple(
        TruthActor(actor_id, 100000.0 + 10.0 * index, 100000.0, 0.0, 0.0, 0.0)
        for index, actor_id in enumerate(actor_ids)
    )
    snapshot = ActorSnapshot(
        source="webots_supervisor_world_truth", timestamp_s=13.20, sequence=500,
        actors=actors, actor_ids=actor_ids, expected_actor_ids=actor_ids,
        coverage_valid=True,
    )
    builder = TargetLaneObservationBuilder(
        NAVIGATION_GRAPH, map_valid=True, expected_actor_ids=actor_ids
    )
    return request, snapshot, builder, actor_ids


def test_real_long_run_1320_heading_refusal_is_a_false_positive():
    """The recorded 13.20 s refusal must become an accepted mid-manoeuvre pose.

    The vehicle was 0.10 m from the frozen path and its heading led the target
    lane tangent by 12.03 deg, i.e. 1.72 deg *behind* the 13.75 deg the frozen
    quintic demands at 10.17 m of progress. Replaying the recorded pose against
    the recorded request and the real navigation graph must accept it, and the
    same tolerance must still reject mirror, over-yaw, wrong-side and reversed
    attitudes.
    """
    request, snapshot, builder, _actor_ids = _long_run_1320_request()
    pose = SimpleNamespace(
        position=LONG_RUN_1320_POSE_M,
        heading_rad=LONG_RUN_1320_HEADING_RAD,
        speed_mps=3.8487,
        timestamp=13.20,
    )
    tangent = math.pi / 2.0
    assert math.degrees(LONG_RUN_1320_HEADING_RAD - tangent) > 12.0

    # The historical permission identity belongs to the previous world hash.
    # A replay with that old identity must still be denied (fail-closed).
    if LONG_RUN_1320_PERMISSION_KEY != request["boundary_permission_key"]:
        stale_request = dict(request, boundary_permission_key=LONG_RUN_1320_PERMISSION_KEY)
        stale = builder.build(stale_request, pose, now_s=13.20,
                              actor_snapshot=snapshot, active_change=True)
        assert stale.denial_reason == "route_edge_or_permission_identity_mismatch"
        assert stale.observation.observation_timestamp_s is None

    accepted = builder.build(request, pose, now_s=13.20, actor_snapshot=snapshot,
                             active_change=True)
    assert accepted.denial_reason is None
    diagnostics = accepted.diagnostics
    assert accepted.observation.observation_timestamp_s == pytest.approx(13.20)
    assert accepted.observation.observed_source_road_s_m == pytest.approx(52.7236, abs=0.01)
    assert math.degrees(diagnostics["expected_heading_offset_rad"]) == pytest.approx(13.75, abs=0.05)
    assert math.degrees(diagnostics["ego_heading_error_rad"]) == pytest.approx(-1.72, abs=0.05)
    assert diagnostics["lateral_offset_m"] == pytest.approx(2.452, abs=0.01)

    baseline_error = diagnostics["ego_heading_error_rad"]
    rejections = {
        "mirrored": tangent - (LONG_RUN_1320_HEADING_RAD - tangent),
        "over_yaw": LONG_RUN_1320_HEADING_RAD + math.radians(14.0),
        "wrong_side": tangent - math.radians(10.0),
        "reversed": tangent + math.pi,
    }
    for label, heading in rejections.items():
        rejected = builder.build(
            request, SimpleNamespace(**vars(pose) | {"heading_rad": heading}),
            now_s=13.20, actor_snapshot=snapshot, active_change=True,
        )
        assert rejected.denial_reason == "vehicle_or_lane_direction_incompatible", label
        assert rejected.observation.observation_timestamp_s is None
        residual = math.degrees(abs(math.atan2(
            math.sin(heading - tangent - diagnostics["expected_heading_offset_rad"]),
            math.cos(heading - tangent - diagnostics["expected_heading_offset_rad"]),
        )))
        assert residual > 12.0, label
    assert abs(baseline_error) < math.radians(12.0)

def test_pre_execution_heading_still_requires_lane_alignment():
    _, request, state, snapshot, builder, *_ = _fixture(direction="F", side="left")
    for bias_deg, expected in ((11.0, None), (13.0, "vehicle_or_lane_direction_incompatible")):
        pose = SimpleNamespace(**vars(state) | {"heading_rad": state.heading_rad
                                                 + math.radians(bias_deg)})
        built = builder.build(request, pose, now_s=NOW, actor_snapshot=snapshot)
        assert built.denial_reason == expected


def test_active_change_vision_accepts_either_lane_and_a_merged_band_only():
    record, active_request, _, pose, fresh, builder, _, _ = \
        _active_pose_on_frozen_path("F", "left", 12.5)

    def lane_view(lane_id, shift=0.0):
        nodes = [GRAPH["waypoints"][wid] for wid in GRAPH["lanes"][lane_id]["waypoint_ids"]]
        local = [to_vehicle_frame(float(n["x"]), float(n["y"]), *pose.position, pose.heading_rad)
                 for n in nodes]
        points = tuple((x, y + shift) for x, y in local if 0.0 < x < 20.0)
        return SimpleNamespace(confidence=0.95, centreline=points)

    target_view = lane_view(record["to_lane_id"])
    built = builder.build(active_request, pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                          lane_result=target_view, active_change=True)
    assert built.denial_reason is None
    assert built.diagnostics["visual_band_conflict"] is False

    source_view = lane_view(record["from_lane_id"])
    built = builder.build(active_request, pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                          lane_result=source_view, active_change=True)
    assert built.denial_reason is None

    # A straddling vehicle legitimately produces one corridor centred on the
    # divider. Execution accepts it as the merged band; the legacy lane-centre
    # comparisons still report a conflict, which is why they are diagnostics.
    merged = lane_view(record["to_lane_id"], shift=-1.75)
    built = builder.build(active_request, pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                          lane_result=merged, active_change=True)
    assert built.denial_reason is None
    assert built.diagnostics["visual_conflict_source"] is True
    assert built.diagnostics["visual_conflict_target"] is True
    assert built.diagnostics["visual_band_conflict"] is False

    # One lane further out is not the band we are crossing.
    third_lane = lane_view(record["to_lane_id"], shift=3.5)
    built = builder.build(active_request, pose, now_s=NOW + 1.0, actor_snapshot=fresh,
                          lane_result=third_lane, active_change=True)
    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_band_reason"] == "centre_outside_lane_band"
    # Before execution the target-lane match does not excuse a source mismatch.
    _, request, state, snapshot, idle_builder, _, _, _ = _fixture(direction="F", side="left")
    nodes = [GRAPH["waypoints"][wid] for wid in GRAPH["lanes"][record["to_lane_id"]]["waypoint_ids"]]
    local = [to_vehicle_frame(float(n["x"]), float(n["y"]), *state.position, state.heading_rad)
             for n in nodes]
    target_seen = SimpleNamespace(confidence=0.95,
                                  centreline=tuple(p for p in local if 0.0 < p[0] < 20.0))
    built = idle_builder.build(request, state, now_s=NOW, actor_snapshot=snapshot,
                               lane_result=target_seen)
    assert built.denial_reason == "visual_map_conflict"


def _map_aligned_lane_result(state, nodes, *, lateral_offset=0.0, confidence=0.9):
    """Return a camera-style lane result that follows the mapped source lane."""
    local = sorted(
        to_vehicle_frame(float(node["x"]), float(node["y"]),
                         float(state.position[0]), float(state.position[1]),
                         float(state.heading_rad))
        for node in nodes
    )
    centre = tuple((float(x), float(y) + lateral_offset)
                   for x, y in local if x > 0.0)
    return SimpleNamespace(confidence=confidence, centreline=centre,
                           left_boundary=(), right_boundary=())


def _source_nodes(record):
    lane = GRAPH["lanes"][record["from_lane_id"]]
    return [GRAPH["waypoints"][wid] for wid in lane["waypoint_ids"]]


def test_visual_diagnostics_describe_the_camera_frame_and_map_alignment():
    record, request, state, snapshot, builder, _, _, _ = _fixture(direction="F", side="left")
    lane_result = _map_aligned_lane_result(state, _source_nodes(record))
    corridor = {
        "centreline_source": "both_boundaries",
        "component_count": 3,
        "eligible_component_count": 2,
        "selected_label": 2,
        "selected_score": 812.5,
        "runner_up_score": 340.0,
        "score_margin": 472.5,
        "selected_centroid_px": [161.0, 180.0],
        "runner_up_centroid_px": [60.0, 200.0],
        "valid_rows": 18,
        "sample_rows": 20,
        "row_widths_px": [[239.0, 150.0, 170.0, 20.0]],
        "confidence": 0.9,
    }
    built = builder.build(
        request, state, now_s=NOW, actor_snapshot=snapshot,
        lane_result=lane_result,
        visual_evidence={"frame_id": 7, "timestamp_s": NOW - 0.02, "is_fresh": True,
                         "corridor": corridor},
    )

    assert built.denial_reason is None
    diagnostics = built.diagnostics
    assert diagnostics["visual_lane_confidence"] == pytest.approx(0.9)
    assert diagnostics["visual_lane_frame_id"] == 7
    assert diagnostics["visual_lane_timestamp_s"] == pytest.approx(NOW - 0.02)
    assert diagnostics["visual_lane_is_fresh"] is True
    assert diagnostics["visual_lane_above_confidence_threshold"] is True
    assert diagnostics["visual_centreline_source"] == "both_boundaries"
    assert diagnostics["corridor_component_count"] == 3
    assert diagnostics["corridor_selected_label_score"] == pytest.approx(812.5)
    assert diagnostics["corridor_runner_up_score"] == pytest.approx(340.0)
    assert diagnostics["corridor_score_margin"] == pytest.approx(472.5)
    assert diagnostics["corridor_valid_rows"] == 18
    assert diagnostics["corridor_width_px_rows"] == [[239.0, 150.0, 170.0, 20.0]]

    points = diagnostics["visual_centreline_local_m"]
    assert 2 <= len(points) <= 12
    for point in points:
        assert isinstance(point, list) and len(point) == 2
        assert all(isinstance(value, float) for value in point)
        assert all(value == round(value, 3) for value in point)
    assert diagnostics["visual_left_boundary_local_m"] == []
    assert diagnostics["visual_right_boundary_local_m"] == []

    # The camera result follows the mapped source lane exactly, so the source
    # comparison is zero while the target lane is a full lane spacing away.
    for value in diagnostics["map_source_lateral_m"]:
        assert value == pytest.approx(0.0, abs=1e-3)
    for value in diagnostics["visual_centre_lateral_m"]:
        assert value == pytest.approx(0.0, abs=1e-3)
    for source_value, target_value, divider_value in zip(
        diagnostics["map_source_lateral_m"], diagnostics["map_target_lateral_m"],
        diagnostics["map_divider_lateral_m"], strict=True
    ):
        assert target_value - source_value == pytest.approx(3.5, abs=0.05)
        assert divider_value == pytest.approx((source_value + target_value) / 2.0)
    assert diagnostics["visual_map_sample_forward_m"] == [5.0, 10.0, 15.0]
    assert diagnostics["visual_source_max_delta_m"] == pytest.approx(0.0, abs=0.01)
    assert diagnostics["visual_target_max_delta_m"] == pytest.approx(3.5, abs=0.1)
    assert diagnostics["visual_conflict_source"] is False
    assert diagnostics["visual_conflict_target"] is True


def test_reused_camera_frame_is_reported_as_not_fresh():
    record, request, state, snapshot, builder, _, _, _ = _fixture(direction="F", side="left")
    lane_result = _map_aligned_lane_result(state, _source_nodes(record))

    built = builder.build(
        request, state, now_s=NOW, actor_snapshot=snapshot,
        lane_result=lane_result,
        visual_evidence={"frame_id": 3, "timestamp_s": NOW - 0.04, "is_fresh": False,
                         "corridor": None},
    )

    assert built.denial_reason is None
    assert built.diagnostics["visual_lane_is_fresh"] is False
    assert built.diagnostics["visual_lane_frame_id"] == 3
    assert built.diagnostics["corridor_component_count"] is None
    assert built.diagnostics["visual_centreline_source"] == "none"


def test_visual_conflict_flags_are_recorded_with_the_denial():
    _, request, state, snapshot, builder, _, _, _ = _fixture(direction="F", side="left")
    conflicting = SimpleNamespace(confidence=0.95, centreline=((5.0, 2.0), (10.0, 2.0),
                                                                 (15.0, 2.0)),
                                  left_boundary=(), right_boundary=())

    built = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot,
                          lane_result=conflicting)

    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_conflict_source"] is True
    assert built.diagnostics["visual_conflict_target"] is True
    assert built.diagnostics["visual_centreline_local_m"] == [
        [5.0, 2.0], [10.0, 2.0], [15.0, 2.0]
    ]


def test_diagnostic_points_are_capped_and_rounded():
    _, request, state, snapshot, builder, _, _, _ = _fixture(direction="F", side="left")
    long_result = SimpleNamespace(
        confidence=0.9,
        centreline=tuple((float(index), index / 3.0) for index in range(40))
        + ((math.nan, 1.0),),
        left_boundary=(),
        right_boundary=(),
    )

    built = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot,
                          lane_result=long_result)

    points = built.diagnostics["visual_centreline_local_m"]
    assert len(points) == 12
    assert points[0] == [0.0, 0.0]
    assert points[1] == [1.0, 0.333]
    assert points[11] == [11.0, 3.667]


# Real cycles from the R3 diagnostic run (serial-round-20261022-r3a,
# run-normal-F-left, 29.10 s / 29.15 s / 29.40 s). All three were rejected by
# the pre-R3 lane-centre contract; the first two are the merged-corridor case
# and the third is the target-lane case that happened to fall outside 1.0 m
# because of nearest-node sampling under a 12.5 deg vehicle yaw.
_R3_REAL_CYCLES = (
    {
        "now_s": 29.10,
        "position": (-152.861034330237, -76.9651019962719),
        "heading_rad": 1.7854055490949023,
        "speed_mps": 4.303050499743084,
        "centreline": (
            (4.607, -0.258), (4.989, -0.432), (5.441, -0.617), (5.982, -0.818),
            (6.643, -1.039), (7.467, -1.288), (8.526, -1.577), (9.935, -1.927),
            (11.901, -2.372), (14.837, -2.983), (19.696, -3.924), (29.288, -5.677),
        ),
        "left": (
            (4.607, 1.838), (4.989, 1.768), (5.441, 1.683), (5.982, 1.578),
            (6.643, 1.447), (7.467, 1.279), (8.526, 1.06), (9.935, 0.763),
            (11.901, 0.344), (14.837, -0.291), (19.696, -1.349), (29.288, -3.454),
        ),
        "right": (
            (4.607, -2.355), (4.989, -2.632), (5.441, -2.917), (5.982, -3.213),
            (6.643, -3.524), (7.467, -3.855), (8.526, -4.215), (9.935, -4.617),
            (11.901, -5.087), (14.837, -5.676), (19.696, -6.499), (29.288, -7.9),
        ),
    },
    {
        "now_s": 29.15,
        "position": (-152.90429870982535, -76.76783361824815),
        "heading_rad": 1.7885072647228837,
        "speed_mps": 3.86135892539158,
        "centreline": (
            (4.607, 0.433), (4.989, 0.379), (5.441, 0.309), (5.982, 0.219),
            (6.643, 0.102), (7.467, -0.052), (8.526, -0.258), (9.935, -0.544),
            (11.901, -0.955), (14.837, -1.585), (19.696, -2.649), (29.288, -4.779),
        ),
        "left": (
            (4.607, 1.833), (4.989, 1.768), (5.441, 1.688), (5.982, 1.588),
            (6.643, 1.462), (7.467, 1.299), (8.526, 1.084), (9.935, 0.793),
            (11.901, 0.377), (14.837, -0.253), (19.696, -1.308), (29.288, -3.411),
        ),
        "right": (
            (4.607, -0.966), (4.989, -1.009), (5.441, -1.069), (5.982, -1.149),
            (6.643, -1.257), (7.467, -1.402), (8.526, -1.601), (9.935, -1.88),
            (11.901, -2.287), (14.837, -2.917), (19.696, -3.989), (29.288, -6.147),
        ),
    },
    {
        "now_s": 29.40,
        "position": (-153.07016834604005, -76.03771882446007),
        "heading_rad": 1.7988613069496566,
        "speed_mps": 2.157008422019364,
        "centreline": (
            (4.607, 0.325), (4.989, 0.267), (5.441, 0.193), (5.982, 0.098),
            (6.643, -0.025), (7.467, -0.185), (8.526, -0.399), (9.935, -0.694),
            (11.901, -1.117), (14.837, -1.763), (19.696, -2.851), (29.288, -5.029),
        ),
        "left": (
            (4.607, 1.694), (4.989, 1.631), (5.441, 1.552), (5.982, 1.453),
            (6.643, 1.327), (7.467, 1.165), (8.526, 0.95), (9.935, 0.657),
            (11.901, 0.24), (14.837, -0.393), (19.696, -1.456), (29.288, -3.575),
        ),
        "right": (
            (4.607, -1.044), (4.989, -1.097), (5.441, -1.166), (5.982, -1.257),
            (6.643, -1.377), (7.467, -1.535), (8.526, -1.748), (9.935, -2.045),
            (11.901, -2.473), (14.837, -3.132), (19.696, -4.246), (29.288, -6.482),
        ),
    },
)


def _real_request():
    edge = next(item for item in GRAPH["edges"]
                if item["from"] == "G_V_B_2_3:F0:00015"
                and item["to"] == "G_V_B_2_3:F1:00017")
    record = next(item for item in GRAPH["lane_boundaries"]
                  if item["from_lane_id"] == edge["from_lane_id"]
                  and item["to_lane_id"] == edge["to_lane_id"]
                  and item["from_side"] == edge["crossing_side"])
    _, crossing_range = directed_permission_ranges(record, record["direction"])
    return {
        "from_lane_id": record["from_lane_id"],
        "to_lane_id": record["to_lane_id"],
        "crossing_side": record["from_side"],
        "type": edge["type"],
        "distance_to_m": 0.0,
        "route_epoch": 1,
        "edge_key": "1:13:G_V_B_2_3:F0:00015->G_V_B_2_3:F1:00017:change_left",
        "from_waypoint_id": edge["from"],
        "to_waypoint_id": edge["to"],
        "boundary_permission_key": permission_record_key(record),
        "permission_range_m": tuple(record["longitudinal_range_m"]),
        "crossing_range_m": crossing_range,
        "source_road_s_m": float(GRAPH["waypoints"][edge["from"]]["road_s_m"]),
        "direction": record["direction"],
        "execution_start_source_road_s_m": 39.57288817729268,
    }


def _build_real_cycle(cycle, *, centreline=None, left=None, right=None, heading=None):
    builder = TargetLaneObservationBuilder(GRAPH, map_valid=True,
                                           expected_actor_ids=ACTOR_IDS)
    now_s = cycle["now_s"]
    state = SimpleNamespace(
        position=cycle["position"],
        heading_rad=cycle["heading_rad"] if heading is None else heading,
        speed_mps=cycle["speed_mps"],
        timestamp=now_s,
    )
    snapshot = ActorSnapshot(
        source="webots_supervisor_world_truth", timestamp_s=now_s, sequence=8,
        actors=tuple(TruthActor(actor_id, 100000.0 + index * 10.0, 100000.0, 0.0, 0.0, 0.0)
                     for index, actor_id in enumerate(ACTOR_IDS)),
        actor_ids=ACTOR_IDS, expected_actor_ids=ACTOR_IDS, coverage_valid=True,
    )
    view = SimpleNamespace(
        confidence=0.95,
        centreline=tuple(centreline if centreline is not None else cycle["centreline"]),
        left_boundary=tuple(left if left is not None else cycle["left"]),
        right_boundary=tuple(right if right is not None else cycle["right"]),
    )
    return builder.build(_real_request(), state, now_s=now_s, actor_snapshot=snapshot,
                         lane_result=view, active_change=True)


def test_execution_accepts_the_real_straddling_cycles_from_the_diagnostic_run():
    """The three formerly rejected real cycles must pass the band contract."""

    for cycle in _R3_REAL_CYCLES:
        built = _build_real_cycle(cycle)
        assert built.denial_reason is None, built.diagnostics.get("visual_band_reason")
        assert built.observation.lane_geometry_valid
        assert built.diagnostics["visual_band_conflict"] is False
        assert built.diagnostics["visual_band_valid_samples"] == 3

    # The legacy lane-centre comparisons still flag the first two cycles; that
    # difference is exactly the contract change and is kept as a diagnostic.
    merged = _build_real_cycle(_R3_REAL_CYCLES[0])
    assert merged.diagnostics["visual_conflict_source"] is True
    assert merged.diagnostics["visual_conflict_target"] is True


def test_execution_rejects_a_third_lane_lock():
    """A corridor one lane beyond the target is not this manoeuvre band."""

    cycle = _R3_REAL_CYCLES[0]
    shift = 3.5
    built = _build_real_cycle(
        cycle,
        centreline=tuple((x, y + shift) for x, y in cycle["centreline"]),
        left=tuple((x, y + shift) for x, y in cycle["left"]),
        right=tuple((x, y + shift) for x, y in cycle["right"]),
    )
    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_band_reason"] == "centre_outside_lane_band"
    assert not built.observation.lane_geometry_valid


def test_execution_rejects_behind_camera_heading():
    """A heading reversed by pi leaves no forward samples: fail closed."""

    cycle = _R3_REAL_CYCLES[0]
    built = _build_real_cycle(cycle, heading=cycle["heading_rad"] + math.pi)
    assert built.denial_reason in {
        "vehicle_or_lane_direction_incompatible",
        "visual_map_conflict",
        "vehicle_not_localized_in_source_lane",
    }
    assert not built.observation.lane_geometry_valid


def test_execution_rejects_reversed_visual_point_order():
    """A polyline delivered in reverse travel order violates the contract."""

    cycle = _R3_REAL_CYCLES[0]
    built = _build_real_cycle(cycle, centreline=tuple(reversed(cycle["centreline"])))
    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_band_reason"] == "visual_polyline_reversed"


def test_execution_rejects_a_mirrored_lateral_convention():
    """Swapping the lateral sign inverts the corridor and must be rejected."""

    cycle = _R3_REAL_CYCLES[0]
    mirrored = tuple((x, -y) for x, y in cycle["centreline"])
    left = tuple((x, -y) for x, y in cycle["left"])
    right = tuple((x, -y) for x, y in cycle["right"])
    built = _build_real_cycle(cycle, centreline=mirrored, left=left, right=right)
    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_band_reason"] == "corridor_boundaries_inverted"


def test_execution_rejects_a_three_lane_corridor():
    """A corridor wider than the two mapped lanes has merged a third one."""

    cycle = _R3_REAL_CYCLES[0]
    wide_left = tuple((x, 6.0) for x, _ in cycle["left"])
    wide_right = tuple((x, -6.0) for x, _ in cycle["right"])
    wide_centre = tuple((x, 0.5) for x, _ in cycle["centreline"])
    built = _build_real_cycle(cycle, centreline=wide_centre, left=wide_left,
                              right=wide_right)
    assert built.denial_reason == "visual_map_conflict"
    assert built.diagnostics["visual_band_reason"] == "corridor_wider_than_lane_band"


def test_pre_execution_still_requires_the_source_lane_only():
    """IDLE keeps the deterministic source-lane rule, including sign errors."""

    record, request, state, snapshot, builder, _, _, _ = _fixture(direction="F", side="left")
    target_nodes = [GRAPH["waypoints"][wid]
                    for wid in GRAPH["lanes"][record["to_lane_id"]]["waypoint_ids"]]
    target_view = _map_aligned_lane_result(state, target_nodes)
    built = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot,
                          lane_result=target_view)
    assert built.denial_reason == "visual_map_conflict"
    # The execution-phase band test does not run before execution at all.
    assert "visual_band_conflict" not in built.diagnostics
    assert built.diagnostics["visual_conflict_source"] is True


def test_denied_observation_offset_is_nan_and_trace_serialises_null():
    """A denied observation must not look like it has already arrived.

    The builder leaves lateral_offset_m as NaN until the target projection
    succeeds. The trace writer converts every non-finite float to null, so
    json.dumps(..., allow_nan=False) stays usable on a denial row.
    """
    import group2_demo

    _record, request, state, snapshot, builder, *_ = _fixture(direction="F", side="left")
    stale_state = SimpleNamespace(**vars(state) | {"timestamp": NOW - 1.0})
    result = builder.build(request, stale_state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "vehicle_pose_stale"
    assert math.isnan(result.observation.lateral_offset_m)
    assert result.diagnostics["lateral_offset_m"] is None

    record = group2_demo._lane_change_trace_record(
        run_id="run",
        scenario_id="scenario",
        state=state,
        observation_diagnostics=result.diagnostics,
        builder_denial=result.denial_reason,
        gate={},
        path=SimpleNamespace(emergency_stop=True, waypoints=(), target_speed_mps=0.0,
                             timestamp=NOW),
        command=SimpleNamespace(steering=0.0, throttle=0.0, brake=1.0),
        planner_state="IDLE",
        completion_feedback=None,
        planner_world_path=None,
        planner_change_identity=None,
    )
    assert record["lateral_offset_m"] is None
    json.dumps(record, allow_nan=False)


def test_idle_denial_reports_geometry_before_offset_and_sign():
    """A fresh-timestamp observation with invalid geometry reports geometry first.

    A real builder denial before the truth block has observation_timestamp_s
    None, so the planner's timestamp check fires first; this test isolates the
    ordering that matters when a denial does carry a fresh timestamp.
    """
    _record, request, state, snapshot, builder, *_ = _fixture(direction="F", side="left")
    valid = builder.build(request, state, now_s=NOW, actor_snapshot=snapshot)
    assert valid.denial_reason is None
    blocked = replace(valid.observation, lateral_offset_m=math.nan,
                      lane_geometry_valid=False, observation_timestamp_s=NOW)
    assert LaneChangePlanner().denial_reason(
        blocked, current_time_s=NOW
    ) == "lane_geometry_invalid"

    stale_state = SimpleNamespace(**vars(state) | {"timestamp": NOW - 1.0})
    stale = builder.build(request, stale_state, now_s=NOW, actor_snapshot=snapshot)
    assert stale.denial_reason == "vehicle_pose_stale"
    assert stale.observation.observation_timestamp_s is None
    assert LaneChangePlanner().denial_reason(
        stale.observation, current_time_s=NOW
    ) == "observation_timestamp_invalid"


def test_pose_skew_guard_uses_the_independent_now_argument():
    """MAX_STATE_SKEW_S is effective when now_s is not the state timestamp."""
    _record, request, state, snapshot, builder, *_ = _fixture(direction="F", side="left")
    stale_state = SimpleNamespace(**vars(state) | {"timestamp": NOW - 0.2})
    result = builder.build(request, stale_state, now_s=NOW, actor_snapshot=snapshot)
    assert result.denial_reason == "vehicle_pose_stale"
