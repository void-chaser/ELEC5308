"""Offline checks for the junction plan built from the real city graph.

Every test uses the committed navigation graph and the frozen route catalogue. No Webots run
and no vehicle are involved; the geometry checks are the same fixed thresholds the accepted
connector verification used.
"""
from __future__ import annotations

import dataclasses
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

import itertools

import junction_config
import junction_plan
import junction_policy
import vision_road_route


@pytest.fixture(scope="module")
def graph_bundle():
    return junction_plan.load_graph()


@pytest.fixture(scope="module")
def graph(graph_bundle):
    return graph_bundle[0]


def build(graph_bundle, route_id, epoch=1):
    graph, source, sha = graph_bundle
    spec = junction_config.route_spec(route_id)
    return junction_plan.build_plan(graph, spec, route_epoch=epoch,
                                    graph_source=source, graph_sha256=sha)


def _connector_chain(plan):
    return [(s.junction_id, s.connector_id, s.action, s.entry_lane_id, s.exit_lane_id)
            for s in plan.segments]


def test_every_catalogue_route_builds_its_declared_connector_chain(graph_bundle):
    for route_id, spec in junction_config.ROUTES.items():
        plan = build(graph_bundle, route_id)
        assert _connector_chain(plan) == list(spec.expected_connectors)
        assert plan.start_lane_id == spec.start_lane_id
        assert plan.goal_lane_id == spec.goal_lane_id


def test_straight_is_an_explicit_junction_action_not_only_left_or_right(graph_bundle):
    plan = build(graph_bundle, "j-straight")
    assert [segment.action for segment in plan.segments] == ["straight"]
    assert plan.segments[0].connector_id == "G_C2:C00073"
    assert plan.segments[0].exit_lane_id == "G_V_C_2_3:F0"


def test_left_turn_enters_from_the_leftmost_lane_and_exits_on_the_declared_lane(graph_bundle):
    plan = build(graph_bundle, "j-left")
    segment = plan.segments[0]
    assert segment.action == "left"
    assert segment.entry_lane_id == "G_V_C_1_2:F1"
    assert segment.exit_lane_id == "G_H_2_B_C:B2"
    entry = graph_bundle[0]["lanes"][segment.entry_lane_id]
    assert entry["lane_index"] == 1  # leftmost of the two forward lanes


def test_right_turn_uses_the_declared_connector_and_exit_lane(graph_bundle):
    plan = build(graph_bundle, "j-right")
    segment = plan.segments[0]
    assert segment.action == "right"
    assert segment.connector_id == "G_C2:C00074"
    assert segment.exit_lane_id == "G_H_2_C_D:F0"
    assert graph_bundle[0]["lanes"][segment.entry_lane_id]["lane_index"] == 0


def test_two_junction_route_uses_the_first_exit_lane_as_the_second_entry_lane(graph_bundle):
    plan = build(graph_bundle, "j-two-junction")
    first, second = plan.segments
    assert first.exit_lane_id == second.entry_lane_id == "G_V_C_2_3:F0"
    assert first.junction_id == "G_C2" and second.junction_id == "G_C3"
    assert [segment.action for segment in plan.segments] == ["straight", "right"]


def test_route_contains_no_change_edge_and_every_connector_is_accepted(graph_bundle):
    graph = graph_bundle[0]
    for route_id in junction_config.ROUTES:
        plan = build(graph_bundle, route_id)
        for segment in plan.segments:
            edge = next(edge for edge in graph["edges"]
                        if edge.get("junction_id") == segment.junction_id
                        and edge.get("type") == segment.action
                        and edge.get("from_lane_id") == segment.entry_lane_id
                        and edge.get("to_lane_id") == segment.exit_lane_id
                        and vision_road_route.connector_id_of(edge) == segment.connector_id)
            assert vision_road_route.connector_applicability(graph, edge)["accepted"] is True


def test_stations_are_monotonic_and_connector_span_matches_its_real_length(graph_bundle):
    plan = build(graph_bundle, "j-left")
    stations = plan.route_stations_m
    assert all(b > a for a, b in itertools.pairwise(stations))
    segment = plan.segments[0]
    span = segment.exit_station_m - segment.entry_station_m
    assert abs(span - segment.connector_length_m) < 1e-6
    assert segment.min_radius_m is not None and segment.min_radius_m < 20.0
    expected_cap = min(junction_config.ROAD_SPEED_CAP_MPS,
                       math.sqrt(junction_config.CONNECTOR_LATERAL_ACCEL_MPS2
                                 * segment.min_radius_m))
    assert segment.speed_cap_mps == pytest.approx(expected_cap)


def test_fixed_geometry_checks_pass_for_every_selected_connector(graph_bundle):
    for route_id in junction_config.ROUTES:
        plan = build(graph_bundle, route_id)
        for segment in plan.segments:
            geometry = segment.geometry
            assert geometry["passed"] is True
            assert geometry["steering_within_limit"] is True
            assert geometry["steering_needed_rad"] <= junction_config.GEOMETRY_MAX_STEERING_RAD
            assert geometry["endpoints"]["passed"] is True
            assert geometry["swept_body_outside_points"] == 0


def test_connector_identity_is_read_from_the_graph_not_from_the_route_label(graph_bundle):
    """A route that would leave on a different connector than declared is refused."""
    graph, source, sha = graph_bundle
    spec = junction_config.route_spec("j-left")
    wrong = dataclasses.replace(
        spec, expected_connectors=(("G_C2", "G_C2:C00073", "left",
                                    "G_V_C_1_2:F1", "G_H_2_B_C:B2"),))
    with pytest.raises(junction_plan.JunctionPlanError, match="connector 0"):
        junction_plan.build_plan(graph, wrong, route_epoch=1,
                                 graph_source=source, graph_sha256=sha)


def test_start_waypoint_must_be_on_the_declared_start_lane(graph_bundle):
    graph, source, sha = graph_bundle
    spec = dataclasses.replace(junction_config.route_spec("j-left"),
                               start_lane_id="G_V_C_1_2:F0")
    with pytest.raises(junction_plan.JunctionPlanError, match="start waypoint"):
        junction_plan.build_plan(graph, spec, route_epoch=1,
                                 graph_source=source, graph_sha256=sha)


def test_unknown_goal_is_refused_explicitly(graph_bundle):
    graph, source, sha = graph_bundle
    spec = dataclasses.replace(junction_config.route_spec("j-straight"),
                               goal_waypoint_id="NO_SUCH_WAYPOINT")
    with pytest.raises(junction_plan.JunctionPlanError, match="goal waypoint"):
        junction_plan.build_plan(graph, spec, route_epoch=1,
                                 graph_source=source, graph_sha256=sha)


def test_route_epoch_must_be_a_positive_integer(graph_bundle):
    graph, source, sha = graph_bundle
    spec = junction_config.route_spec("j-straight")
    for bad in (0, -1, True, 1.5, "1"):
        with pytest.raises(junction_plan.JunctionPlanError):
            junction_plan.build_plan(graph, spec, route_epoch=bad,
                                     graph_source=source, graph_sha256=sha)


def test_projection_reports_station_and_signed_lateral(graph_bundle):
    plan = build(graph_bundle, "j-left")
    x, y = junction_plan.lane_world_points(graph_bundle[0], "G_V_C_1_2:F0")[10]
    projection = junction_plan.project_onto_route(plan, x, y)
    # The route starts on F1, so F0 is 3.5 m to the right of the route.
    assert projection["lateral_m"] == pytest.approx(-3.5, abs=1e-6)
    assert projection["station_m"] == pytest.approx(29.535, abs=0.2)


def test_boundary_cap_stops_before_the_route_end(graph_bundle):
    plan = build(graph_bundle, "j-straight")
    policy = junction_policy.JunctionDrivePolicy(
        plan, {lane: junction_plan.lane_world_points(graph_bundle[0], lane)
               for lane in {s.entry_lane_id for s in plan.segments}
               | {s.exit_lane_id for s in plan.segments}})
    x, y, heading = _route_pose_at(plan, plan.goal_station_m - 5.0)
    state = _state(x, y, heading)
    reading = policy.boundary_cap(state, 5.0)
    assert reading["cap_mps"] < 5.0
    x, y, heading = _route_pose_at(plan, plan.goal_station_m + 1.0)
    state = _state(x, y, heading)
    reading = policy.boundary_cap(state, 5.0)
    assert reading["cap_mps"] == 0.0
    assert reading["reason"] in ("route_end_stop", "front_at_or_past_route_end")


def _route_pose_at(plan, station):
    import junction_sim
    return junction_sim.route_pose(plan, station)


def _state(x, y, heading):
    from group2_autonomy.core import VehicleState
    return VehicleState(speed_mps=2.0, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=1.0)
