"""Offline checks for the road-only test drive: authorisation, distance contract, boundary.

These tests do not start Webots. They check the distance contract, the boundary arithmetic and
the planner-level rule that the final target is the lower of the planner target and the cap.
The stop distances here follow from the stated comfort deceleration and control delay; they are
model numbers, not vehicle data.

The contract under test:

* a remaining distance is either a REFERENCE-POINT distance or a FRONT distance;
* the front offset (FRONT_EXTENT_M) is converted exactly once, by front_remaining_from_reference;
* speed_cap_for_front_remaining consumes a FRONT distance and subtracts only STOP_MARGIN_M;
* stop_distance_m is a REFERENCE-POINT distance, so it is never passed to the cap directly.
"""

from __future__ import annotations

import ast
import itertools
import json
import math
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import road_only_config as cfg

from group2_autonomy.core import LaneResult, PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner

GRAPH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
DEMO = CONTROLLER_DIR / "group2_demo.py"

#: The reported stop position and the test-end position it was measured against.
REPORTED_REFERENCE_Y_M = -207.30
TEST_END_Y_M = -198.0


# ---------------------------------------------------------------------------
# Authorisation
# ---------------------------------------------------------------------------


def test_mode_needs_both_the_argument_and_the_authorisation_variable():
    assert cfg.authorised(["x", cfg.MODE_ARGUMENT], {cfg.AUTHORISATION_ENV: "1"}) is True
    assert cfg.authorised(["x", cfg.MODE_ARGUMENT], {}) is False
    assert cfg.authorised(["x"], {cfg.AUTHORISATION_ENV: "1"}) is False


@pytest.mark.parametrize("value", ["0", "true", "", "yes"])
def test_authorisation_variable_must_be_exactly_one(value):
    assert cfg.authorised(["x", cfg.MODE_ARGUMENT], {cfg.AUTHORISATION_ENV: value}) is False


# ---------------------------------------------------------------------------
# Test interval
# ---------------------------------------------------------------------------


def _lane_length():
    graph = json.loads(GRAPH.read_text(encoding="utf-8"))
    lane = graph["lanes"]["G_V_C_1_2:F0"]
    points = [graph["waypoints"][wid] for wid in lane["waypoint_ids"]]
    total = 0.0
    for a, b in itertools.pairwise(points):
        total += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    return total, points[0]


def test_test_lane_geometry_matches_the_navigation_graph():
    length, first = _lane_length()
    assert length == pytest.approx(cfg.TEST_LANE_LENGTH_M, abs=1e-6)
    assert first["y"] == pytest.approx(cfg.TEST_LANE_START_Y_M)
    assert first["x"] == pytest.approx(cfg.TEST_LANE_X_M)


def test_test_end_is_25_m_before_the_junction_boundary():
    end_s = cfg.test_end_s_m(cfg.TEST_LANE_LENGTH_M)
    assert end_s == pytest.approx(102.0)
    assert cfg.TEST_LANE_LENGTH_M - end_s == pytest.approx(cfg.TEST_END_MARGIN_BEFORE_JUNCTION_M)


def test_the_test_end_lies_at_y_minus_198_on_the_lane():
    assert (cfg.TEST_LANE_START_Y_M + cfg.test_end_s_m(cfg.TEST_LANE_LENGTH_M)
            == pytest.approx(TEST_END_Y_M))


# ---------------------------------------------------------------------------
# A. Distance contract: the front offset is converted exactly once
# ---------------------------------------------------------------------------


def test_front_remaining_is_measured_from_the_front_in_world_coordinates():
    # Reference point at y=-207.30; front 3.6775 m ahead; test end at y=-198.
    remaining = cfg.front_remaining_to_test_end_m(
        REPORTED_REFERENCE_Y_M, cfg.TEST_LANE_START_Y_M, cfg.TEST_LANE_LENGTH_M)
    assert remaining == pytest.approx(TEST_END_Y_M - REPORTED_REFERENCE_Y_M
                                      - cfg.FRONT_EXTENT_M)
    assert remaining == pytest.approx(5.6225, abs=1e-4)


def test_reference_and_front_remaining_convert_both_ways_without_drift():
    reading = cfg.distance_reading(REPORTED_REFERENCE_Y_M, cfg.TEST_LANE_START_Y_M,
                                   cfg.TEST_LANE_LENGTH_M)
    assert reading.front_remaining_m == pytest.approx(
        reading.reference_remaining_m - cfg.FRONT_EXTENT_M)
    assert cfg.reference_remaining_from_front(reading.front_remaining_m) == pytest.approx(
        reading.reference_remaining_m)
    assert cfg.front_remaining_from_reference(reading.reference_remaining_m) == pytest.approx(
        reading.front_remaining_m)


def test_the_cap_consumes_only_the_margin_so_the_front_offset_counts_once():
    # Discriminating check. If the front extent were subtracted a second time inside the cap,
    # a front remaining distance of M + FRONT would leave a zero budget and the cap would be 0.
    front = cfg.STOP_MARGIN_M + cfg.FRONT_EXTENT_M
    assert cfg.speed_cap_for_front_remaining(front) > 0.0


def test_the_cap_reaches_zero_exactly_at_the_declared_margin():
    assert cfg.speed_cap_for_front_remaining(cfg.STOP_MARGIN_M) == pytest.approx(0.0)


@pytest.mark.parametrize("front", [0.0, -0.5, -cfg.FRONT_EXTENT_M - 1.0])
def test_no_forward_target_below_the_margin_or_past_the_end(front):
    assert cfg.speed_cap_for_front_remaining(front) == pytest.approx(0.0)
    assert cfg.limit_target_speed(5.0, front) == pytest.approx(0.0)


def test_the_cap_never_exceeds_the_road_only_ceiling():
    assert cfg.speed_cap_for_front_remaining(500.0) == pytest.approx(
        cfg.ROAD_ONLY_SPEED_CAP_MPS)
    assert cfg.speed_cap_for_front_remaining(1e6) == pytest.approx(
        cfg.ROAD_ONLY_SPEED_CAP_MPS)


def test_stop_distance_m_is_a_reference_point_distance_that_still_includes_the_front():
    v = 5.0
    expected = v * cfg.CONTROL_DELAY_S + v * v / (2.0 * cfg.COMFORT_DECEL_MPS2) \
        + cfg.FRONT_EXTENT_M + cfg.STOP_MARGIN_M
    assert cfg.stop_distance_m(v) == pytest.approx(expected)
    assert cfg.stop_distance_m(v) == pytest.approx(15.511, abs=1e-3)
    # It must differ from the bare braking curve by exactly one front extent plus one margin.
    assert cfg.stop_distance_m(v) - cfg.braking_reference_distance_m(v) == pytest.approx(
        cfg.FRONT_EXTENT_M + cfg.STOP_MARGIN_M)


# ---------------------------------------------------------------------------
# B. The reproduced numbers from the reported run
# ---------------------------------------------------------------------------


def test_the_reported_stop_position_still_has_a_positive_boundary_target():
    """Reference y=-207.30 is 5.6225 m (front) before the end: the cap is 2.877 m/s, not 0.

    The failure being fixed forced this state to 0 by charging the front offset twice.
    """
    front = cfg.front_remaining_to_test_end_m(
        REPORTED_REFERENCE_Y_M, cfg.TEST_LANE_START_Y_M, cfg.TEST_LANE_LENGTH_M)
    cap = cfg.speed_cap_for_front_remaining(front)
    assert cap == pytest.approx(2.877, abs=1e-3)
    assert cfg.limit_target_speed(5.877, front) == pytest.approx(2.877, abs=1e-3)


def test_a_stationary_vehicle_at_that_position_is_not_forced_to_stop_by_the_boundary():
    """With vision valid and no other stop, the boundary must still allow motion there."""
    boundary = cfg.boundary_cap_for_state(_state(y=REPORTED_REFERENCE_Y_M, speed=0.0), 5.877)
    assert boundary["front_remaining_m"] == pytest.approx(5.6225, abs=1e-4)
    assert boundary["cap_mps"] == pytest.approx(2.877, abs=1e-3)
    assert boundary["reason"] == "test_end_curve"


def test_the_static_stop_position_follows_from_the_margin_not_from_a_second_front_deduction():
    """Static check only: front at M before the end means reference y = -198 - front - M."""
    predicted = TEST_END_Y_M - cfg.FRONT_EXTENT_M - cfg.STOP_MARGIN_M
    assert predicted == pytest.approx(-203.6775)
    assert cfg.front_remaining_to_test_end_m(
        predicted, cfg.TEST_LANE_START_Y_M, cfg.TEST_LANE_LENGTH_M) == pytest.approx(
        cfg.STOP_MARGIN_M)


# ---------------------------------------------------------------------------
# C. Constraint priority, at the rule that applies the boundary
# ---------------------------------------------------------------------------


def _road_only_planner(with_boundary=True):
    options = dict(cfg.road_only_planner_options())
    if not with_boundary:
        options.pop("road_only_boundary_cap_fn")
    return BasicPlanner(**options)


def _state(t=1.0, x=0.0, y=0.0, heading=0.0, speed=5.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=t)


def _finalise(planner, y, planner_target, emergency=False):
    return planner._finalise_road_only_target(
        vehicle_state=_state(y=y),
        waypoints=((0.0, 0.0), (10.0, 0.0)),
        planner_target_mps=planner_target,
        timestamp=1.0,
        emergency_stop=emergency,
    )


def test_final_target_is_the_lower_of_the_planner_target_and_the_cap():
    planner = _road_only_planner()
    # Near the end the cap binds.
    near = _finalise(planner, REPORTED_REFERENCE_Y_M, 5.877)
    assert near.target_speed_mps == pytest.approx(2.877, abs=1e-3)
    assert planner.last_road_only_boundary["boundary_cap_mps"] < 5.877
    # Far from the end the cap is the ceiling and the planner target is kept.
    far = _finalise(planner, cfg.TEST_LANE_START_Y_M, 2.0)
    assert far.target_speed_mps == pytest.approx(2.0)
    assert planner.last_road_only_boundary["reason"] == "planner_target_within_boundary"


def test_a_zero_planner_target_stays_zero():
    planner = _road_only_planner()
    path = _finalise(planner, REPORTED_REFERENCE_Y_M, 0.0)
    assert path.target_speed_mps == pytest.approx(0.0)


def test_an_emergency_stop_is_not_softened_and_keeps_its_flag():
    planner = _road_only_planner()
    path = _finalise(planner, cfg.TEST_LANE_START_Y_M, 0.0, emergency=True)
    assert path.target_speed_mps == pytest.approx(0.0)
    assert path.emergency_stop is True
    assert planner.last_road_only_boundary["reason"] == "emergency_stop"


def test_far_from_the_boundary_a_low_target_is_not_lowered():
    planner = _road_only_planner()
    path = _finalise(planner, cfg.TEST_LANE_START_Y_M, 1.5)
    assert path.target_speed_mps == pytest.approx(1.5)


def test_the_boundary_never_raises_a_target():
    planner = _road_only_planner()
    path = _finalise(planner, REPORTED_REFERENCE_Y_M, 0.5)
    assert path.target_speed_mps == pytest.approx(0.5)


def test_without_the_callback_the_target_is_untouched():
    planner = _road_only_planner(with_boundary=False)
    path = _finalise(planner, REPORTED_REFERENCE_Y_M, 5.877)
    assert path.target_speed_mps == pytest.approx(5.877)
    assert planner.last_road_only_boundary["boundary_cap_mps"] is None


# ---------------------------------------------------------------------------
# D. The real planner path
# ---------------------------------------------------------------------------


def _lane(points, confidence=0.95):
    return LaneResult(centreline=tuple(points), confidence=confidence,
                      lateral_offset_m=0.0, heading_error_rad=0.0)


def _straight(offset=0.0, count=11, step=2.0):
    return tuple((index * step, offset) for index in range(count))


def _perception(t, lane):
    return PerceptionResult(timestamp=t, lane_result=lane, segmentation_result=None,
                            detections=())


def _warm(planner, count=8):
    for index in range(count):
        t = round(0.1 * index, 6)
        planner.plan(_state(t, x=0.1 * index), _perception(t, _lane(_straight())))
    return round(0.1 * (count - 1), 6)


def _plan_at(planner, y, speed=5.0):
    t = round(_warm(planner) + 0.1, 6)
    path = planner.plan(_state(t, x=0.8, y=y, speed=speed),
                        _perception(t, _lane(_straight())))
    return path, planner.last_road_only_boundary


def test_the_planner_returns_the_target_it_records_at_the_reported_position():
    path, boundary = _plan_at(_road_only_planner(), REPORTED_REFERENCE_Y_M)
    assert boundary["front_remaining_m"] == pytest.approx(5.6225, abs=1e-4)
    assert boundary["boundary_cap_mps"] == pytest.approx(2.877, abs=1e-3)
    assert path.target_speed_mps == pytest.approx(boundary["final_target_mps"])
    assert path.target_speed_mps == pytest.approx(
        min(boundary["planner_target_mps"], boundary["boundary_cap_mps"]))
    assert path.emergency_stop is False


def test_far_from_the_test_end_the_planner_keeps_the_boundary_ceiling():
    path, boundary = _plan_at(_road_only_planner(), cfg.TEST_LANE_START_Y_M)
    assert boundary["boundary_cap_mps"] == pytest.approx(cfg.ROAD_ONLY_SPEED_CAP_MPS)
    assert path.target_speed_mps == pytest.approx(
        min(boundary["planner_target_mps"], cfg.ROAD_ONLY_SPEED_CAP_MPS))


def test_the_boundary_does_not_change_the_lateral_path():
    with_boundary = _road_only_planner()
    without = _road_only_planner(with_boundary=False)
    near, _ = _plan_at(with_boundary, REPORTED_REFERENCE_Y_M)
    reference, _ = _plan_at(without, REPORTED_REFERENCE_Y_M)
    assert near.waypoints == reference.waypoints


def test_a_stale_perception_stop_survives_the_boundary():
    planner = _road_only_planner()
    t = _warm(planner)
    stale_t = round(t + 0.1, 6)
    path = planner.plan(_state(stale_t, y=cfg.TEST_LANE_START_Y_M),
                        _perception(t, _lane(_straight())))  # observation 0.1 s old
    stale = planner.plan(_state(round(stale_t + 1.0, 6), y=cfg.TEST_LANE_START_Y_M),
                         _perception(t, _lane(_straight())))  # age > road-only limit
    assert stale.emergency_stop is True
    assert stale.target_speed_mps == pytest.approx(0.0)
    assert path.emergency_stop is False


# ---------------------------------------------------------------------------
# Demo structure: the road-only branches do not touch components they did not build
# ---------------------------------------------------------------------------


def _main_tree():
    source = DEMO.read_text(encoding="utf-8")
    tree = ast.parse(source)
    main = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == "main")
    return source, main


def _calls(node, name):
    return [n for n in ast.walk(node)
            if isinstance(n, ast.Call) and getattr(n.func, "id", None) == name]


#: The road-only branch is shared with the junction mode (same isolated perception stack).
ROAD_ONLY_TESTS = {
    "road_only",
    "road_only or junction",
    "road_only or junction or vision_navigation",
}


def _walk_ifs(node):
    """Every If node in the function, including nested elif chains."""
    return [n for n in ast.walk(node) if isinstance(n, ast.If)]


def _road_only_if(source, main):
    """The isolated perception branch (integration disabled)."""
    for statement in _walk_ifs(main):
        if (ast.get_source_segment(source, statement.test) in ROAD_ONLY_TESTS
                and _calls(statement, "build_road_only_perception")):
            return statement
    raise AssertionError("perception road-only branch not found")


def test_the_full_perception_stack_is_built_only_on_the_legacy_path():
    source, main = _main_tree()
    branch = _road_only_if(source, main)
    assert _calls(branch.body[0], "build_a2_perception") == []
    assert sum(len(_calls(s, "build_a2_perception")) for s in branch.orelse) == 1


def test_the_road_only_branch_never_acquires_the_lidar():
    source, main = _main_tree()
    isolated = [s for s in _walk_ifs(main)
                if ast.get_source_segment(source, s.test) in ROAD_ONLY_TESTS
                and any(isinstance(x, ast.Assign)
                        and getattr(x.targets[0], "id", None) == "lidar_device"
                        and isinstance(x.value, ast.Constant) and x.value.value is None
                        for x in s.body)]
    assert isolated, "LiDAR road-only branch not found"
    branch = isolated[0]
    assert not any("getDevice" in (ast.get_source_segment(source, x) or "")
                   for x in branch.body)


def test_the_lidar_is_acquired_only_through_the_explicit_integration_switch():
    """The isolation branch stays default; the switch is the only way to get a scan."""
    source, main = _main_tree()
    switch = [s for s in _walk_ifs(main)
              if ast.get_source_segment(source, s.test) == "integration.lidar"]
    assert switch, "explicit LiDAR switch not found"
    assert any("getDevice" in (ast.get_source_segment(source, x) or "")
               for x in switch[0].body)
    # The switch must raise instead of silently continuing without the device.
    assert any("is not present in this world"
               in (ast.get_source_segment(source, x) or "") for x in ast.walk(switch[0]))


def test_the_road_only_branch_does_not_read_the_traffic_sign_classifier():
    """No attribute of the traffic-sign pipeline or its classifier is read in road-only mode."""
    source, main = _main_tree()
    diagnostic = next(s for s in main.body if isinstance(s, ast.If)
                      and ast.get_source_segment(source, s.test) in ROAD_ONLY_TESTS
                      and any("production_perception_initialized"
                              in (ast.get_source_segment(source, x) or "")
                              for x in s.orelse))
    accessed = {node.attr for node in ast.walk(diagnostic.body[0])
                if isinstance(node, ast.Attribute)}
    names = {node.id for node in ast.walk(diagnostic.body[0]) if isinstance(node, ast.Name)}
    # The isolated branch may ask whether the optional branch exists (it is None
    # on the road-only pipeline), but it must never reach into a classifier or
    # its recogniser: those objects are not constructed in this mode.
    assert "sign_classifier" not in names
    assert "recognizer" not in accessed and "classifier" not in accessed
    source_text = ast.get_source_segment(source, diagnostic.body[0]) or ""
    assert ".traffic_sign_pipeline.recognizer" not in source_text
    assert ".traffic_sign_pipeline.process" not in source_text


def test_the_mode_is_refused_when_combined_with_navigation():
    """The refusal is behaviour of the shared decision, and the demo calls that decision."""
    decision = cfg.resolve_run_mode(["x", cfg.MODE_ARGUMENT, cfg.NAVIGATION_ARGUMENT],
                                    {cfg.AUTHORISATION_ENV: "1"})
    assert decision["error"] is not None and "mutually exclusive" in decision["error"]
    source = DEMO.read_text(encoding="utf-8")
    assert "resolve_run_mode(sys.argv[1:])" in source
    assert 'raise RuntimeError(run_mode["error"])' in source


def test_road_only_applies_the_boundary_in_the_planner_not_after_the_controller():
    """The demo must not rebuild the path and call the controller a second time."""
    source = DEMO.read_text(encoding="utf-8")
    assert "boundary_command" not in source
    _, main = _main_tree()
    hook_branch = next(s for s in main.body if isinstance(s, ast.If)
                       and ast.get_source_segment(source, s.test) in ROAD_ONLY_TESTS
                       and any(isinstance(x, ast.Assign)
                               and getattr(x.targets[0], "id", None) == "control_hook"
                               for x in s.body))
    assignment = next(x for x in hook_branch.body if isinstance(x, ast.Assign)
                      and getattr(x.targets[0], "id", None) == "control_hook")
    assert isinstance(assignment.value, ast.Constant) and assignment.value.value is None


def test_the_demo_logs_the_planner_target_the_cap_and_the_final_target():
    source = DEMO.read_text(encoding="utf-8")
    for field in ("planner_target=", "boundary_cap=", "final_target=", "reason="):
        assert field in source, field
    assert "last_road_only_boundary" in source
    # The old ambiguous name must not be presented as the control target.
    assert "stop_speed=" not in source
