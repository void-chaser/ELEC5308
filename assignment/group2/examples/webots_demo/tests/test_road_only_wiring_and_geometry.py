"""Object-level checks for the road-only wiring and the observation-time geometry.

These tests build the planner the way the demo does and read the real PlannedPath and
ControlCommand. They do not start Webots. The planner keyword arguments are read from the
demo's BasicPlanner call, so the tests use the same call the demo makes, not a copy of it.
"""

from __future__ import annotations

import ast
import itertools
import math
import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
DEMO = CONTROLLER_DIR / "group2_demo.py"
for _path in (CONTROLLER_DIR,):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import group2_demo as demo
import road_only_config as cfg

from group2_autonomy.control.basic_controller import BasicController
from group2_autonomy.core import LaneResult, NavigationGoal, PerceptionResult, VehicleState
from group2_autonomy.planning.basic_planner import BasicPlanner

# ---------------------------------------------------------------------------
# The demo's planner call, read from the source
# ---------------------------------------------------------------------------


def _demo_planner_call_keywords():
    """Named keyword arguments and the star-unpacked expressions of the demo's BasicPlanner call."""
    source = DEMO.read_text(encoding="utf-8")
    tree = ast.parse(source)
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
    call = next(n for n in ast.walk(main)
                if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "BasicPlanner")
    named = {}
    for keyword in call.keywords:
        if keyword.arg is not None:
            named[keyword.arg] = ast.get_source_segment(source, keyword.value)
    star = [ast.get_source_segment(source, k.value) for k in call.keywords if k.arg is None]
    return named, star


def _constant_value(expression: str, mode_values: dict):
    """Evaluate one demo keyword value: a demo constant, an expression on the demo module, or a literal."""
    if expression in mode_values:
        return mode_values[expression]
    if expression in ("True", "False", "None"):
        return {"True": True, "False": False, "None": None}[expression]
    try:
        return ast.literal_eval(expression)
    except (ValueError, SyntaxError):
        return getattr(demo, expression)


def build_demo_planner(road_only: bool, *, with_boundary: bool = True):
    """Build the planner exactly as the demo does for the chosen mode."""
    named, star = _demo_planner_call_keywords()
    settings = cfg.planner_settings(road_only, demo.MAX_PERCEPTION_AGE_S)
    mode_values = {
        "navigation_enabled": False,
        "planner_perception_age_s": settings["perception_age_s"],
        "road_only": road_only,
    }
    kwargs = {}
    for name, expression in named.items():
        if name == "max_perception_age_s":
            kwargs[name] = settings["perception_age_s"]
        elif name == "prefer_navigation_route":
            kwargs[name] = False
        else:
            kwargs[name] = _constant_value(expression, mode_values)
    for expression in star:
        if expression == "planner_road_only_options":
            options = dict(settings["road_only_options"])
            if not with_boundary:
                options.pop("road_only_boundary_cap_fn", None)
            kwargs.update(options)
    return BasicPlanner(**kwargs)


def _behaviour_planner():
    """The demo's road-only planner WITHOUT the test-end boundary.

    The behaviour tests below drive synthetic states at y=0, which is past the test end in
    world coordinates. The boundary itself is covered by the drive-config tests and by
    test_road_only_mode_enables_road_only_vision_on_the_real_planner, which keeps it wired.
    """
    return build_demo_planner(road_only=True, with_boundary=False)


# ---------------------------------------------------------------------------
# Helpers for the centreline and the vehicle
# ---------------------------------------------------------------------------


def _lane(points, confidence=0.95):
    return LaneResult(centreline=tuple(points), confidence=confidence,
                      lateral_offset_m=0.0, heading_error_rad=0.0)


def _straight(offset=0.0, count=11, step=2.0):
    return tuple((index * step, offset) for index in range(count))


def _state(t, x=0.0, y=0.0, heading=0.0, speed=5.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=heading,
                        yaw_rate_rad_s=0.0, timestamp=t)


def _perception(t, lane):
    return PerceptionResult(timestamp=t, lane_result=lane, segmentation_result=None, detections=())


def _warm(planner, count=8):
    """Eight fresh observations, the vehicle moving 0.1 m per step, so recovery is complete."""
    for index in range(count):
        t = round(0.1 * index, 6)
        planner.plan(_state(t, x=0.1 * index), _perception(t, _lane(_straight())))
    return round(0.1 * (count - 1), 6)


# ---------------------------------------------------------------------------
# 1. Mode selection reaches the real planner
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("argv, environ, road_only, navigation, error", [
    ([], {}, False, False, None),
    (["x", cfg.MODE_ARGUMENT], {}, True, False, "needs"),
    (["x", cfg.MODE_ARGUMENT], {cfg.AUTHORISATION_ENV: "1"}, True, False, None),
    (["x", cfg.NAVIGATION_ARGUMENT], {}, False, True, None),
    (["x", cfg.MODE_ARGUMENT, cfg.NAVIGATION_ARGUMENT], {cfg.AUTHORISATION_ENV: "1"}, True, False,
     "mutually exclusive"),
])
def test_run_mode_decision(argv, environ, road_only, navigation, error):
    decision = cfg.resolve_run_mode(argv, environ)
    assert decision["road_only"] is road_only
    assert decision["navigation_enabled"] is navigation
    if error is None:
        assert decision["error"] is None
    else:
        assert decision["error"] is not None and error in decision["error"]


def test_road_only_mode_enables_road_only_vision_on_the_real_planner():
    planner = build_demo_planner(road_only=True)
    assert planner.road_only_vision is True
    assert planner.max_perception_age_s == pytest.approx(cfg.ROAD_ONLY_MAX_AGE_S)
    assert planner.road_only_max_age_s == pytest.approx(cfg.ROAD_ONLY_MAX_AGE_S)
    assert planner.road_only_stop_decel_mps2 == pytest.approx(cfg.COMFORT_DECEL_MPS2)
    assert planner.road_only_control_delay_s == pytest.approx(cfg.CONTROL_DELAY_S)
    assert planner.road_only_stop_margin_m == pytest.approx(cfg.STOP_MARGIN_M)
    # The test-end boundary is applied by this planner, not after the controller.
    assert planner.road_only_boundary_cap_fn is not None


def test_legacy_mode_keeps_its_perception_age_and_is_not_switched():
    planner = build_demo_planner(road_only=False)
    assert planner.road_only_vision is False
    assert planner.max_perception_age_s == pytest.approx(demo.MAX_PERCEPTION_AGE_S)
    assert planner.road_only_boundary_cap_fn is None


def test_legacy_planner_matches_the_planner_defaults_for_the_road_only_fields():
    legacy = build_demo_planner(road_only=False)
    defaults = BasicPlanner()
    assert legacy.road_only_vision == defaults.road_only_vision
    assert legacy.road_only_stop_decel_mps2 == defaults.road_only_stop_decel_mps2
    assert legacy.road_only_max_age_s == defaults.road_only_max_age_s


def test_the_logged_perception_age_is_the_age_the_planner_uses():
    for road_only in (True, False):
        settings = cfg.planner_settings(road_only, demo.MAX_PERCEPTION_AGE_S)
        planner = build_demo_planner(road_only)
        assert settings["perception_age_s"] == pytest.approx(planner.max_perception_age_s)


# ---------------------------------------------------------------------------
# 2. Wrong geometry, stale perception, map and legacy behaviour on the real outputs
# ---------------------------------------------------------------------------


def test_reversed_centreline_is_refused_and_brakes_on_the_real_outputs():
    planner = _behaviour_planner()
    controller = BasicController()
    reversed_line = ((0.0, 0.0), (10.0, 0.0), (5.0, 0.0), (20.0, 0.0))
    path = None
    for index in range(8):
        t = 0.1 * index
        path = planner.plan(_state(t, x=0.0), _perception(t, _lane(reversed_line)))
    assert planner.last_road_only_validity == "backtracking"
    assert path.waypoints == ()
    assert path.emergency_stop is False
    command = controller.compute(_state(0.7), path)
    assert command.throttle == pytest.approx(0.0)


def test_stale_perception_stops_on_the_real_outputs():
    planner = _behaviour_planner()
    stamp = _warm(planner)
    # Age 0.9 s is far beyond the 0.2 s road-only limit, so the perception is stale.
    path = planner.plan(_state(stamp + 0.9, x=0.7), _perception(stamp, _lane(_straight())))
    assert path.waypoints == ()
    assert path.emergency_stop is True
    assert path.target_speed_mps == pytest.approx(0.0)


def test_a_map_route_cannot_replace_an_invalid_vision_path_in_road_only_mode():
    planner = _behaviour_planner()
    goal = NavigationGoal(position=(0.0, 0.0), waypoints=((1.0, 0.0), (2.0, 0.0), (3.0, 0.0)))
    path = None
    for index in range(8):
        t = 0.1 * index
        path = planner.plan(_state(t, x=0.0), _perception(t, _lane(((0.0, 0.0), (10.0, 0.0), (5.0, 0.0)))),
                            goal)
    assert planner.last_path_source != "navigation_waypoints"
    assert all(point not in goal.waypoints for point in path.waypoints)


def test_legacy_mode_still_uses_the_navigation_route_when_vision_is_invalid():
    """The legacy path is not switched: with a usable goal and no vision, the goal is still used."""
    planner = build_demo_planner(road_only=False)
    goal = NavigationGoal(position=(0.0, 0.0), waypoints=((1.0, 0.0), (2.0, 0.0), (3.0, 0.0)))
    planner.plan(_state(0.0), _perception(0.0, None), goal)
    assert planner.last_path_source == "navigation_waypoints"


# ---------------------------------------------------------------------------
# 3. Observation-time geometry on the real PlannedPath and ControlCommand
# ---------------------------------------------------------------------------


def test_fixed_world_end_stays_put_while_the_local_end_shrinks_with_advance():
    planner = _behaviour_planner()
    stamp = _warm(planner)
    anchor_end = planner._road_only_last_valid_world[-1]
    locals_ = []
    for x, t in ((1.0, stamp + 0.05), (1.5, stamp + 0.10), (2.0, stamp + 0.15)):
        path = planner.plan(_state(t, x=x), _perception(stamp, _lane(_straight())))
        locals_.append(path.waypoints[-1][0])
    assert planner._road_only_last_valid_world[-1] == pytest.approx(anchor_end)
    assert locals_ == pytest.approx([19.7, 19.2, 18.7])


def test_heading_change_gives_a_lateral_component_in_the_real_path():
    planner = _behaviour_planner()
    stamp = _warm(planner)
    heading = 0.1
    path = planner.plan(_state(stamp + 0.05, x=0.7, heading=heading), _perception(stamp, _lane(_straight())))
    world_end = planner._road_only_last_valid_world[-1]
    dx, dy = world_end[0] - 0.7, world_end[1] - 0.0
    expected_x = math.cos(heading) * dx + math.sin(heading) * dy
    expected_y = -math.sin(heading) * dx + math.cos(heading) * dy
    end = path.waypoints[-1]
    assert end[0] == pytest.approx(expected_x, abs=1e-6)
    assert end[1] == pytest.approx(expected_y, abs=1e-6)
    assert end[1] < -1.0  # the fixed point lies to the vehicle's right after a left turn


def test_new_observation_updates_the_geometry_it_is_expressed_in():
    planner = _behaviour_planner()
    stamp = _warm(planner)
    path = planner.plan(_state(stamp + 0.1, x=0.8), _perception(stamp + 0.1, _lane(_straight(0.4))))
    assert planner._road_only_anchor_stamp == pytest.approx(stamp + 0.1)
    assert path.waypoints[0][1] == pytest.approx(0.4, abs=1e-9)


def test_reused_frame_does_not_refresh_the_recovery_or_the_stop_budget():
    """Repeated copies of a valid frame keep the recovery streak exactly and never extend the
    stop budget. A lost frame resets recovery; the budget is then not refreshed by repeats."""
    planner = _behaviour_planner()
    stamp = _warm(planner)
    streak = planner._road_only_streak
    budgets = []
    for index, x in enumerate((1.0, 2.0, 3.0)):
        planner.plan(_state(stamp + 0.05 + 0.01 * index, x=x), _perception(stamp, _lane(_straight())))
        assert planner._road_only_streak == streak
        assert planner.last_path_source == "ego_corridor"
        budgets.append(planner.last_road_only_stop["usable_forward_m"])
    # The budget is the arc length of the discrete centreline ahead of the vehicle. The fixed
    # world points are 2 m apart, so the arc steps in 2 m units and can stay equal between
    # cycles; it never grows on repeats. The values are the measured geometry, not a model.
    assert budgets == pytest.approx([18.0, 18.0, 16.0])
    assert all(later <= earlier + 1e-9 for earlier, later in itertools.pairwise(budgets))
    # A lost frame is not a repeat of a valid one: it stops the recovery run.
    planner.plan(_state(stamp + 0.06, x=3.5), _perception(stamp, None))
    assert planner._road_only_streak == 0
    assert planner._road_only_lost is True


def test_short_remaining_geometry_is_a_controlled_stop_not_normal_following():
    """Past the usable length, normal following is refused. The planner brakes along the last
    valid geometry: the path is the remaining stop geometry, not the observation's centreline,
    and the speed is reduced from the cruise target, with no emergency stop."""
    planner = _behaviour_planner()
    stamp = _warm(planner)
    path = planner.plan(_state(stamp + 0.05, x=15.0), _perception(stamp, _lane(_straight())))
    assert planner.last_path_source == "none"
    assert planner.last_road_only_stop["vision_valid"] is False
    assert planner.last_road_only_stop["usable_forward_m"] < planner.road_only_min_forward_m
    assert path.emergency_stop is False
    # The remaining path (about 4 m) cannot cover the 3.6775 m front extent plus
    # the 2 m margin, so the body-clear contract makes the stop target zero; the
    # point of this test is that normal following is refused, not that a positive
    # creep target is produced on an impossible path.
    assert 0.0 <= path.target_speed_mps < planner.cruise_speed_mps
    # The stop geometry is the remaining ahead-part of the fixed geometry, not the 20 m centreline.
    assert path.waypoints[-1][0] < 6.0


def test_the_real_controller_brakes_when_the_road_only_stop_is_commanded():
    planner = _behaviour_planner()
    controller = BasicController()
    stamp = _warm(planner)
    state = _state(stamp + 0.9, x=0.7, speed=5.0)
    path = planner.plan(state, _perception(stamp, None))
    command = controller.compute(state, path)
    assert command.throttle == pytest.approx(0.0)
    assert command.brake > 0.0


def test_advancing_on_a_reused_frame_never_increases_target_or_throttle():
    """A real ControlCommand check: as the vehicle advances on the same observation, the target
    speed and the throttle do not increase. The stop budget shrinks, so the command must not
    push harder."""
    planner = _behaviour_planner()
    controller = BasicController()
    stamp = _warm(planner)
    targets, throttles = [], []
    for x in (0.7, 1.7, 2.7):
        state = _state(stamp + 0.05, x=x, heading=0.0, speed=5.0)
        path = planner.plan(state, _perception(stamp, _lane(_straight())))
        command = controller.compute(state, path)
        targets.append(path.target_speed_mps)
        throttles.append(command.throttle)
    assert all(later <= earlier + 1e-9 for earlier, later in itertools.pairwise(targets))
    assert all(later <= earlier + 1e-9 for earlier, later in itertools.pairwise(throttles))


def test_heading_change_steers_back_towards_the_fixed_geometry_on_the_real_command():
    """A left-turned heading puts the fixed geometry to the vehicle's right. The real controller
    must steer right (negative steering), the sign of the lateral component."""
    planner = _behaviour_planner()
    controller = BasicController()
    stamp = _warm(planner)
    state = _state(stamp + 0.05, x=0.7, heading=0.1, speed=5.0)
    path = planner.plan(state, _perception(stamp, _lane(_straight())))
    command = controller.compute(state, path)
    lateral = path.waypoints[-1][1]
    assert lateral < -1.0
    assert command.steering < 0.0
