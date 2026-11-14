"""Webots-only configured LEFT turn skips only its own ordinary lamp."""

import math
from types import SimpleNamespace

from examples.webots_demo.controllers.group2_demo.sim_left_turn_signal_policy import (
    SimLeftTurnSignalPolicy,
)
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    CityTrafficLightMatcher,
)

from group2_autonomy.core import PerceptionResult, TrafficCondition, VehicleState


class Planner:
    _red_light_world_position = (0.0, 0.0)
    _red_light_signal_track_id = None
    _red_light_candidate_id = None

    def _clear_red_light_tracking(self):
        self._red_light_world_position = None


def _case(kind, enabled=True):
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    sx, sy = site["stop"]
    hx, hy = site["heading"]
    state = VehicleState(
        position=(sx-15*hx, sy-15*hy),
        heading_rad=math.atan2(hy, hx),
        speed_mps=2.0, timestamp=3.0, yaw_rate_rad_s=0.0,
    )
    instruction = SimpleNamespace(
        status="NAVIGATING", next_maneuver=kind,
        distance_to_maneuver_m=16.0, local_edges=(),
    )
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=15.0,
        signal_track_id=site["id"], signal_map_verified=True,
    )
    planner = Planner()
    planner._red_light_world_position = site["stop"]
    planner._red_light_signal_track_id = site["id"]
    result = PerceptionResult(timestamp=3.0, traffic_conditions=(red,))
    filtered = SimLeftTurnSignalPolicy(enabled=enabled).apply(
        state, result, instruction, planner, matcher
    )
    return filtered.traffic_conditions[0], planner


def test_allowed_left_disables_only_own_signal_stop():
    result, planner = _case("left")
    assert result.state == "unknown"
    assert planner._red_light_world_position is None


def test_right_and_straight_keep_red():
    for kind in ("right", "straight", "change_left"):
        result, planner = _case(kind)
        assert result.state == "red"
        assert planner._red_light_world_position is not None


def test_disabled_by_default_keeps_red():
    result, planner = _case("left", enabled=False)
    assert result.state == "red"
    assert planner._red_light_world_position is not None


def test_no_allowlist_junction_keeps_red(tmp_path):
    policy_file = tmp_path / "policy.json"
    policy_file.write_text('{"left_turn_signal_exempt_junctions": []}')
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    sx, sy = site["stop"]
    state = VehicleState(
        position=(sx-15.0, sy), heading_rad=0.0,
        speed_mps=0.0, timestamp=3.0, yaw_rate_rad_s=0.0,
    )
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=15.0,
        signal_track_id=site["id"], signal_map_verified=True,
    )
    result = PerceptionResult(timestamp=3.0, traffic_conditions=(red,))
    planner = Planner()
    planner._red_light_signal_track_id = site["id"]
    nav = SimpleNamespace(
        status="NAVIGATING", next_maneuver="left",
        distance_to_maneuver_m=17, local_edges=(),
    )
    observed = SimLeftTurnSignalPolicy(
        enabled=True, config_path=policy_file
    ).apply(state, result, nav, planner, matcher)
    assert observed.traffic_conditions[0].state == "red"
