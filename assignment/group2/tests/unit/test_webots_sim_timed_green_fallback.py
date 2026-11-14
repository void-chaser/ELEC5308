"""Opt-in Webots signal schedule fallback must never be a rolling green shortcut."""

import math
from types import SimpleNamespace

from examples.webots_demo.controllers.group2_demo.sim_timed_green_fallback import (
    SimTimedGreenFallback,
)
from examples.webots_demo.controllers.group2_demo.traffic_light_map import (
    CityTrafficLightMatcher,
)

from group2_autonomy.core import PerceptionResult, TrafficCondition, VehicleState


def _ego(site, t, distance=6.0, speed=0.0):
    sx, sy = site["stop"]
    hx, hy = site["heading"]
    return VehicleState(
        timestamp=t, position=(sx - distance * hx, sy - distance * hy),
        heading_rad=math.atan2(hy, hx), speed_mps=speed,
        yaw_rate_rad_s=0.0,
    )


class _Planner:
    front_overhang_m = 3.6775

    def __init__(self, state, site, distance=6.0):
        hx, hy = site["heading"]
        gap = distance - self.front_overhang_m
        self._red_light_world_position = (
            state.position[0] + gap * hx,
            state.position[1] + gap * hy,
        )
        self._red_light_heading = state.heading_rad
        self._red_light_signal_track_id = site["id"]
        self._red_light_candidate_id = None
        self.releases = 0

    def release_red_light_stop(self, *, same_signal_confirmed):
        if not same_signal_confirmed or self._red_light_world_position is None:
            return False
        self._red_light_world_position = None
        self.releases += 1
        return True


def _frame(t):
    return SimpleNamespace(timestamp=t)


def _result(t, *signals):
    return PerceptionResult(timestamp=t, traffic_conditions=signals)


def _apply(fallback, matcher, site, planner, t, speed=0.0, raw=None):
    state = _ego(site, t, speed=speed)
    if raw is None:
        raw = _result(t)
    return fallback.apply(state, _frame(t), raw, raw, planner, matcher)


def test_disabled_by_default_never_releases():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    state = _ego(site, 7.5)
    planner = _Planner(state, site)
    fallback = SimTimedGreenFallback()
    for i in range(20):
        _apply(fallback, matcher, site, planner, 7.5 + 0.1 * i)
    assert planner.releases == 0


def test_stopped_unseen_light_releases_in_scheduled_green_only():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    planner = _Planner(_ego(site, 7.3), site)
    fallback = SimTimedGreenFallback(enabled=True)
    # B2 east/west is GREEN for [7,12) seconds of each 14 s cycle.
    _apply(
        fallback, matcher, site, planner, 1.5,
        raw=_result(1.5, TrafficCondition(
            "traffic_light", "red", 0.9, distance_m=6.0,
            signal_track_id=site["id"], signal_map_verified=True,
        )),
    )
    for t in (7.3, 7.5, 7.75, 8.0):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 1


def test_red_yellow_and_rolling_car_never_release():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    for speed, times in (
        (0.0, [0.5, 1.5, 3.5, 5.5]),
        (1.2, [7.5, 8.0, 8.5, 9.0]),
    ):
        planner = _Planner(_ego(site, times[0], speed=speed), site)
        fallback = SimTimedGreenFallback(enabled=True)
        for t in times:
            _apply(fallback, matcher, site, planner, t, speed=speed)
        assert planner.releases == 0


def test_wrong_site_and_unlatched_never_release():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    planner = _Planner(_ego(site, 7.5), site)
    planner._red_light_signal_track_id = 1009
    fallback = SimTimedGreenFallback(enabled=True)
    for t in (7.5, 7.75, 8.0, 8.5):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 0


def test_insufficient_green_time_never_releases():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    planner = _Planner(_ego(site, 11.35), site)
    fallback = SimTimedGreenFallback(enabled=True)
    for t in (11.35, 11.6, 11.85, 11.95):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 0


def test_visible_lamp_no_longer_prevents_stopped_schedule_recovery():
    """A red cross-lamp in view cannot block the site-timed STOP fallback."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    state = _ego(site, 7.3)
    planner = _Planner(state, site)
    fallback = SimTimedGreenFallback(enabled=True)
    _apply(
        fallback, matcher, site, planner, 1.5,
        raw=_result(1.5, TrafficCondition(
            "traffic_light", "red", 0.9, distance_m=6.0,
            signal_track_id=site["id"], signal_map_verified=True,
        )),
    )
    for t in (7.3, 7.5, 7.75, 8.0):
        # Fake an ongoing RED detection even though the scheduled ego
        # approach is green. Vision does not override this opt-in simulator
        # fallback once a same-site latch is held and the vehicle stopped.
        raw = _result(t, TrafficCondition(
            "traffic_light", "red", 0.9,
            bounding_box=(0, 0, 1280, 720),
            signal_track_id=site["id"], signal_map_verified=True,
            distance_m=6.0,
        ))
        result = _apply(fallback, matcher, site, planner, t, raw=raw)
    assert planner.releases == 1
    assert result.traffic_conditions[0].state == "unknown"


def test_d4_site_schedule_records_all_intersection_phase_offsets():
    matcher = CityTrafficLightMatcher.from_file()
    fallback = SimTimedGreenFallback(enabled=True)
    site = next(s for s in matcher.sites if s["name"] == "TL_D4_S")
    phase = matcher.expected_approach_phase(_ego(site, 90.5))
    assert phase is not None
    assert phase["site"] == site["name"]
    schedule = fallback._phase_window(matcher, site, 90.5)
    assert schedule is not None
    assert schedule[0] == (phase["expected_colour"] == "green")
    assert len(fallback._site_schedule) == len(matcher.sites)
    assert site["id"] in fallback._site_schedule


def test_just_outside_stop_line_never_releases():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    planner = _Planner(_ego(site, 7.5, distance=14.0), site, distance=14.0)
    fallback = SimTimedGreenFallback(enabled=True)
    for t in (7.5, 7.8, 8.2, 8.5):
        state = _ego(site, t, distance=14.0)
        fallback.apply(state, _frame(t), _result(t), _result(t), planner, matcher)
    assert planner.releases == 0


def test_countdown_arms_while_moving_and_never_releases_during_red():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    fallback = SimTimedGreenFallback(enabled=True)
    planner = _Planner(_ego(site, 1.2), site)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=6.0,
        signal_track_id=site["id"], signal_map_verified=True,
    )
    _apply(fallback, matcher, site, planner, 1.2, speed=3.0,
           raw=_result(1.2, red))
    assert fallback._observed_since_s == 1.2
    for t in (2.0, 3.0, 4.0, 5.0, 6.5):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 0
    assert fallback._observed_since_s == 1.2
    for t in (7.5, 7.75, 8.0, 8.25):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 1


def test_yellow_arms_seven_second_countdown():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    fallback = SimTimedGreenFallback(enabled=True)
    planner = _Planner(_ego(site, 12.1), site)
    yellow = TrafficCondition(
        "traffic_light", "yellow", 0.9, distance_m=6.0,
        signal_track_id=site["id"], signal_map_verified=True,
    )
    _apply(fallback, matcher, site, planner, 12.1, speed=1.0,
           raw=_result(12.1, yellow))
    assert fallback._required_countdown_s == 7.0
    for t in (14.4, 15.0, 16.8, 18.0):
        _apply(fallback, matcher, site, planner, t)
    assert planner.releases == 0


def test_cached_red_latch_arms_countdown_when_detector_disappears():
    """D4: a same-site confirmed red latch can recover without fresh pixels."""
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_D4_S")
    t = 84.2
    planner = _Planner(_ego(site, t), site)
    planner._red_light_last_seen_s = t
    fallback = SimTimedGreenFallback(enabled=True)
    _apply(fallback, matcher, site, planner, t)
    assert fallback._observed_site_id == site["id"]
    assert fallback._observed_colour == "red_latch"
    assert fallback._required_countdown_s == 5.0
    assert fallback._observed_since_s == t


def test_countdown_not_reset_when_detector_leaves_view():
    matcher = CityTrafficLightMatcher.from_file()
    site = next(s for s in matcher.sites if s["name"] == "TL_B2_W")
    planner = _Planner(_ego(site, 1.3), site)
    fallback = SimTimedGreenFallback(enabled=True)
    red = TrafficCondition(
        "traffic_light", "red", 0.9, distance_m=6.0,
        signal_track_id=site["id"], signal_map_verified=True,
    )
    _apply(fallback, matcher, site, planner, 1.3, speed=3.0,
           raw=_result(1.3, red))
    for t in (2.0, 3.0, 4.0, 5.0):
        _apply(fallback, matcher, site, planner, t)
    assert fallback._observed_since_s == 1.3
    assert planner.releases == 0
