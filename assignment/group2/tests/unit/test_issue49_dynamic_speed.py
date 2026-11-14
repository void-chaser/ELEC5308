"""Dynamic road-limit semantics: fresh-only observations, confirmation, reset, caps."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from group2_autonomy.core import LaneResult, PerceptionResult, TrafficCondition, VehicleState
from group2_autonomy.planning.basic_planner import BasicPlanner

CONTROLLER_DIR = (Path(__file__).resolve().parents[2]
                  / "examples/webots_demo/controllers/group2_demo")
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import junction_config
import junction_policy


def _lane() -> LaneResult:
    return LaneResult(
        centreline=((0.0, 0.0), (20.0, 0.0), (40.0, 0.0), (60.0, 0.0)),
        confidence=0.9,
    )


def _state(timestamp: float, speed_mps: float = 2.0) -> VehicleState:
    return VehicleState(
        speed_mps=speed_mps,
        position=(0.0, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def _limit(state: str, *, fresh: bool = True, confidence: float = 0.95,
           distance_m: float | None = 30.0,
           track_id: int | None = None) -> TrafficCondition:
    return TrafficCondition(
        condition_type="speed_limit",
        state=state,
        confidence=confidence,
        distance_m=distance_m,
        is_fresh=fresh,
        observed_at=1.0,
        sign_track_id=track_id,
    )


def _perception(timestamp: float, *conditions: TrafficCondition,
               fresh: bool = True) -> PerceptionResult:
    return PerceptionResult(
        timestamp=timestamp,
        lane_result=_lane(),
        traffic_conditions=tuple(conditions),
        is_fresh=fresh,
    )


def _planner(**kwargs) -> BasicPlanner:
    options = {
        "cruise_speed_mps": 25.0,
        "road_only_vision": True,
        "max_perception_age_s": 0.2,
        "front_overhang_m": 3.6775,
    }
    options.update(kwargs)
    return BasicPlanner(**options)


def test_confirmed_speed_limit_is_a_road_limit_in_mps() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("50")))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert planner.last_speed_limit_sources["active_road_speed_limit_kmh"] == 50


def test_non_fresh_observation_cannot_set_or_raise_the_limit() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("30")))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    # A reused camera result keeps its old timestamp and can never confirm a raise.
    for stamp in (1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7):
        planner.plan(_state(stamp), _perception(stamp, _limit("80", fresh=False)))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    assert planner._pending_speed_limit_mps is None


def test_a_raise_is_confirmed_only_after_the_declared_hold() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("30")))
    planner.plan(_state(1.1), _perception(1.1, _limit("60")))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    assert planner._pending_speed_limit_mps == pytest.approx(60.0 / 3.6)
    planner.plan(_state(1.5), _perception(1.5, _limit("60")))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    planner.plan(_state(1.7), _perception(1.7, _limit("60")))
    assert planner._active_speed_limit_mps == pytest.approx(60.0 / 3.6)


def test_reused_frames_between_camera_frames_do_not_cancel_a_raise() -> None:
    # The control loop is faster than the camera.  A reused result must not reset the
    # confirmation timer, or no raise could ever complete between two fresh frames.
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("30")))
    planner.plan(_state(1.1), _perception(1.1, _limit("80")))
    assert planner._pending_speed_limit_mps == pytest.approx(80.0 / 3.6)
    for stamp in (1.2, 1.3, 1.4, 1.5):
        planner.plan(_state(stamp), _perception(stamp, _limit("80", fresh=False),
                                                fresh=False))
        assert planner._pending_speed_limit_mps == pytest.approx(80.0 / 3.6)
        assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    planner.plan(_state(1.6), _perception(1.6, _limit("80")))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)


def test_a_fresh_frame_without_the_sign_cancels_the_pending_raise() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("30")))
    planner.plan(_state(1.1), _perception(1.1, _limit("60")))
    assert planner._pending_speed_limit_mps is not None
    planner.plan(_state(1.2), _perception(1.2))
    assert planner._pending_speed_limit_mps is None
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def test_a_lower_limit_takes_effect_immediately() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=2.0)
    planner.plan(_state(1.0), _perception(1.0, _limit("80")))
    planner.plan(_state(1.1), _perception(1.1, _limit("30")))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def test_the_most_restrictive_same_frame_limit_wins() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(
        1.0, _limit("80"), _limit("60"), _limit("30")))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)


def _drive(planner, samples):
    """Drive a list of (t, condition) cycles and return the planner."""
    for timestamp, condition in samples:
        planner.plan(_state(timestamp), _perception(timestamp, condition))
    return planner


def test_a_sign_that_flips_between_60_and_80_cannot_raise_the_limit() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    flips = [("60", 26), ("80", 25), ("60", 24), ("80", 23), ("60", 22),
             ("80", 21), ("60", 20), ("80", 19)]
    _drive(planner, [(1.1 + index * 0.1, _limit(label, track_id=1,
                                                distance_m=distance, confidence=0.9))
                     for index, (label, distance) in enumerate(flips)])
    # The sign leaves the view; its whole history is now known.
    planner.plan(_state(3.0), _perception(3.0))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert planner._speed_limit_tracks[1]["blocked"] is True
    assert planner._speed_limit_tracks[1]["settled"] is True
    assert planner._pending_speed_limit_mps is None


def test_an_unambiguous_high_confidence_sign_can_raise_the_limit() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    samples = [(1.5, _limit("80", track_id=2, distance_m=25, confidence=0.9)),
               (1.7, _limit("80", track_id=2, distance_m=20, confidence=0.9)),
               (1.9, _limit("80", track_id=2, distance_m=15, confidence=0.9)),
               (2.1, _limit("80", track_id=2, distance_m=12, confidence=0.9)),
               (2.3, _limit("80", track_id=2, distance_m=10, confidence=0.9))]
    _drive(planner, samples)
    # Not raised while the sign is still being observed...
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    # ...and raised once the sign has left the view (last seen 2.3 s).
    planner.plan(_state(3.4), _perception(3.4))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)
    assert planner._speed_limit_tracks[2]["labels"] == {"80"}
    assert planner._speed_limit_tracks[2]["settled"] is True


def test_a_low_confidence_high_reading_cannot_raise() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    _drive(planner, [(1.1 + index * 0.1,
                      _limit("80", track_id=3, distance_m=25 - 3 * index,
                             confidence=0.70))
                     for index in range(8)])
    planner.plan(_state(3.0), _perception(3.0))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert planner._pending_speed_limit_mps is None


def test_one_distance_is_not_enough_for_a_raise() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    _drive(planner, [(1.1 + index * 0.1,
                      _limit("80", track_id=4, distance_m=20, confidence=0.9))
                     for index in range(8)])
    planner.plan(_state(3.0), _perception(3.0))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)


def test_reused_frames_add_no_span_and_do_not_prevent_the_settle() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    planner.plan(_state(1.5), _perception(1.5, _limit("80", track_id=5, distance_m=25,
                                                      confidence=0.9)))
    planner.plan(_state(1.7), _perception(1.7, _limit("80", track_id=5, distance_m=20,
                                                      confidence=0.9)))
    span_before = list(planner._speed_limit_tracks[5]["spans"]["80"])
    assert span_before[1] - span_before[0] == pytest.approx(5.0)
    for stamp in (1.8, 1.9):
        planner.plan(_state(stamp), _perception(stamp, _limit("80", track_id=5,
                                                              distance_m=10,
                                                              confidence=0.9,
                                                              fresh=False),
                                                fresh=False))
    # Reused frames neither extend the evidence nor count as the sign leaving.
    assert planner._speed_limit_tracks[5]["spans"]["80"] == span_before
    assert planner._speed_limit_tracks[5]["last_seen_s"] == pytest.approx(1.7)
    planner.plan(_state(2.8), _perception(2.8))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)


def test_a_new_sign_can_still_raise_after_an_ambiguous_one() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    planner.plan(_state(1.2), _perception(1.2, _limit("60", track_id=1, distance_m=28,
                                                      confidence=0.9)))
    planner.plan(_state(1.4), _perception(1.4, _limit("80", track_id=1, distance_m=26,
                                                      confidence=0.9)))
    assert planner._speed_limit_tracks[1]["blocked"] is True
    _drive(planner, [(1.6, _limit("80", track_id=6, distance_m=24, confidence=0.9)),
                     (1.8, _limit("80", track_id=6, distance_m=19, confidence=0.9)),
                     (2.0, _limit("80", track_id=6, distance_m=15, confidence=0.9)),
                     (2.4, _limit("80", track_id=6, distance_m=12, confidence=0.9))])
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    planner.plan(_state(3.5), _perception(3.5))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)


def test_an_ambiguous_sign_can_still_lower_the_limit_immediately() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("80", track_id=1, distance_m=30)))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)
    planner.plan(_state(1.2), _perception(1.2, _limit("60", track_id=1, distance_m=28)))
    planner.plan(_state(1.4), _perception(1.4, _limit("80", track_id=1, distance_m=26)))
    assert planner._speed_limit_tracks[1]["blocked"] is True
    planner.plan(_state(1.6), _perception(1.6, _limit("50", track_id=1, distance_m=24)))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)


def test_a_settled_high_sign_cannot_raise_after_a_later_lower_sign() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("80", track_id=1, distance_m=25,
                                                      confidence=0.9)))
    planner.plan(_state(1.2), _perception(1.2, _limit("80", track_id=1, distance_m=20,
                                                      confidence=0.9)))
    # A different, later 30 sign lowers the road limit before the 80 settles.
    planner.plan(_state(1.4), _perception(1.4, _limit("30", track_id=2, distance_m=15)))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    planner.plan(_state(2.4), _perception(2.4))
    assert planner._active_speed_limit_mps == pytest.approx(30.0 / 3.6)
    assert planner._speed_limit_tracks[1]["settled"] is True


def test_a_clean_sign_raises_only_after_it_leaves_the_view() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    for index, distance in enumerate((24.0, 19.0, 14.0, 9.0)):
        stamp = 1.2 + index * 0.2
        planner.plan(_state(stamp), _perception(stamp, _limit("80", track_id=2,
                                                              distance_m=distance,
                                                              confidence=0.9)))
        assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    planner.plan(_state(3.0), _perception(3.0))
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)


def test_reset_clears_the_per_sign_evidence() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("50", track_id=1, distance_m=30)))
    assert 1 in planner._speed_limit_tracks
    planner.reset_speed_limit_state()
    assert planner._speed_limit_tracks == {}


def test_the_tracker_assigns_a_stable_sign_identity() -> None:
    from group2_autonomy.perception.sign_tracking import TrafficSignTracker

    tracker = TrafficSignTracker()
    outputs = []
    for offset in range(4):
        condition = TrafficCondition(
            condition_type="speed_limit", state="60", confidence=0.9,
            distance_m=20.0 - offset, bounding_box=(100.0, 100.0, 140.0, 140.0),
            observed_at=1.0 + offset * 0.1, is_fresh=True)
        outputs.append(tracker.update((condition,))[0])
    assert {item.sign_track_id for item in outputs} == {0}
    assert outputs[-1].state == "60"


def test_the_confirmed_limit_survives_the_sign_leaving_the_view() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("50")))
    for stamp in (1.1, 1.2, 1.3):
        planner.plan(_state(stamp), _perception(stamp))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)


def test_a_stale_perception_cycle_retains_the_limit_but_stops_the_car() -> None:
    planner = _planner()
    planner.plan(_state(1.0), _perception(1.0, _limit("50")))
    path = planner.plan(_state(5.0), _perception(1.0, _limit("50")))
    assert planner._active_speed_limit_mps == pytest.approx(50.0 / 3.6)
    assert path.target_speed_mps == 0.0


def test_reset_forgets_a_limit_from_the_previous_task() -> None:
    planner = _planner(speed_limit_increase_confirmation_s=0.5)
    planner.plan(_state(1.0), _perception(1.0, _limit("30")))
    planner.plan(_state(1.1), _perception(1.1, _limit("60")))
    assert planner._pending_speed_limit_mps is not None
    planner.reset_speed_limit_state()
    assert planner._active_speed_limit_mps is None
    assert planner._pending_speed_limit_mps is None
    assert planner._speed_limit_observations == []


def test_a_stop_sign_target_stays_zero_even_with_a_matching_speed_limit() -> None:
    planner = _planner()
    condition = TrafficCondition(
        condition_type="stop_sign", state="active", confidence=0.95, distance_m=4.0)
    path = planner.plan(_state(1.0), _perception(1.0, _limit("80"), condition))
    assert path.target_speed_mps == 0.0
    assert planner.last_speed_limit_sources["stop_sign_latched"] is True
    # A STOP always overrides a raise: the limit may still be learned, but no motion.
    assert planner._active_speed_limit_mps == pytest.approx(80.0 / 3.6)


def test_the_clean_route_end_curve_is_geometric_not_the_test_ceiling() -> None:
    far_dynamic = junction_config.speed_cap_for_front_remaining(600.0, ceiling_mps=None)
    far_capped = junction_config.speed_cap_for_front_remaining(600.0)
    assert far_dynamic > 5.0 + 1e-9
    assert far_dynamic == pytest.approx(
        junction_config.ABSOLUTE_SPEED_CEILING_MPS, abs=1e-6)
    assert far_capped == pytest.approx(junction_config.ROAD_SPEED_CAP_MPS)
    # Close to the route end both modes obey the same stopping curve.
    near_dynamic = junction_config.speed_cap_for_front_remaining(10.0, ceiling_mps=None)
    near_capped = junction_config.speed_cap_for_front_remaining(10.0)
    assert near_dynamic == pytest.approx(near_capped)
    assert near_dynamic < 5.0


def _boundary_policy(road_speed_cap_mps):
    lane = ((0.0, 0.0), (10.0, 0.0))
    plan = SimpleNamespace(
        segments=[SimpleNamespace(entry_lane_id="A:F0", exit_lane_id="B:F0")],
        goal_station_m=600.0,
        route_epoch=1,
        route_id="test",
    )
    policy = junction_policy.JunctionDrivePolicy(
        plan, {"A:F0": lane, "B:F0": lane},
        road_speed_cap_mps=road_speed_cap_mps)
    policy._project = lambda state: {"station_m": 0.0}
    return policy


def test_policy_boundary_is_clear_far_from_the_route_end_in_dynamic_mode() -> None:
    dynamic = _boundary_policy(None).boundary_cap(_state(1.0), 12.0)
    capped = _boundary_policy(5.0).boundary_cap(_state(1.0), 12.0)
    assert dynamic["road_speed_cap_mps"] is None
    assert dynamic["cap_mps"] > 5.0
    assert dynamic["reason"] == "route_end_clear"
    assert capped["cap_mps"] == pytest.approx(5.0)
    assert capped["reason"] == "route_end_curve"
    # A boundary only lowers a target: a slower planner target survives unchanged.
    assert dynamic["cap_mps"] > 12.0


def test_an_invalid_speed_cap_is_refused() -> None:
    lane = ((0.0, 0.0), (10.0, 0.0))
    plan = SimpleNamespace(
        segments=[SimpleNamespace(entry_lane_id="A:F0", exit_lane_id="B:F0")],
        goal_station_m=600.0, route_epoch=1, route_id="test")
    with pytest.raises(junction_policy.JunctionPolicyError):
        junction_policy.JunctionDrivePolicy(
            plan, {"A:F0": lane, "B:F0": lane}, road_speed_cap_mps=float("nan"))
