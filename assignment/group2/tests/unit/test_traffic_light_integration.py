"""Contract tests for traffic-light conditions consumed by BasicPlanner.

These are synthetic PerceptionResult -> Planning tests, not camera/Webots tests.
A stop-line measurement alone does not establish signal-to-route association.

Multi-frame tests validate temporal persistence, signal recovery, and release
conditions for route-relevant traffic-light observations.
"""

import math

import pytest

from group2_autonomy.core import (
    LaneResult,
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.planning import BasicPlanner

LANE = LaneResult(
    centreline=((0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (30.0, 0.0)),
    confidence=1.0,
)


def vehicle(
    speed_mps: float = 5.0,
    x: float = 0.0,
    y: float = 0.0,
    t: float = 1.0,
) -> VehicleState:
    """Create a synthetic world-frame vehicle state."""
    return VehicleState(
        speed_mps=speed_mps,
        position=(x, y),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=t,
    )


def signal(
    state: str,
    distance_m: float | None,
    kind: str = "traffic_light",
) -> TrafficCondition:
    """Create a synthetic traffic-light observation."""
    return TrafficCondition(
        condition_type=kind,
        state=state,
        confidence=1.0,
        distance_m=distance_m,
    )


def perception(
    *conditions: TrafficCondition,
    t: float = 1.0,
    stop_line_distance_m: float | None = None,
) -> PerceptionResult:
    """Create a synthetic perception frame."""
    return PerceptionResult(
        timestamp=t,
        lane_result=LANE,
        traffic_conditions=conditions,
        stop_line_distance_m=stop_line_distance_m,
    )


def plan_speed(
    *conditions: TrafficCondition,
    speed_mps: float = 5.0,
    stop_line_distance_m: float | None = None,
) -> float:
    """Evaluate a single independent planning frame."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    result = planner.plan(
        vehicle(speed_mps),
        perception(
            *conditions,
            stop_line_distance_m=stop_line_distance_m,
        ),
    )

    return result.target_speed_mps


# ============================================================
# Existing single-frame traffic-light tests
# ============================================================


def test_red_light_with_valid_distance_caps_speed():
    assert plan_speed(signal("red", 5.0)) == pytest.approx(math.sqrt(20.0))


def test_red_light_near_stop_line_requests_zero_speed():
    assert plan_speed(signal("red", 1.0)) == pytest.approx(0.0)


@pytest.mark.parametrize(
    "kind",
    ["traffic_light", "traffic_signal"],
)
def test_both_signal_condition_types_are_supported(kind: str):
    assert plan_speed(signal("red", 1.0, kind=kind)) == pytest.approx(0.0)


def test_yellow_light_stops_when_comfortable_braking_is_possible():
    # v^2 = 4; available braking distance = 9 m; 2*a*d = 45.
    assert (
        plan_speed(
            signal("yellow", 10.0),
            speed_mps=2.0,
        )
        < 10.0
    )


def test_yellow_light_orders_braking_even_when_stop_is_not_comfortable():
    # Earlier logic skipped braking altogether at 10 m/s only 2 m from
    # the line; this test requires a red-equivalent stop target instead.
    assert plan_speed(
        signal("yellow", 2.0),
        speed_mps=10.0,
    ) == pytest.approx(math.sqrt(5.0))


def test_green_light_does_not_cap_cruise_speed():
    assert plan_speed(signal("green", 1.0)) == pytest.approx(10.0)


@pytest.mark.parametrize(
    "state",
    ["red", "yellow", "unknown"],
)
def test_signal_without_distance_does_not_invent_a_stop_line(
    state: str,
):
    assert plan_speed(signal(state, None)) == pytest.approx(10.0)


def test_unassociated_stop_line_is_not_used_as_signal_distance():
    # The current interface does not prove this line belongs to this signal.
    assert plan_speed(
        signal("red", None),
        stop_line_distance_m=1.0,
    ) == pytest.approx(10.0)


def test_speed_limit_and_red_light_use_more_restrictive_cap():
    speed_limit = TrafficCondition(
        condition_type="speed_limit",
        state="30",
        confidence=1.0,
    )

    assert plan_speed(
        speed_limit,
        signal("red", 1.0),
    ) == pytest.approx(0.0)

    assert plan_speed(
        speed_limit,
        signal("green", 1.0),
    ) == pytest.approx(30.0 / 3.6)


# ============================================================
# Regression tests: multi-frame traffic-light persistence
# ============================================================


def test_red_light_dropout_preserves_stop_restriction():
    """A single missed red-light frame must not release a confirmed stop."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    second = planner.plan(
        vehicle(t=1.1),
        perception(t=1.1),
    )

    assert first.target_speed_mps == pytest.approx(0.0)
    assert second.target_speed_mps == pytest.approx(0.0)


def test_red_light_dropout_with_vehicle_progress():
    """The cached restriction should account for vehicle progress."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(x=0.0, t=1.0),
        perception(signal("red", 5.0), t=1.0),
    )

    result = planner.plan(
        vehicle(x=2.0, t=1.2),
        perception(t=1.2),
    )

    expected_speed = math.sqrt(2.0 * 2.5 * (3.0 - 1.0))

    assert result.target_speed_mps == pytest.approx(expected_speed)


def test_red_light_recovery_updates_cached_restriction():
    """A recovered red observation should update the tracked distance."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(x=0.0, t=1.0),
        perception(signal("red", 5.0), t=1.0),
    )

    planner.plan(
        vehicle(x=1.0, t=1.2),
        perception(t=1.2),
    )

    recovered = planner.plan(
        vehicle(x=2.0, t=1.4),
        perception(signal("red", 3.0), t=1.4),
    )

    assert recovered.target_speed_mps == pytest.approx(math.sqrt(10.0))


def test_red_to_green_transition_requires_trusted_confirmation():
    """Green distance alone is insufficient; explicit confirmation releases."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    red = planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    unconfirmed = planner.plan(
        vehicle(t=1.1),
        perception(signal("green", 1.0), t=1.1),
    )
    assert red.target_speed_mps == pytest.approx(0.0)
    assert unconfirmed.target_speed_mps == pytest.approx(0.0)
    assert planner.release_red_light_stop(same_signal_confirmed=False) is False
    assert planner.release_red_light_stop(same_signal_confirmed=True) is True

    released = planner.plan(
        vehicle(t=1.2),
        perception(signal("green", 1.0), t=1.2),
    )
    assert released.target_speed_mps == pytest.approx(10.0)


def test_unrelated_green_does_not_release_cached_red():
    """A green signal at a different distance must not clear the red."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    result = planner.plan(
        vehicle(t=1.1),
        perception(signal("green", 20.0), t=1.1),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_nearby_unrelated_green_cannot_release_cached_red():
    """Round 2 P1: a green 4 m beyond the cached red is not its identity."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )
    second = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.1),
        perception(signal("green", 5.0), t=1.1),
    )

    assert first.target_speed_mps == pytest.approx(0.0)
    assert second.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_world_position == pytest.approx((1.0, 0.0))


def test_distant_red_cannot_replace_near_unresolved_red():
    """Round 2 P1: a new red at 20 m cannot overwrite a stop at 1 m."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )
    second = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.1),
        perception(signal("red", 20.0), t=1.1),
    )
    third = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.2),
        perception(t=1.2),
    )

    assert first.target_speed_mps == pytest.approx(0.0)
    assert second.target_speed_mps == pytest.approx(0.0)
    assert third.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_world_position == pytest.approx((1.0, 0.0))


def test_farther_red_does_not_weaken_existing_approach_cap():
    """A farther red cannot increase an existing nonzero braking cap."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.0),
        perception(signal("red", 5.0), t=1.0),
    )
    second = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.1),
        perception(signal("red", 20.0), t=1.1),
    )

    assert second.target_speed_mps <= first.target_speed_mps
    assert planner._red_light_world_position == pytest.approx((5.0, 0.0))


# ============================================================
# Regression tests: safe handling of stale red-light observations
# ============================================================


def test_red_light_timeout_does_not_release_stopped_vehicle():
    """An expired red observation must not authorize acceleration."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(speed_mps=0.0, t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    result = planner.plan(
        vehicle(speed_mps=0.0, t=4.0),
        perception(t=4.0),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_stale_red_requires_trusted_confirmation_for_release():
    """Even matching green distance cannot release an expired red hold."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    stale = planner.plan(
        vehicle(t=4.0),
        perception(t=4.0),
    )

    released = planner.plan(
        vehicle(t=4.1),
        perception(signal("green", 1.0), t=4.1),
    )

    assert stale.target_speed_mps == pytest.approx(0.0)
    assert released.target_speed_mps == pytest.approx(0.0)
    assert planner.release_red_light_stop(same_signal_confirmed=True) is True
    after_confirmation = planner.plan(
        vehicle(t=4.2),
        perception(signal("green", 1.0), t=4.2),
    )
    assert after_confirmation.target_speed_mps == pytest.approx(10.0)


def test_stale_red_does_not_release_on_unrelated_green():
    """A distant green must not clear a stale red restriction."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    planner.plan(
        vehicle(t=4.0),
        perception(t=4.0),
    )

    result = planner.plan(
        vehicle(t=4.1),
        perception(signal("green", 20.0), t=4.1),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_red_takes_priority_over_simultaneous_green():
    """Contradictory red and green observations must remain restrictive."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    result = planner.plan(
        vehicle(t=1.0),
        perception(
            signal("red", 1.0),
            signal("green", 1.0),
            t=1.0,
        ),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_stale_red_with_invalid_timestamp_does_not_release():
    """An invalid timestamp must not clear a confirmed red restriction."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    result = planner.plan(
        vehicle(t=2.0),
        perception(t=float("nan")),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


# ============================================================
# Regression tests: normal release and other traffic conditions
# ============================================================


def test_red_light_cache_remains_active_before_timeout():
    """A recent confirmed red must remain restrictive."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    result = planner.plan(
        vehicle(t=2.0),
        perception(t=2.0),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_unverified_red_anchor_passage_keeps_the_restriction():
    """A distance-derived anchor is not a real stop line.

    Passing the estimated anchor does not prove the vehicle passed the painted
    line.  Without a map-verified identity *and* that signal's stop-line
    geometry the latched red stays restrictive and reports the reason.
    """
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(x=0.0, t=1.0),
        perception(signal("red", 5.0), t=1.0),
    )

    result = planner.plan(
        vehicle(x=8.0, t=1.2),
        perception(t=1.2),
    )

    assert result.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_world_position is not None
    assert planner.last_red_light_release is None
    assert planner.last_red_light_hold["reason"] == (
        "estimated_anchor_past_line_without_verified_map_identity")


def test_unassociated_stop_line_does_not_release_cached_red():
    """An unrelated stop-line measurement cannot release a tracked red."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )

    result = planner.plan(
        vehicle(t=1.1),
        perception(
            t=1.1,
            stop_line_distance_m=20.0,
        ),
    )

    assert result.target_speed_mps == pytest.approx(0.0)


def test_speed_limit_remains_active_after_confirmed_red_to_green():
    """Trusted red release must not clear the remembered speed limit."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    speed_limit = TrafficCondition(
        condition_type="speed_limit",
        state="30",
        confidence=1.0,
    )

    planner.plan(
        vehicle(t=1.0),
        perception(
            speed_limit,
            signal("red", 1.0),
            t=1.0,
        ),
    )

    assert planner.release_red_light_stop(same_signal_confirmed=True) is True

    result = planner.plan(
        vehicle(t=1.1),
        perception(
            signal("green", 1.0),
            t=1.1,
        ),
    )

    assert result.target_speed_mps == pytest.approx(30.0 / 3.6)


def test_equal_distance_unrelated_green_cannot_release_red():
    """An unrelated green at exactly the cached red distance is unsafe."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    planner.plan(
        vehicle(speed_mps=0.0, t=1.0),
        perception(signal("red", 1.0), t=1.0),
    )
    result = planner.plan(
        vehicle(speed_mps=0.0, t=1.1),
        perception(signal("green", 1.0), t=1.1),
    )
    assert result.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_world_position == pytest.approx((1.0, 0.0))


def test_explicit_release_rejects_unconfirmed_or_absent_restriction():
    """Release requires both a cached red and trusted confirmation."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    assert planner.release_red_light_stop(same_signal_confirmed=True) is False
    planner.plan(vehicle(t=1.0), perception(signal("red", 1.0), t=1.0))
    assert planner.release_red_light_stop(same_signal_confirmed=False) is False
    assert planner._red_light_world_position == pytest.approx((1.0, 0.0))
    assert planner.release_red_light_stop(same_signal_confirmed=True) is True
    assert planner.release_red_light_stop(same_signal_confirmed=True) is False


def test_distant_red_keeps_nearer_stale_red_stop_target():
    """A farther red must not replace an old red or force an early full stop."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    planner.plan(
        vehicle(speed_mps=0.0, t=1.0),
        perception(signal("red", 5.0), t=1.0),
    )
    result = planner.plan(
        vehicle(speed_mps=0.0, t=4.0),
        perception(signal("red", 20.0), t=4.0),
    )
    assert result.target_speed_mps == pytest.approx(math.sqrt(2.0 * 2.5 * 4.0))
    assert planner._red_light_world_position == pytest.approx((5.0, 0.0))
    assert planner._red_light_last_seen_s == pytest.approx(1.0)


# ============================================================
# Round 3: repeated red observations and safe cache refresh
# ============================================================


def test_continuous_same_distance_red_refreshes_beyond_timeout():
    """Continuous red detections must not expire an unchanged stop anchor."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    expected = math.sqrt(2.0 * 2.5 * (10.0 - 1.0))

    for t in (1.0, 1.5, 2.0, 2.5, 3.0, 3.2):
        result = planner.plan(
            vehicle(speed_mps=0.0, x=0.0, t=t),
            perception(signal("red", 10.0), t=t),
        )
        assert result.target_speed_mps == pytest.approx(expected)
        assert planner._red_light_last_seen_s == pytest.approx(t)
        assert planner._red_light_world_position == pytest.approx((10.0, 0.0))


def test_small_red_distance_fluctuations_refresh_without_weakening_cap():
    """Range jitter may tighten the cap but must never relax it."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    expected_distance = 10.0

    for t, distance in (
        (1.0, 10.0),
        (1.5, 10.2),
        (2.0, 9.8),
        (2.5, 10.1),
        (3.0, 9.9),
        (3.2, 10.3),
    ):
        expected_distance = min(expected_distance, distance)

        result = planner.plan(
            vehicle(speed_mps=0.0, x=0.0, t=t),
            perception(signal("red", distance), t=t),
        )

        expected_speed = math.sqrt(2.0 * 2.5 * max(0.0, expected_distance - 1.0))

        assert result.target_speed_mps == pytest.approx(expected_speed)
        assert planner._red_light_last_seen_s == pytest.approx(t)


def test_distant_unrelated_red_does_not_refresh_cached_timestamp():
    """A distant red cannot keep a nearer, unseen red artificially fresh."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    planner.plan(vehicle(t=1.0), perception(signal("red", 1.0), t=1.0))

    for t in (1.5, 2.0, 2.5, 3.2):
        result = planner.plan(
            vehicle(speed_mps=0.0, t=t),
            perception(signal("red", 20.0), t=t),
        )
        assert result.target_speed_mps == pytest.approx(0.0)
        assert planner._red_light_last_seen_s == pytest.approx(1.0)
        assert planner._red_light_world_position == pytest.approx((1.0, 0.0))


def test_nearby_unrelated_green_does_not_release_refreshed_red():
    """Refreshing a red cache does not change explicit green-release semantics."""
    planner = BasicPlanner(cruise_speed_mps=10.0)
    for t in (1.0, 1.8, 2.6, 3.4):
        planner.plan(vehicle(speed_mps=0.0, t=t), perception(signal("red", 1.0), t=t))

    result = planner.plan(
        vehicle(speed_mps=0.0, t=3.5),
        perception(signal("green", 1.0), t=3.5),
    )
    assert result.target_speed_mps == pytest.approx(0.0)


def test_closer_red_within_tolerance_tightens_stop_cap():
    """A closer red must tighten the cap even within the tolerance."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    first = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.0),
        perception(signal("red", 1.2), t=1.0),
    )
    second = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.5),
        perception(signal("red", 0.8), t=1.5),
    )

    assert first.target_speed_mps == pytest.approx(1.0)
    assert second.target_speed_mps == pytest.approx(0.0)


def test_matching_red_with_out_of_order_timestamp_fails_closed():
    """An older timestamp must not refresh the red-light observation."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=2.0),
        perception(signal("red", 10.0), t=2.0),
    )

    result = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.5),
        perception(signal("red", 10.0), t=1.5),
    )

    assert result.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_last_seen_s == pytest.approx(2.0)


@pytest.mark.parametrize("invalid_timestamp", [float("nan"), float("inf")])
def test_matching_red_with_nonfinite_timestamp_fails_closed(invalid_timestamp):
    """A non-finite timestamp must not bypass conservative stopping."""
    planner = BasicPlanner(cruise_speed_mps=10.0)

    planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=1.0),
        perception(signal("red", 10.0), t=1.0),
    )

    result = planner.plan(
        vehicle(speed_mps=0.0, x=0.0, t=2.0),
        perception(signal("red", 10.0), t=invalid_timestamp),
    )

    assert result.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_last_seen_s == pytest.approx(1.0)

def test_confirmed_same_signal_track_releases_red_on_green():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=1.0,
                           signal_track_id=42)
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=1.0,
                             signal_track_id=42)
    assert planner.plan(vehicle(speed_mps=0.0, t=1.0),
                        perception(red, t=1.0)).target_speed_mps == 0.0
    assert planner.plan(vehicle(speed_mps=0.0, t=1.1),
                        perception(green, t=1.1)).target_speed_mps == pytest.approx(10.0)


def test_different_signal_track_cannot_release_red_even_at_same_range():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=1.0,
                           signal_track_id=42)
    unrelated = TrafficCondition("traffic_light", "green", 0.9, distance_m=1.0,
                                 signal_track_id=99)
    planner.plan(vehicle(speed_mps=0.0, t=1.0), perception(red, t=1.0))
    assert planner.plan(vehicle(speed_mps=0.0, t=1.1),
                        perception(unrelated, t=1.1)).target_speed_mps == 0.0


def test_cached_light_cannot_release_on_stale_or_ambiguous_green():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=1.0,
                           signal_track_id=42)
    planner.plan(vehicle(speed_mps=0.0, t=1.0), perception(red, t=1.0))
    stale = TrafficCondition("traffic_light", "green", 0.9, distance_m=1.0,
                             signal_track_id=42, is_fresh=False)
    assert planner.plan(vehicle(speed_mps=0.0, t=1.1),
                        perception(stale, t=1.1)).target_speed_mps == 0.0
    simultaneous_red = TrafficCondition("traffic_light", "red", 0.9,
                                        distance_m=1.0, signal_track_id=42)
    fresh_green = TrafficCondition("traffic_light", "green", 0.9,
                                   distance_m=1.0, signal_track_id=42)
    assert planner.plan(vehicle(speed_mps=0.0, t=1.2),
                        perception(simultaneous_red, fresh_green, t=1.2)).target_speed_mps == 0.0


def test_same_signal_id_at_wrong_world_distance_does_not_release():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=1.0,
                           signal_track_id=42)
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=8.0,
                             signal_track_id=42)
    planner.plan(vehicle(speed_mps=0.0, t=1.0), perception(red, t=1.0))
    assert planner.plan(vehicle(speed_mps=0.0, t=1.1),
                        perception(green, t=1.1)).target_speed_mps == 0.0



def test_distant_red_dropout_during_first_lane_change_keeps_approach_speed():
    """Issue: missing distant lamp must not stop the ego 80 m before the zebra."""
    planner = BasicPlanner(cruise_speed_mps=10.0, traffic_light_persistence_s=2.0)
    first = planner.plan(
        vehicle(speed_mps=7.0, x=0.0, t=1.0),
        perception(signal("red", 80.0), t=1.0),
    )
    assert first.target_speed_mps == pytest.approx(10.0)
    assert planner._red_light_world_position == pytest.approx((80.0, 0.0))

    # 3 s without fresh vision: formerly this branch returned 0 unconditionally.
    far = planner.plan(vehicle(speed_mps=7.0, x=0.0, t=4.0), perception(t=4.0))
    assert far.target_speed_mps == pytest.approx(10.0)
    assert planner._red_light_world_position == pytest.approx((80.0, 0.0))
    assert planner.last_speed_limit_sources["red_light_latched"] is True
    assert planner.last_speed_limit_sources["red_light_remaining_m"] == pytest.approx(80.0)
    assert planner.last_speed_limit_sources["red_light_age_s"] == pytest.approx(3.0)

    # Still fails closed *at the stop line*, even if perception never returns.
    near = planner.plan(vehicle(speed_mps=4.0, x=75.0, t=4.1), perception(t=4.1))
    assert near.target_speed_mps == pytest.approx(math.sqrt(2.0 * 2.5 * 4.0))
    stopped = planner.plan(vehicle(speed_mps=0.0, x=79.0, t=4.2), perception(t=4.2))
    assert stopped.target_speed_mps == pytest.approx(0.0)
    assert planner.last_speed_limit_sources["red_light_latched"] is True


def test_unrelated_distant_red_after_dropout_cannot_trigger_early_full_brake():
    planner = BasicPlanner(cruise_speed_mps=10.0, traffic_light_persistence_s=2.0)
    planner.plan(vehicle(t=1.0), perception(signal("red", 60.0), t=1.0))
    got = planner.plan(vehicle(t=4.0), perception(signal("red", 100.0), t=4.0))
    assert got.target_speed_mps == pytest.approx(10.0)
    assert planner._red_light_world_position == pytest.approx((60.0, 0.0))
    assert planner._red_light_last_seen_s == pytest.approx(1.0)


def test_red_cache_retains_full_stop_after_expiry_when_crosswalk_is_close():
    planner = BasicPlanner(cruise_speed_mps=10.0, traffic_light_persistence_s=2.0)
    planner.plan(vehicle(speed_mps=0.0, t=1.0), perception(signal("red", 1.0), t=1.0))
    stop = planner.plan(vehicle(speed_mps=0.0, t=4.0), perception(t=4.0))
    assert stop.target_speed_mps == pytest.approx(0.0)
    assert planner._red_light_world_position is not None



def test_map_verified_same_green_releases_red_despite_heading_drift():
    """06:03 video: fixed map signal ID 1002, but longitudinal gap drifts >1.5 m."""
    planner = BasicPlanner(cruise_speed_mps=13.89)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=25.0,
                           signal_track_id=1002, signal_map_verified=True)
    original = planner.plan(vehicle(speed_mps=10, t=1.0), perception(red, t=1.0))
    assert original.target_speed_mps < 13.89
    assert planner._red_light_map_verified
    assert planner._red_light_signal_track_id == 1002
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=28.0,
                             signal_track_id=1002, signal_map_verified=True)
    released = planner.plan(vehicle(speed_mps=5, t=2.0), perception(green, t=2.0))
    assert released.target_speed_mps == pytest.approx(13.89)
    assert planner._red_light_world_position is None
    assert planner.last_red_light_release["reason"] == "map_verified_same_signal_green"
    assert planner.last_red_light_release["signal_id"] == 1002


@pytest.mark.parametrize("green_id, verified, fresh", [
    (1003, True, True), (1002, False, True), (1002, True, False),
])
def test_unrelated_unverified_or_stale_green_cannot_release_map_red(
    green_id, verified, fresh,
):
    planner = BasicPlanner(cruise_speed_mps=13.89)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=25.0,
                           signal_track_id=1002, signal_map_verified=True)
    planner.plan(vehicle(t=1.0), perception(red, t=1.0))
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=30.0,
                             signal_track_id=green_id,
                             signal_map_verified=verified, is_fresh=fresh)
    result = planner.plan(vehicle(t=2.0), perception(green, t=2.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_plain_track_id_still_requires_distance_agreement():
    planner = BasicPlanner(cruise_speed_mps=13.89)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=25.0,
                           signal_track_id=42)
    planner.plan(vehicle(t=1.0), perception(red, t=1.0))
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=28.0,
                             signal_track_id=42)
    result = planner.plan(vehicle(t=2.0), perception(green, t=2.0))
    assert result.target_speed_mps < 13.89


def test_current_red_overrides_matching_map_green():
    planner = BasicPlanner(cruise_speed_mps=13.89)
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=25.0,
                           signal_track_id=1002, signal_map_verified=True)
    green = TrafficCondition("traffic_light", "green", 0.9, distance_m=28.0,
                             signal_track_id=1002, signal_map_verified=True)
    planner.plan(vehicle(t=1.0), perception(red, t=1.0))
    result = planner.plan(vehicle(t=2.0), perception(red, green, t=2.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None



def test_demo_traffic_buffer_stops_earlier_without_changing_core_default():
    red = TrafficCondition("traffic_light", "red", 0.9, distance_m=12.0)
    normal = BasicPlanner(cruise_speed_mps=20.0, traffic_comfort_deceleration_mps2=2.5)
    demo = BasicPlanner(
        cruise_speed_mps=20.0, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0,
    )
    speed_normal = normal.plan(vehicle(speed_mps=10.0), perception(red)).target_speed_mps
    speed_demo = demo.plan(vehicle(speed_mps=10.0), perception(red)).target_speed_mps
    assert speed_demo < speed_normal
    assert speed_demo == pytest.approx(math.sqrt(2 * 1.5 * 9.0))
    assert demo.plan(vehicle(speed_mps=0.0, x=9.0, t=2.0),
                     perception(t=2.0)).target_speed_mps == 0.0


@pytest.mark.parametrize("buffer", [float("nan"), float("inf"), 0.0, -1.0, 0.99])
def test_invalid_traffic_stop_buffer_is_rejected(buffer):
    with pytest.raises(ValueError, match="traffic_stop_buffer_m"):
        BasicPlanner(traffic_stop_buffer_m=buffer)



@pytest.mark.parametrize("colour", ["yellow", "amber", "orange"])
def test_yellow_variants_latch_same_stop_target_as_red(colour):
    planner = BasicPlanner(cruise_speed_mps=10.0)
    initial = planner.plan(
        vehicle(speed_mps=8.0, t=1.0),
        perception(signal(colour, 15.0), t=1.0),
    )
    assert initial.target_speed_mps < 10.0
    assert planner._red_light_world_position is not None
    # A disappearing amber is not a green permission. Keep slowing and
    # hold the stop line even after the observation persistence interval.
    later = planner.plan(
        vehicle(speed_mps=8.0, x=13.0, t=5.0),
        perception(t=5.0),
    )
    assert later.target_speed_mps < 10.0
    assert planner._red_light_world_position is not None


def test_mapped_yellow_releases_only_on_same_fresh_confirmed_green():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    amber = TrafficCondition(
        "traffic_light", "yellow", 0.95, distance_m=20.0,
        signal_track_id=1002, signal_map_verified=True,
    )
    green = TrafficCondition(
        "traffic_light", "green", 0.95, distance_m=20.0,
        signal_track_id=1002, signal_map_verified=True,
    )
    slowed = planner.plan(vehicle(t=1.0), perception(amber,t=1.0))
    assert slowed.target_speed_mps < 10.0
    assert planner._red_light_signal_track_id == 1002
    cleared = planner.plan(vehicle(t=1.1), perception(green,t=1.1))
    assert cleared.target_speed_mps == pytest.approx(10.0)
    assert planner._red_light_world_position is None



def test_yellow_at_20m_no_longer_acts_like_green():
    """Regression: previous dilemma-zone calculation permitted 20m at 10m/s."""
    planner = BasicPlanner(
        cruise_speed_mps=13.89, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0, yellow_dilemma_zone_enabled=True,
    )
    result = planner.plan(
        vehicle(speed_mps=10.0, t=1.0),
        perception(signal("yellow", 20.0), t=1.0),
    )
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None
    assert planner.last_speed_limit_sources["yellow_dilemma_go_distance_m"] is None


def test_yellow_still_stops_if_enough_distance_on_first_sighting():
    planner = BasicPlanner(
        cruise_speed_mps=13.89, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0, yellow_dilemma_zone_enabled=True,
    )
    result = planner.plan(
        vehicle(speed_mps=10.0, t=1.0),
        perception(signal("amber", 28.0), t=1.0),
    )
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_latched_yellow_cannot_be_cancelled_by_late_dilemma_zone():
    planner = BasicPlanner(
        cruise_speed_mps=13.89, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0, yellow_dilemma_zone_enabled=True,
    )
    planner.plan(vehicle(speed_mps=6.0, t=1.0),
                 perception(signal("yellow", 20.0), t=1.0))
    assert planner._red_light_world_position is not None
    result = planner.plan(vehicle(speed_mps=10.0, x=14.0, t=2.0),
                          perception(signal("yellow", 6.0), t=2.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_close_red_is_never_reclassified_as_yellow_green():
    planner = BasicPlanner(
        cruise_speed_mps=13.89, yellow_dilemma_zone_enabled=True,
    )
    result = planner.plan(vehicle(speed_mps=10.0, t=1.0),
                          perception(signal("red", 5.0), t=1.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_legacy_yellow_stop_contract_remains_opt_out():
    planner = BasicPlanner(cruise_speed_mps=10.0)
    result = planner.plan(vehicle(speed_mps=10.0, t=1.0),
                          perception(signal("yellow", 2.0), t=1.0))
    assert result.target_speed_mps < 10.0


@pytest.mark.parametrize("value", ["yes", 1, None])
def test_invalid_yellow_dilemma_toggle_is_rejected(value):
    with pytest.raises(TypeError, match="yellow_dilemma_zone_enabled"):
        BasicPlanner(yellow_dilemma_zone_enabled=value)



@pytest.mark.parametrize("colour", ["yellow", "amber", "orange"])
def test_amber_go_only_in_final_four_metres_when_reaching_line_imminently(colour):
    planner = BasicPlanner(
        cruise_speed_mps=13.89, traffic_comfort_deceleration_mps2=1.5,
        traffic_stop_buffer_m=3.0, yellow_dilemma_zone_enabled=True,
    )
    result = planner.plan(
        vehicle(speed_mps=10.0, t=1.0),
        perception(signal(colour, 4.0), t=1.0),
    )
    assert result.target_speed_mps == pytest.approx(13.89)
    assert planner._red_light_world_position is None
    assert planner.last_speed_limit_sources["yellow_dilemma_go_distance_m"] == pytest.approx(4.0)


@pytest.mark.parametrize("gap", [4.01, 5.0, 8.0, 12.0, 20.0])
def test_first_yellow_outside_four_metre_bumper_gate_creates_stop(gap):
    planner = BasicPlanner(cruise_speed_mps=13.89, traffic_stop_buffer_m=3.0,
                           yellow_dilemma_zone_enabled=True)
    result = planner.plan(vehicle(speed_mps=10.0, t=1.0),
                          perception(signal("yellow", gap), t=1.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None
    assert planner.last_yellow_dilemma_go_distance_m is None


@pytest.mark.parametrize("speed,gap", [(0.0, 0.5), (1.0, 0.3), (2.9, 1.0),
                                      (5.0, 4.0), (7.0, 4.0)])
def test_close_yellow_stops_if_vehicle_is_slow_or_line_not_imminent(speed, gap):
    planner = BasicPlanner(cruise_speed_mps=13.89, traffic_stop_buffer_m=3.0,
                           yellow_dilemma_zone_enabled=True)
    result = planner.plan(vehicle(speed_mps=speed, t=1.0),
                          perception(signal("orange", gap), t=1.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_bumper_clearance_is_used_in_yellow_go_gate_not_axle_distance():
    planner = BasicPlanner(cruise_speed_mps=13.89, traffic_stop_buffer_m=3.0,
                           front_overhang_m=3.6775,
                           yellow_dilemma_zone_enabled=True)
    # Origin 7.7775m away -> bumper gap 4.1m: must STOP.
    result = planner.plan(vehicle(speed_mps=10.0, t=1.0),
                          perception(signal("yellow", 7.7775), t=1.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


def test_latched_amber_stays_stopping_inside_new_four_metre_gate():
    planner = BasicPlanner(cruise_speed_mps=13.89, traffic_stop_buffer_m=3.0,
                           yellow_dilemma_zone_enabled=True)
    planner.plan(vehicle(speed_mps=8.0, t=1.0),
                 perception(signal("yellow", 12.0), t=1.0))
    assert planner._red_light_world_position is not None
    result = planner.plan(vehicle(speed_mps=9.0, x=9.0, t=2.0),
                          perception(signal("yellow", 3.0), t=2.0))
    assert result.target_speed_mps < 13.89
    assert planner._red_light_world_position is not None


@pytest.mark.parametrize("parameter,value", [
    ("yellow_go_max_bumper_gap_m", 0.0),
    ("yellow_go_max_bumper_gap_m", float("inf")),
    ("yellow_go_max_bumper_gap_m", float("nan")),
    ("yellow_go_max_time_to_line_s", -0.1),
    ("yellow_go_max_time_to_line_s", float("nan")),
])
def test_invalid_yellow_go_gate_is_rejected(parameter, value):
    with pytest.raises(ValueError, match=parameter):
        BasicPlanner(**{parameter: value})
