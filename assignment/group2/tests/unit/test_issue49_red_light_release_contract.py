"""Issue #49 review item 1: release a latched red only on real geometry.

The planner's cached red anchor is a distance-derived estimate.  A latched red
may be cleared by a trusted same-signal green (issue #47 rules) or by the front
bumper passing the *map stop line* that the producer supplied with the verified
current-approach identity.  Passing the estimated anchor is not evidence that
the vehicle passed a real stop line, so it must hold and report why.
"""

from __future__ import annotations

import pytest

from group2_autonomy.core import (
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.planning.basic_planner import BasicPlanner

FRONT_OVERHANG_M = 1.5
LINE_X_M = 20.0
UNVERIFIED_HOLD = "estimated_anchor_past_line_without_verified_map_identity"
NO_GEOMETRY_HOLD = "verified_identity_without_map_stop_line"
MAP_LINE_AHEAD_HOLD = "map_stop_line_not_passed"
MAP_PASS_RELEASE = "map_verified_stop_line_passed"


def planner(*, road_only_vision: bool = False) -> BasicPlanner:
    return BasicPlanner(
        cruise_speed_mps=10.0,
        minimum_speed_mps=1.0,
        front_overhang_m=FRONT_OVERHANG_M,
        traffic_comfort_deceleration_mps2=2.5,
        traffic_stop_buffer_m=1.0,
        road_only_vision=road_only_vision,
    )


def vehicle(x_m: float, *, timestamp: float = 1.0, speed_mps: float = 0.0) -> VehicleState:
    return VehicleState(
        speed_mps=speed_mps,
        position=(x_m, 0.0),
        heading_rad=0.0,
        yaw_rate_rad_s=0.0,
        timestamp=timestamp,
    )


def red(
    distance_m: float,
    *,
    track_id: int | None = 1003,
    verified: bool = True,
    stop_line: tuple[float, float] | None = (LINE_X_M, 0.0),
    candidate_id: int | None = None,
) -> TrafficCondition:
    return TrafficCondition(
        "traffic_light",
        "red",
        0.9,
        distance_m=distance_m,
        signal_track_id=track_id,
        signal_map_verified=verified,
        signal_candidate_id=candidate_id,
        signal_stop_line_position_m=stop_line,
    )


def green(
    distance_m: float,
    *,
    track_id: int | None = 1003,
    verified: bool = True,
    stop_line: tuple[float, float] | None = (LINE_X_M, 0.0),
) -> TrafficCondition:
    return TrafficCondition(
        "traffic_light",
        "green",
        0.9,
        distance_m=distance_m,
        signal_track_id=track_id,
        signal_map_verified=verified,
        signal_stop_line_position_m=stop_line,
    )


def step(
    instance: BasicPlanner,
    conditions: list[TrafficCondition],
    *,
    x_m: float,
    timestamp: float,
) -> float:
    perception = PerceptionResult(
        timestamp=timestamp, traffic_conditions=tuple(conditions)
    )
    return float(
        instance._speed_from_traffic_conditions(
            perception, vehicle(x_m, timestamp=timestamp)
        )
    )


def bind_verified_red(
    instance: BasicPlanner,
    *,
    line_x_m: float = LINE_X_M,
    rear_x_m: float = 0.0,
    track_id: int = 1003,
    timestamp: float = 1.0,
) -> float:
    return step(
        instance,
        [red(line_x_m - rear_x_m, track_id=track_id, stop_line=(line_x_m, 0.0))],
        x_m=rear_x_m,
        timestamp=timestamp,
    )


@pytest.mark.parametrize("road_only_vision", [False, True])
def test_verified_identity_binds_the_map_stop_line(road_only_vision):
    instance = planner(road_only_vision=road_only_vision)
    bind_verified_red(instance)

    assert instance._red_light_signal_track_id == 1003
    assert instance._red_light_map_verified is True
    assert instance._red_light_map_stop_line_position == (LINE_X_M, 0.0)


@pytest.mark.parametrize("road_only_vision", [False, True])
@pytest.mark.parametrize(
    ("rear_x_m", "released"),
    [
        # Front bumper 0.20 m before the painted line: hold.
        (LINE_X_M - FRONT_OVERHANG_M - 0.20, False),
        # Front bumper exactly on the painted line: hold.
        (LINE_X_M - FRONT_OVERHANG_M, False),
        # Front bumper 0.10 m past the painted line: release.
        (LINE_X_M - FRONT_OVERHANG_M + 0.10, True),
        # Clearly past the line: release.
        (LINE_X_M, True),
    ],
)
def test_release_uses_the_map_stop_line_not_the_anchor(
    road_only_vision, rear_x_m, released
):
    instance = planner(road_only_vision=road_only_vision)
    bind_verified_red(instance)

    speed = step(instance, [], x_m=rear_x_m, timestamp=1.1)

    if released:
        assert instance._red_light_world_position is None
        assert instance.last_red_light_release is not None
        assert instance.last_red_light_release["reason"] == MAP_PASS_RELEASE
        assert instance.last_red_light_release["signal_id"] == 1003
        assert speed > 0.0
    else:
        assert instance._red_light_world_position is not None
        assert instance.last_red_light_release is None
        assert speed == 0.0


def test_a_red_whose_map_line_is_already_passed_does_not_latch():
    """A signal behind the front bumper cannot start a new stop."""
    instance = planner()
    # Rear axle is 1.0 m before the line, but the 1.5 m front bumper is 0.5 m
    # past it.  The old code would latch and then brake inside the junction.
    speed = step(
        instance,
        [red(1.0, stop_line=(1.0, 0.0))],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_world_position is None
    assert instance.last_red_light_ignored is not None
    assert instance.last_red_light_ignored["reason"] == "map_stop_line_already_passed"
    assert instance.last_red_light_ignored["map_stop_line_remaining_m"] == pytest.approx(
        -0.5
    )
    assert speed == pytest.approx(10.0)


def test_a_mismatched_passed_line_does_not_suppress_a_red():
    """A line that disagrees with the observation is not a passage proof."""
    instance = planner()
    step(
        instance,
        [red(5.0, verified=True, stop_line=(1.0, 0.0))],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_ignored is None


def test_a_red_whose_map_line_is_ahead_still_latches():
    instance = planner()
    speed = step(
        instance,
        [red(5.0, stop_line=(5.0, 0.0))],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_ignored is None
    assert 0.0 < speed < 10.0


def test_an_unverified_red_is_not_skipped_by_a_passed_line():
    """Only a verified map line may suppress a red observation."""
    instance = planner()
    step(
        instance,
        [red(1.0, verified=False, stop_line=(1.0, 0.0))],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_ignored is None


def test_a_verified_red_without_map_geometry_is_not_skipped():
    instance = planner()
    step(
        instance,
        [red(1.0, verified=True, stop_line=None)],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_ignored is None


def test_a_passed_signal_after_a_green_does_not_relatch_during_the_junction():
    """The D6 pattern: green releases, then a passed yellow is observed."""
    instance = planner()
    bind_verified_red(instance)
    step(
        instance,
        [green(15.0, track_id=1003, verified=True)],
        x_m=0.0,
        timestamp=1.1,
    )
    assert instance._red_light_world_position is None

    speed = step(
        instance,
        [red(1.0, track_id=1003, stop_line=(1.0, 0.0))],
        x_m=0.0,
        timestamp=1.2,
    )

    assert instance._red_light_world_position is None
    assert instance.last_red_light_ignored is not None
    assert instance.last_red_light_ignored["reason"] == "map_stop_line_already_passed"
    assert speed == pytest.approx(10.0)


def test_estimated_anchor_behind_the_vehicle_does_not_pass_a_real_line():
    """The old -0.2 m anchor would release; the true line is 20 m ahead."""
    instance = planner()
    bind_verified_red(instance)
    instance._red_light_world_position = (-0.2, 0.0)

    speed = step(instance, [], x_m=0.0, timestamp=1.1)

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_release is None
    assert instance.last_red_light_hold is not None
    assert instance.last_red_light_hold["reason"] == MAP_LINE_AHEAD_HOLD
    assert instance.last_red_light_hold["map_stop_line_remaining_m"] == pytest.approx(
        LINE_X_M - FRONT_OVERHANG_M
    )
    assert speed == 0.0


def test_unverified_anchor_past_its_estimate_holds_the_red():
    instance = planner()
    step(instance, [red(LINE_X_M, verified=False)], x_m=0.0, timestamp=1.0)
    assert instance._red_light_map_verified is False
    assert instance._red_light_map_stop_line_position is None

    speed = step(instance, [], x_m=LINE_X_M - FRONT_OVERHANG_M + 0.10, timestamp=1.1)

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_hold["reason"] == UNVERIFIED_HOLD
    assert speed == 0.0


def test_verified_identity_without_a_stop_line_holds_the_red():
    instance = planner()
    step(instance, [red(LINE_X_M, stop_line=None)], x_m=0.0, timestamp=1.0)
    assert instance._red_light_map_verified is True
    assert instance._red_light_map_stop_line_position is None

    speed = step(instance, [], x_m=LINE_X_M - FRONT_OVERHANG_M + 0.10, timestamp=1.1)

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_hold["reason"] == NO_GEOMETRY_HOLD
    assert speed == 0.0


def test_a_stop_line_that_does_not_agree_with_the_anchor_is_not_bound():
    instance = planner()
    step(
        instance,
        [red(LINE_X_M, stop_line=(100.0, 0.0))],
        x_m=0.0,
        timestamp=1.0,
    )
    assert instance._red_light_map_verified is True
    assert instance._red_light_map_stop_line_position is None

    speed = step(instance, [], x_m=LINE_X_M - FRONT_OVERHANG_M + 0.10, timestamp=1.1)

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_hold["reason"] == NO_GEOMETRY_HOLD
    assert speed == 0.0


def test_a_lateral_stop_line_is_not_bound_as_passage_geometry():
    instance = planner()
    step(
        instance,
        [red(LINE_X_M, stop_line=(0.0, 20.0))],
        x_m=0.0,
        timestamp=1.0,
    )

    assert instance._red_light_map_stop_line_position is None


def test_a_new_junction_does_not_inherit_the_previous_map_stop_line():
    instance = planner()
    bind_verified_red(instance, line_x_m=20.0, rear_x_m=0.0, track_id=1001)

    # Move past junction A and latch a verified red at junction B.  The first
    # cycle releases A on its true line and binds B's own line.
    step(
        instance,
        [red(10.0, track_id=2002, stop_line=(35.0, 0.0))],
        x_m=25.0,
        timestamp=1.1,
    )

    assert instance.last_red_light_release is not None
    assert instance.last_red_light_release["reason"] == MAP_PASS_RELEASE
    assert instance.last_red_light_release["signal_id"] == 1001
    assert instance._red_light_signal_track_id == 2002
    assert instance._red_light_map_stop_line_position == (35.0, 0.0)

    step(instance, [], x_m=35.0 - FRONT_OVERHANG_M + 0.10, timestamp=1.2)
    assert instance._red_light_signal_track_id is None
    assert instance.last_red_light_release["signal_id"] == 2002


def test_the_same_logical_signal_green_still_releases_the_red():
    instance = planner()
    bind_verified_red(instance)

    speed = step(
        instance,
        [green(15.0, track_id=1003, verified=True)],
        x_m=0.0,
        timestamp=1.1,
    )

    assert instance._red_light_world_position is None
    assert instance.last_red_light_release["reason"] == "map_verified_same_signal_green"
    assert speed > 0.0


def test_a_different_signal_green_does_not_release_the_red():
    instance = planner()
    bind_verified_red(instance)

    speed = step(
        instance,
        [green(15.0, track_id=2002, verified=True)],
        x_m=0.0,
        timestamp=1.1,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_release is None
    assert 0.0 < speed < 10.0


def test_an_unverified_or_far_green_does_not_release_the_red():
    instance = planner()
    bind_verified_red(instance)

    speed = step(
        instance,
        [green(15.0, track_id=1003, verified=False)],
        x_m=0.0,
        timestamp=1.1,
    )

    assert instance._red_light_world_position is not None
    assert instance.last_red_light_release is None
    assert 0.0 < speed < 10.0


def test_the_geometric_release_does_not_override_a_stop_sign_stop():
    instance = planner()
    bind_verified_red(instance)

    speed = step(
        instance,
        [
            TrafficCondition(
                "stop_sign", "active", 0.9, distance_m=5.0
            )
        ],
        x_m=LINE_X_M - FRONT_OVERHANG_M + 0.10,
        timestamp=1.1,
    )

    assert instance._red_light_world_position is None
    assert instance.last_red_light_release["reason"] == MAP_PASS_RELEASE
    assert speed == 0.0
    assert instance._stop_sign_stop_active is True
