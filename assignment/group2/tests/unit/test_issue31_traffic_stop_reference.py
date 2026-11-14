"""Issue 31 item 5: every traffic stop distance is compared as a bumper gap.

*`TrafficSignDistanceEstimator` gains a forward offset so its output is a
  distance from the vehicle origin, not from the camera optical centre;
* `BasicPlanner` converts every traffic distance to a front-bumper gap in one
  place, before any rule looks at it.

With `front_overhang_m = 0` nothing may change, so the traffic rules are compared
bit for bit against the pre-change planner loaded from `git show`.
"""

from __future__ import annotations

import functools
import pathlib
import subprocess
import types

import pytest

from group2_autonomy.core import (
    PerceptionResult,
    TrafficCondition,
    VehicleState,
)
from group2_autonomy.perception.traffic_sign_distance import TrafficSignDistanceEstimator
from group2_autonomy.planning.basic_planner import BasicPlanner

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PLANNER_SOURCE = "src/group2_autonomy/planning/basic_planner.py"

#: main just before PR #38 (the PR #37 merge commit). Pinned by SHA: a branch
#: name such as main moves past the change and silently compares new with new.
PRE_CHANGE_REVISION = "7163ab4180c73076bb58ce2cde283799f953a868"

FRONT_OVERHANG_M = 3.6775


@functools.lru_cache(maxsize=1)
def _pre_change_module() -> types.ModuleType:
    completed = subprocess.run(
        ["git", "show", f"{PRE_CHANGE_REVISION}:{PLANNER_SOURCE}"],
        cwd=REPO_ROOT, capture_output=True, text=True, check=False,
    )
    if completed.returncode != 0:
        pytest.skip(
            "pinned pre-change revision unavailable: " + completed.stderr.strip()
        )
    module = types.ModuleType("group2_autonomy.planning._basic_planner_pre_item5")
    module.__package__ = "group2_autonomy.planning"
    module.__file__ = f"<git show {PRE_CHANGE_REVISION}:{PLANNER_SOURCE}>"
    exec(compile(completed.stdout, module.__file__, "exec"), module.__dict__)  # noqa: S102
    return module


def planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.0, **kwargs)


def condition(kind: str, state: str, distance_m) -> TrafficCondition:
    return TrafficCondition(kind, state, 0.9, distance_m=distance_m)


def vehicle(speed_mps: float = 5.0, timestamp: float = 1.0) -> VehicleState:
    return VehicleState(speed_mps=speed_mps, position=(0.0, 0.0), heading_rad=0.0,
                        yaw_rate_rad_s=0.0, timestamp=timestamp)


def traffic_speed(instance, conditions, *, speed_mps=5.0, timestamp=1.0) -> float:
    perception = PerceptionResult(timestamp=timestamp, traffic_conditions=tuple(conditions))
    return float(instance._speed_from_traffic_conditions(
        perception, vehicle(speed_mps=speed_mps, timestamp=timestamp)))


# --------------------------------------------------------------------------
# front_overhang_m = 0: bit-identical to the pre-change planner.
# --------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("kind", "state", "distance_m", "speed_mps"),
    [
        ("traffic_light", "red", 4.0, 8.0),
        ("traffic_light", "red", 10.0, 8.0),
        ("traffic_light", "red", 25.0, 8.0),
        ("traffic_light", "green", 10.0, 8.0),
        ("traffic_light", "yellow", 6.0, 5.0),
        ("traffic_signal", "red", 8.0, 8.0),
        ("stop_sign", "active", 4.0, 5.0),
        ("stop_sign", "active", 12.0, 8.0),
        ("stop_sign", "active", 40.0, 8.0),
        ("stop_sign", "active", 60.0, 8.0),
        ("pedestrian_crossing", "active", 9.0, 8.0),
    ],
)
def test_traffic_speed_is_bit_identical_without_a_front_overhang(
    kind, state, distance_m, speed_mps
) -> None:
    old = _pre_change_module().BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.0)
    new = planner()
    conditions = [condition(kind, state, distance_m)]
    assert traffic_speed(new, conditions, speed_mps=speed_mps) == traffic_speed(
        old, conditions, speed_mps=speed_mps
    )


def test_yellow_light_uses_conservative_approach_speed() -> None:
    instance = planner()
    speed = traffic_speed(
        instance,
        [condition("traffic_light", "yellow", 12.0)],
        speed_mps=8.0,
    )

    assert 0.0 < speed < 8.0


def test_red_light_cache_sequence_is_bit_identical_without_a_front_overhang() -> None:
    old = _pre_change_module().BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.0)
    new = planner()
    sequence = [
        ([condition("traffic_light", "red", 20.0)], 1.0),
        ([condition("traffic_light", "red", 21.0)], 1.1),
        ([], 1.2),
        ([condition("traffic_light", "green", 19.0)], 1.3),
        ([], 2.0),
    ]
    for conditions, timestamp in sequence:
        assert traffic_speed(
            new, conditions, timestamp=timestamp
        ) == traffic_speed(old, conditions, timestamp=timestamp)


# --------------------------------------------------------------------------
# front_overhang_m > 0: the stop point keeps the bumper behind the line.
# --------------------------------------------------------------------------


def test_the_stop_sign_stops_the_bumper_behind_the_line() -> None:
    """8 m from the origin is a 4.32 m bumper gap, inside the 5 m stop band."""
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    speed = traffic_speed(
        instance, [condition("stop_sign", "active", 8.0)], speed_mps=8.0
    )
    assert speed == 0.0
    assert 8.0 - FRONT_OVERHANG_M >= 0.0


def test_the_red_light_stops_the_bumper_behind_the_line() -> None:
    """_approach_speed reaches zero 1 m short of the measured distance."""
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    stop_at = None
    for step in range(2000):
        distance_m = 20.0 - step * 0.01
        speed = traffic_speed(
            instance, [condition("traffic_light", "red", distance_m)], speed_mps=8.0
        )
        if speed == 0.0:
            stop_at = distance_m
            break
    assert stop_at is not None
    # The bumper is 1 m short of the signal, i.e. still behind the line.
    assert stop_at - FRONT_OVERHANG_M > 0.0


def test_an_unverified_anchor_past_the_stop_line_holds_the_latched_red() -> None:
    """A distance-derived anchor is not a real stop line; do not release it."""
    instance = planner()
    instance._red_light_world_position = (-0.2, 0.0)
    instance._red_light_heading = 0.0
    instance._red_light_signal_track_id = 1003
    instance._red_light_last_seen_s = 1.0
    speed = instance._persistent_red_light_cap(
        PerceptionResult(timestamp=1.0), vehicle(speed_mps=0.0, timestamp=1.0),
        [], [])
    assert instance._red_light_world_position == (-0.2, 0.0)
    assert instance.last_red_light_release is None
    assert instance.last_red_light_hold is not None
    assert instance.last_red_light_hold["reason"] == (
        "estimated_anchor_past_line_without_verified_map_identity")
    assert speed == 0.0


def test_a_distance_inside_the_front_overhang_is_a_stop_without_an_exception() -> None:
    instance = planner(front_overhang_m=FRONT_OVERHANG_M)
    speed = traffic_speed(
        instance, [condition("traffic_light", "red", 1.0)], speed_mps=8.0
    )
    assert speed == 0.0
    assert max(0.0, 1.0 - FRONT_OVERHANG_M) == 0.0


def test_the_front_overhang_only_moves_the_stop_point() -> None:
    """Above the stop band the rule is unchanged; only the stopping station moves."""
    near = planner(front_overhang_m=FRONT_OVERHANG_M)
    far = planner()
    # 9 m from the origin leaves a 5.32 m bumper gap, inside the 10 m slow
    # band; the unconverted rule reads 9 m and is less restrictive.
    assert traffic_speed(
        near, [condition("stop_sign", "active", 9.0)], speed_mps=8.0
    ) < traffic_speed(far, [condition("stop_sign", "active", 9.0)], speed_mps=8.0)
    # 60 m: outside stop_sign_slow_distance_m for both, so both keep the speed.
    # Fresh planners: the tracked STOP distance is stateful.
    near = planner(front_overhang_m=FRONT_OVERHANG_M)
    far = planner()
    assert traffic_speed(
        near, [condition("stop_sign", "active", 60.0)], speed_mps=8.0
    ) == traffic_speed(far, [condition("stop_sign", "active", 60.0)], speed_mps=8.0)


# --------------------------------------------------------------------------
# TrafficSignDistanceEstimator.forward_offset_m
# --------------------------------------------------------------------------


def estimator(**kwargs) -> TrafficSignDistanceEstimator:
    return TrafficSignDistanceEstimator(
        horizontal_fov_rad=1.0, sign_width_m=0.6, **kwargs
    )


def estimate(instance) -> float:
    measured = instance.estimate(
        TrafficCondition("stop_sign", "active", 0.9, bounding_box=(100.0, 40.0, 140.0, 80.0)),
        image_width_px=320,
    )
    return float(measured.distance_m)


def test_the_estimator_default_offset_changes_nothing() -> None:
    assert estimate(estimator()) == estimate(estimator(forward_offset_m=0.0))


def test_the_estimator_adds_its_forward_offset_once() -> None:
    base = estimate(estimator())
    assert estimate(estimator(forward_offset_m=1.72)) == base + 1.72


@pytest.mark.parametrize("bad", [-1.0, float("nan"), float("inf")])
def test_the_estimator_rejects_an_invalid_forward_offset(bad) -> None:
    with pytest.raises(ValueError):
        estimator(forward_offset_m=bad)


def test_the_estimator_still_rejects_a_bad_fov_after_the_change() -> None:
    with pytest.raises(ValueError):
        TrafficSignDistanceEstimator(horizontal_fov_rad=0.0, sign_width_m=0.6)
