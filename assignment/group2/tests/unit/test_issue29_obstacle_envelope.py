"""Issue #29 round 4: the optional kinematic obstacle envelope.

The envelope is the pre-registered tightening of section 3.4: with
obstacle_envelope_decel_mps2 = a, a non-zero obstacle speed target is capped by
sqrt(2 * a * max(0, clearance - stop_distance_m)). The default (None) must keep
the legacy rule bit-identical, the envelope may only lower a target, it reaches
zero exactly at the stop threshold, and it never releases a hysteresis hold.
"""
from __future__ import annotations

import math

import pytest

from group2_autonomy.core import Detection, PerceptionResult
from group2_autonomy.planning.basic_planner import BasicPlanner

CRUISE_MPS = 25.0
STOP_M = 5.0
SLOW_M = 10.0
FRONT_OVERHANG_M = 3.6775
CLEARANCES = (4.0, 4.9, 5.0, 5.2, 5.5, 6.0, 6.6, 7.5, 9.0, 9.99, 10.0, 10.5, 12.0, 20.0)


def _planner(**kwargs) -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=CRUISE_MPS, minimum_speed_mps=1.0,
                        slow_distance_m=SLOW_M, stop_distance_m=STOP_M,
                        stop_hysteresis_m=1.0, front_overhang_m=FRONT_OVERHANG_M,
                        **kwargs)


def _perception(clearance_m: float) -> PerceptionResult:
    detection = Detection(bounding_box=(0.0, 0.0, 1.0, 1.0), class_name="vehicle",
                          confidence=0.6,
                          distance_m=max(0.0, clearance_m) + FRONT_OVERHANG_M,
                          lateral_bounds_m=(-0.9, 0.9), corridor_confirmed=True,
                          geometry_source="lidar")
    return PerceptionResult(timestamp=0.0, detections=(detection,),
                            hazard_detections=(detection,))


def _legacy_speed(clearance_m: float) -> float:
    if clearance_m <= STOP_M:
        return 0.0
    if clearance_m >= SLOW_M:
        return CRUISE_MPS
    ratio = (clearance_m - STOP_M) / (SLOW_M - STOP_M)
    return max(1.0, CRUISE_MPS * ratio)


def _envelope(clearance_m: float, decel: float) -> float:
    return math.sqrt(2.0 * decel * max(0.0, clearance_m - STOP_M))


def test_default_none_keeps_the_legacy_rule_bit_identical() -> None:
    # A fresh planner per clearance: the stop state is latched between calls.
    assert _planner().obstacle_envelope_decel_mps2 is None
    for clearance in CLEARANCES:
        planner = _planner()
        speed = float(planner._speed_from_obstacles(_perception(clearance), None))
        # The distance is carried as clearance + overhang and comes back through
        # the subtraction, so the comparison allows 1e-12 of float noise.
        assert speed == pytest.approx(_legacy_speed(clearance), rel=0.0, abs=1e-12), clearance


def test_the_envelope_only_ever_lowers_the_target() -> None:
    for decel in (1.0, 2.5, 5.0):
        planner = _planner(obstacle_envelope_decel_mps2=decel)
        for clearance in CLEARANCES:
            speed = float(planner._speed_from_obstacles(_perception(clearance), None))
            assert speed <= _legacy_speed(clearance) + 1e-12, (decel, clearance)
            if clearance > STOP_M:
                assert speed <= _envelope(clearance, decel) + 1e-12, (decel, clearance)


def test_the_envelope_reaches_zero_at_the_stop_threshold() -> None:
    for clearance in (STOP_M, STOP_M - 0.5):
        planner = _planner(obstacle_envelope_decel_mps2=2.5)
        assert float(planner._speed_from_obstacles(_perception(clearance), None)) == 0.0
    # Just above the threshold the stop rule does not fire (fresh planner), so
    # the envelope is the only thing that can keep the car slow.
    planner = _planner(obstacle_envelope_decel_mps2=2.5)
    assert 0.0 < float(planner._speed_from_obstacles(
        _perception(STOP_M + 0.01), None)) < 0.3


def test_the_envelope_binds_before_the_slow_band() -> None:
    planner = _planner(obstacle_envelope_decel_mps2=2.5)
    # At 10 m the legacy rule is still at cruise; the envelope already asks for
    # 5 m/s, which is what makes the 8 m/s approach stoppable.
    assert float(planner._speed_from_obstacles(_perception(10.0), None)) == pytest.approx(5.0)
    assert float(planner._speed_from_obstacles(_perception(12.0), None)) == pytest.approx(
        math.sqrt(5.0 * 7.0))


def test_the_envelope_does_not_release_a_hysteresis_hold() -> None:
    planner = _planner(obstacle_envelope_decel_mps2=2.5)
    assert float(planner._speed_from_obstacles(_perception(5.0), None)) == 0.0
    # Inside the 1 m hysteresis band the stop is retained, envelope or not.
    assert float(planner._speed_from_obstacles(_perception(5.5), None)) == 0.0
    released = float(planner._speed_from_obstacles(_perception(6.1), None))
    assert 0.0 < released <= _envelope(6.1, 2.5) + 1e-12


def test_a_scan_free_cycle_ignores_the_envelope() -> None:
    planner = _planner(obstacle_envelope_decel_mps2=2.5)
    perception = PerceptionResult(timestamp=0.0, detections=())
    assert float(planner._speed_from_obstacles(perception, None)) == CRUISE_MPS


@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf")])
def test_invalid_envelope_values_are_rejected(value: float) -> None:
    with pytest.raises(ValueError):
        _planner(obstacle_envelope_decel_mps2=value)
