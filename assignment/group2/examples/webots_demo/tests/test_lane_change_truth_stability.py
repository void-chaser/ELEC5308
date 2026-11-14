"""Stability-window regression tests for the dynamic-rear trigger."""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
CONTROLLERS = REPO / "examples" / "webots_demo" / "controllers"
sys.path.insert(0, str(CONTROLLERS / "lane_change_truth"))

from lane_change_scenario_runtime import (
    MOTION_LOG_PERIOD_S,
    LaneChangeScenarioRuntime,
)

CONDITION = {
    "rear_speed_mps": 12.0,
    "speed_tolerance_mps": 0.5,
    "derivative_tolerance_mps": 1.0,
    "stable_window_s": 0.5,
}


def _rows(times, speeds=None):
    speeds = speeds or [12.0] * len(times)
    return [{"def": "GRID_PARKED_001", "simulation_time_s": time,
             "velocity_along_lane_mps": speed,
             "position_derivative_along_lane_mps": speed}
            for time, speed in zip(times, speeds)]


def _stable(rows):
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime._recent_motion = rows
    return runtime._actor_speed_stable("GRID_PARKED_001", CONDITION)


def _legacy_stable(rows):
    window = 0.5
    end = rows[-1]["simulation_time_s"]
    samples = [row for row in rows if end - row["simulation_time_s"] <= window]
    if len(samples) < 3 or samples[0]["simulation_time_s"] > end - window:
        return False
    return all(abs(row["velocity_along_lane_mps"] - 12.0) <= 0.5
               and abs(row["position_derivative_along_lane_mps"] - 12.0) <= 1.0
               for row in samples)


def test_full_window_at_motion_cadence_is_accepted():
    rows = _rows([round(index * 0.06, 2) for index in range(10)])
    assert _stable(rows) is True
    assert _stable(_rows([round(index * MOTION_LOG_PERIOD_S, 3) for index in range(11)])) is True


def test_legacy_predicate_rejects_the_same_full_window():
    rows = _rows([round(index * 0.06, 2) for index in range(10)])
    assert _legacy_stable(rows) is False


def test_two_samples_are_not_enough():
    assert _stable(_rows([0.48, 0.54])) is False


def test_speed_outside_tolerance_is_rejected():
    rows = _rows([round(index * 0.06, 2) for index in range(10)])
    rows[5]["velocity_along_lane_mps"] = 12.6
    rows[5]["position_derivative_along_lane_mps"] = 12.6
    assert _stable(rows) is False


def test_sample_hole_longer_than_two_periods_is_rejected():
    assert _stable(_rows([0.3, 0.36, 0.42, 0.62])) is False


def test_history_shorter_than_the_window_is_rejected():
    assert _stable(_rows([0.3, 0.36, 0.42, 0.48])) is False
