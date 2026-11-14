"""Issue #31 phase 3: the trace records the IMU pitch, shadow only."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[2]
CONTROLLER = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
if str(CONTROLLER) not in sys.path:
    sys.path.insert(0, str(CONTROLLER))

import group2_demo


def _record(**overrides):
    arguments = {
        "run_id": "run",
        "scenario_id": "scenario",
        "state": SimpleNamespace(
            timestamp=1.0,
            position=(0.0, 0.0),
            heading_rad=0.0,
            speed_mps=0.0,
        ),
        "observation_diagnostics": {},
        "builder_denial": None,
        "gate": {},
        "path": SimpleNamespace(
            emergency_stop=False,
            waypoints=((0.0, 0.0), (1.0, 0.0)),
            timestamp=1.0,
            target_speed_mps=0.0,
        ),
        "command": SimpleNamespace(steering=0.0, throttle=0.0, brake=0.0),
        "planner_state": "IDLE",
        "completion_feedback": None,
        "planner_world_path": None,
        "planner_change_identity": None,
    }
    arguments.update(overrides)
    return group2_demo._lane_change_trace_record(**arguments)


def test_the_trace_row_carries_a_finite_pitch() -> None:
    row = _record(imu_pitch_rad=0.043)
    assert "imu_pitch_rad" in row
    assert row["imu_pitch_rad"] == 0.043
    assert math.isfinite(row["imu_pitch_rad"])


def test_a_missing_pitch_is_none_and_not_zero() -> None:
    row = _record()
    assert "imu_pitch_rad" in row
    assert row["imu_pitch_rad"] is None


def test_a_non_finite_pitch_is_recorded_as_none() -> None:
    assert _record(imu_pitch_rad=float("nan"))["imu_pitch_rad"] is None
    assert _record(imu_pitch_rad=float("inf"))["imu_pitch_rad"] is None


def test_the_reader_returns_the_second_imu_component() -> None:
    adapter = SimpleNamespace(
        imu=SimpleNamespace(getRollPitchYaw=lambda: [0.1, -0.037, 1.2])
    )
    assert group2_demo._imu_pitch_rad(adapter) == -0.037


def test_the_reader_returns_none_without_an_imu() -> None:
    assert group2_demo._imu_pitch_rad(SimpleNamespace()) is None
    assert group2_demo._imu_pitch_rad(SimpleNamespace(imu=None)) is None


def test_the_reader_returns_none_when_the_device_raises() -> None:
    def broken():
        raise RuntimeError("device missing")

    # A shadow field must never take the control loop down with it.
    adapter = SimpleNamespace(imu=SimpleNamespace(getRollPitchYaw=broken))
    assert group2_demo._imu_pitch_rad(adapter) is None


def test_the_reader_returns_none_for_a_malformed_reading() -> None:
    adapter = SimpleNamespace(imu=SimpleNamespace(getRollPitchYaw=lambda: [0.0]))
    assert group2_demo._imu_pitch_rad(adapter) is None
    adapter = SimpleNamespace(
        imu=SimpleNamespace(getRollPitchYaw=lambda: [0.0, "x", 0.0])
    )
    assert group2_demo._imu_pitch_rad(adapter) is None

