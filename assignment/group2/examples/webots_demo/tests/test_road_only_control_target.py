"""Pipeline-level checks that one cycle has one control target (no Webots needed).

The road-only boundary used to be applied *after* the controller: a hook rebuilt the path with a
lower target, called the controller a second time, and returned a command that no longer matched
the PlannedPath the pipeline reported. These tests pin the corrected wiring:

* the planner returns a path whose target is already min(planner target, boundary cap);
* the controller computes exactly once per cycle, from that returned path;
* the target the controller receives equals the returned path and the planner's record;
* the legacy mode keeps no boundary and no diagnostic record.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
if str(CONTROLLER_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROLLER_DIR))

import road_only_config as cfg
from demo_pipeline import run_autonomy_step

from group2_autonomy.control import BasicController
from group2_autonomy.core import LaneResult, PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner

REPORTED_REFERENCE_Y_M = -207.30


class _Adapter:
    """Minimal simulator adapter: fixed frame and state, records applied commands."""

    def __init__(self, state):
        self.frame = object()
        self.state = state
        self.commands = []

    def read_frame(self):
        return self.frame

    def read_vehicle_state(self):
        return self.state

    def apply_control(self, command):
        self.commands.append(command)


class _Perception:
    """Perception module returning a prepared result; it does not inspect the frame."""

    def __init__(self, result):
        self.result = result

    def process(self, _frame):
        return self.result


class _CountingController:
    """Real controller plus a record of every path it was asked to compute."""

    def __init__(self):
        self.inner = BasicController()
        self.paths = []

    def compute(self, state, path):
        self.paths.append(path)
        return self.inner.compute(state, path)


class _ForbiddenAdapterHook:
    """Stands in for the removed post-controller hook: it must never be called."""

    def __init__(self):
        self.calls = 0

    def __call__(self, state, path, command):
        self.calls += 1
        raise AssertionError("a post-controller hook must not run in road-only mode")


def _lane(points, confidence=0.95):
    return LaneResult(centreline=tuple(points), confidence=confidence,
                      lateral_offset_m=0.0, heading_error_rad=0.0)


def _straight(offset=0.0, count=11, step=2.0):
    return tuple((index * step, offset) for index in range(count))


def _state(t, x=0.0, y=0.0, speed=5.0):
    return VehicleState(speed_mps=speed, position=(x, y), heading_rad=0.0,
                        yaw_rate_rad_s=0.0, timestamp=t)


def _perception(t):
    return PerceptionResult(timestamp=t, lane_result=_lane(_straight()),
                            segmentation_result=None, detections=())


def _road_only_planner():
    return BasicPlanner(**cfg.road_only_planner_options())


def _warm(planner, count=8):
    for index in range(count):
        t = round(0.1 * index, 6)
        planner.plan(_state(t, x=0.1 * index), _perception(t))
    return round(0.1 * (count - 1), 6)


def test_the_controller_computes_once_per_cycle_from_the_returned_path():
    planner = _road_only_planner()
    start = _warm(planner)
    controller = _CountingController()
    hook = _ForbiddenAdapterHook()
    adapter = _Adapter(_state(round(start + 0.1, 6), y=REPORTED_REFERENCE_Y_M))

    for step in range(3):
        t = round(start + 0.1 * (step + 1), 6)
        adapter.state = _state(t, y=REPORTED_REFERENCE_Y_M)
        _, _, _, path, command = run_autonomy_step(
            adapter, _Perception(_perception(t)), planner, controller,
            control_command_adapter=None,
        )
        # One controller call per cycle, on the path the pipeline reports.
        assert controller.paths[-1] is path
        # The target the controller used is the one the planner recorded and the path carries.
        assert path.target_speed_mps == pytest.approx(
            planner.last_road_only_boundary["final_target_mps"])
        assert adapter.commands[-1] is command

    assert len(controller.paths) == 3
    assert hook.calls == 0


def test_the_target_the_controller_receives_is_the_final_target_not_the_planner_target():
    planner = _road_only_planner()
    start = _warm(planner)
    controller = _CountingController()
    adapter = _Adapter(_state(round(start + 0.1, 6), y=REPORTED_REFERENCE_Y_M))
    _, _, _, path, _ = run_autonomy_step(
        adapter, _Perception(_perception(round(start + 0.1, 6))), planner, controller)
    boundary = planner.last_road_only_boundary
    assert boundary["planner_target_mps"] > boundary["boundary_cap_mps"]
    assert path.target_speed_mps == pytest.approx(boundary["boundary_cap_mps"])
    assert path.target_speed_mps == pytest.approx(2.877, abs=1e-3)
    assert controller.paths[0].target_speed_mps == pytest.approx(2.877, abs=1e-3)


def test_the_legacy_mode_keeps_no_boundary_and_one_controller_call():
    planner = BasicPlanner()
    controller = _CountingController()
    adapter = _Adapter(_state(1.0))
    _, _, _, path, command = run_autonomy_step(
        adapter, _Perception(_perception(1.0)), planner, controller)
    assert planner.last_road_only_boundary == {}
    assert len(controller.paths) == 1
    assert controller.paths[0] is path
    assert command is adapter.commands[-1]


def test_the_boundary_never_edits_the_waypoints_the_pipeline_reports():
    planner = _road_only_planner()
    start = _warm(planner)
    controller = _CountingController()
    adapter = _Adapter(_state(round(start + 0.1, 6), y=REPORTED_REFERENCE_Y_M))
    _, _, _, path, _ = run_autonomy_step(
        adapter, _Perception(_perception(round(start + 0.1, 6))), planner, controller)
    # The path the controller saw is byte-for-byte the path the pipeline returned.
    assert controller.paths[0].waypoints == path.waypoints
    assert planner.last_road_only_boundary["front_remaining_m"] == pytest.approx(5.6225,
                                                                               abs=1e-4)
