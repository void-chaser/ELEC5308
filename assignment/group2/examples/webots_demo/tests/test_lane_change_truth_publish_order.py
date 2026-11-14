"""Truth publisher ordering for Issue #22: measure, publish, then command."""
from __future__ import annotations

import ast
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
CONTROLLERS = REPO / "examples" / "webots_demo" / "controllers"
sys.path.insert(0, str(CONTROLLERS / "lane_change_truth"))

from lane_change_scenario_runtime import LaneChangeScenarioRuntime


class _VelocityNode:
    """Fake Supervisor Solid: a command is echoed until the next physics step."""

    def __init__(self, physical_speed=0.0):
        self.physical_speed = float(physical_speed)
        self.commanded_speed = None
        self.commands = []
        self.x_m = 0.0

    def getField(self, name):
        assert name == "translation"
        return SimpleNamespace(getSFVec3f=lambda: [self.x_m, 0.0, 0.0])

    def getVelocity(self):
        speed = (self.physical_speed if self.commanded_speed is None
                 else self.commanded_speed)
        return [speed, 0.0, 0.0, 0.0, 0.0, 0.0]

    def setVelocity(self, velocity):
        self.commands.append(float(velocity[0]))
        self.commanded_speed = float(velocity[0])

    def step(self, delta_t, decay=0.98):
        if self.commanded_speed is not None:
            self.physical_speed = self.commanded_speed * decay
            self.commanded_speed = None
        self.x_m += self.physical_speed * delta_t


def _dynamic_actor():
    return {
        "def": "GRID_PARKED_001",
        "control_mode": "physics_solid_constant_velocity",
        "position": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.65, "heading_rad": 0.0},
        "velocity": {"speed_mps": 15.0, "lane_tangent_xy": [1.0, 0.0]},
    }


def _fake_runtime(tmp_path, actors, nodes):
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime.config = {"actors": actors}
    runtime.supervisor = SimpleNamespace(getFromDef=nodes.get)
    runtime.run_id = "fake-run"
    runtime.scenario_id = "fake-scenario"
    runtime.motion = (tmp_path / "actor_motion.jsonl").open("w", encoding="utf-8", newline="\n")
    runtime._last_motion_at = -math.inf
    runtime._last_position = None
    runtime._recent_motion = []
    runtime._last_velocity_command_at = None
    return runtime


def _motion_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def _read_packet_actor(node):
    # Mirrors lane_change_truth.make_snapshot: same translation/velocity reads.
    position = node.getField("translation").getSFVec3f()
    velocity = node.getVelocity()
    return {"x_m": float(position[0]), "y_m": float(position[1]),
            "vx_mps": float(velocity[0]), "vy_mps": float(velocity[1])}


def test_truth_packet_publishes_the_measured_actor_sample_not_the_command(tmp_path):
    node = _VelocityNode(physical_speed=0.0)
    runtime = _fake_runtime(tmp_path, [_dynamic_actor()], {"GRID_PARKED_001": node})
    motion_path = Path(runtime.motion.name)
    samples = []
    try:
        for timestamp in (0.0, 0.06, 0.12):
            runtime._drive_actors_and_log(timestamp)
            samples.append((timestamp, _read_packet_actor(node)))
            runtime.after_publish(timestamp)
            node.step(0.06)
    finally:
        runtime.motion.close()

    rows = _motion_rows(motion_path)
    assert [row["simulation_time_s"] for row in rows] == [0.0, 0.06, 0.12]
    for row, (_timestamp, packet) in zip(rows, samples):
        assert abs(row["supervisor_velocity_xy_mps"][0] - packet["vx_mps"]) <= 1e-6
        assert abs(row["position_xy_m"][0] - packet["x_m"]) <= 1e-6
    # 15 m/s commanded, 14.70 m/s measured after the 2 % contact loss.
    assert rows[1]["velocity_along_lane_mps"] == pytest.approx(14.7, abs=1e-6)
    assert rows[1]["position_derivative_along_lane_mps"] == pytest.approx(14.7, abs=1e-6)
    assert abs(rows[1]["velocity_along_lane_mps"] - 15.0) > 0.1
    assert node.commands == [15.0, 15.0, 15.0]


def test_commanding_before_the_packet_is_the_negative_control(tmp_path):
    """Legacy order: measure, log, setVelocity, then make_snapshot."""
    node = _VelocityNode(physical_speed=0.0)
    runtime = _fake_runtime(tmp_path, [_dynamic_actor()], {"GRID_PARKED_001": node})
    motion_path = Path(runtime.motion.name)
    try:
        runtime._drive_actors_and_log(0.0)
        runtime.after_publish(0.0)
        node.step(0.06)
        runtime._drive_actors_and_log(0.06)
        runtime.after_publish(0.06)          # legacy: command before publishing
        packet = _read_packet_actor(node)     # make_snapshot reads the echo
    finally:
        runtime.motion.close()

    row = _motion_rows(motion_path)[-1]
    assert packet["vx_mps"] == pytest.approx(15.0)
    # The verifier rejects any packet/motion difference above 1e-4.
    assert abs(row["supervisor_velocity_xy_mps"][0] - packet["vx_mps"]) > 1e-4


def test_stationary_and_parked_actors_never_receive_velocity_commands(tmp_path):
    parked = _VelocityNode()
    stationary = _VelocityNode()
    actors = [
        {"def": "PARKED", "control_mode": "parked_proto",
         "position": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.65, "heading_rad": 0.0}},
        {"def": "STATIONARY", "control_mode": "physics_solid_stationary",
         "position": {"x_m": 2.0, "y_m": 0.0, "z_m": 0.65, "heading_rad": 0.0}},
    ]
    runtime = _fake_runtime(tmp_path, actors, {"PARKED": parked, "STATIONARY": stationary})
    motion_path = Path(runtime.motion.name)
    try:
        runtime._drive_actors_and_log(0.0)
        runtime.after_publish(0.0)
        runtime.after_publish(0.1)
    finally:
        runtime.motion.close()

    assert parked.commands == []
    assert stationary.commands == []
    assert _motion_rows(motion_path) == []


PUBLISHER = CONTROLLERS / "lane_change_truth" / "lane_change_truth.py"


def _main_call_lines(source):
    """Line numbers of the four ordering calls inside the controller main()."""
    tree = ast.parse(source)
    main = next((node for node in tree.body
                 if isinstance(node, ast.FunctionDef) and node.name == "main"), None)
    assert main is not None, "lane_change_truth.main not found"
    found = {}
    for node in ast.walk(main):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        key = None
        if isinstance(func, ast.Name) and func.id == "make_snapshot":
            key = "make_snapshot"
        elif isinstance(func, ast.Attribute) and isinstance(func.value, ast.Name):
            if func.value.id == "runtime":
                key = {"tick": "runtime.tick",
                       "after_publish": "runtime.after_publish"}.get(func.attr)
            elif func.value.id == "emitter" and func.attr == "send":
                key = "emitter.send"
        if key is not None:
            found.setdefault(key, []).append(node.lineno)
    return found


def _assert_publish_order(source):
    lines = _main_call_lines(source)
    for key in ("runtime.tick", "make_snapshot", "emitter.send", "runtime.after_publish"):
        assert len(lines.get(key, [])) == 1, f"{key} must appear exactly once in main()"
    assert (lines["runtime.tick"][0] < lines["make_snapshot"][0]
            < lines["emitter.send"][0] < lines["runtime.after_publish"][0]), \
        "main() order must be tick < make_snapshot < emitter.send < after_publish"


def _move_after_publish_before_snapshot(source):
    """Return the same controller with the command block moved before the packet."""
    tree = ast.parse(source)
    main = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == "main")
    after_if = next(
        node for node in ast.walk(main)
        if isinstance(node, ast.If)
        and any(isinstance(child, ast.Call)
                and isinstance(child.func, ast.Attribute)
                and child.func.attr == "after_publish"
                for child in ast.walk(node))
    )
    snapshot_with = next(
        node for node in ast.walk(main)
        if isinstance(node, ast.With)
        and any(isinstance(child, ast.Call)
                and isinstance(child.func, ast.Name)
                and child.func.id == "make_snapshot"
                for child in ast.walk(node))
    )
    lines = source.splitlines(keepends=True)
    block = lines[after_if.lineno - 1:after_if.end_lineno]
    remaining = lines[:after_if.lineno - 1] + lines[after_if.end_lineno:]
    removed = after_if.end_lineno - after_if.lineno + 1
    insert_at = snapshot_with.lineno - 1
    if after_if.lineno < snapshot_with.lineno:
        insert_at -= removed
    return "".join(remaining[:insert_at] + block + remaining[insert_at:])


def test_main_loop_measures_then_publishes_then_commands():
    source = PUBLISHER.read_text(encoding="utf-8")
    _assert_publish_order(source)


def test_order_check_rejects_after_publish_moved_before_the_packet():
    source = PUBLISHER.read_text(encoding="utf-8")
    mutated = _move_after_publish_before_snapshot(source)
    assert mutated != source
    with pytest.raises(AssertionError, match="order must be"):
        _assert_publish_order(mutated)
