"""Fault-recovery provenance tests for the truth runtime (fake Supervisor)."""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
CONTROLLERS = REPO / "examples" / "webots_demo" / "controllers"
sys.path.insert(0, str(CONTROLLERS / "lane_change_truth"))

from lane_change_scenario_runtime import LaneChangeScenarioRuntime

EXPORT = "DEF GRID_PARKED_001 ToyotaPriusSimple { translation 1 2 0.65 }"


class _Field:
    def __init__(self, node):
        self.node = node

    def getSFVec3f(self):
        return list(self.node.position)


class _Node:
    def __init__(self, def_name, type_name, position):
        self.def_name = def_name
        self.type_name = type_name
        self.position = list(position)
        self.removed = False

    def getTypeName(self):
        return self.type_name

    def getField(self, name):
        assert name == "translation"
        return _Field(self)

    def exportString(self):
        return (f"DEF {self.def_name} {self.type_name} "
                f"{{ translation {self.position[0]} {self.position[1]} {self.position[2]} }}")

    def remove(self):
        self.removed = True

    def resetPhysics(self):
        pass


class _Children:
    def __init__(self, restore):
        self.restore = restore

    def importMFNodeFromString(self, index, text):
        assert index == -1
        self.restore(text)


class _Supervisor:
    def __init__(self, nodes, restore):
        self.nodes = nodes
        self.time = 0.0
        self.quit_code = None
        self.children = _Children(restore)

    def getFromDef(self, name):
        node = self.nodes.get(name)
        return None if node is None or node.removed else node

    def getRoot(self):
        return type("Root", (), {"getField": lambda self, name: self.supervisor.children})()

    def getTime(self):
        return self.time

    def simulationQuit(self, code):
        self.quit_code = code


def _runtime(tmp_path, supervisor, config):
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime.config = config
    runtime.supervisor = supervisor
    runtime.children = supervisor.children
    runtime.run_id = "fake-run"
    runtime.scenario_id = "fake-recovery"
    runtime._fault_states = {}
    runtime._fault_actor_state = {}
    runtime._replaced_exports = {}
    runtime._inserted_fault_nodes = {}
    runtime._last_trace_record = {}
    runtime._fault_execution_identity = None
    runtime._fault_execution_path = None
    runtime.events = (tmp_path / "supervisor_runtime.jsonl").open(
        "w", encoding="utf-8", newline="\n")
    return runtime


def _fault(fault="remove_registered_actor", actor="GRID_PARKED_001"):
    return {
        "id": "fault-1", "layer": "supervisor_scene_topology", "fault": fault,
        "actor_def": actor, "duration_s": 1.0,
        "start_condition": {"type": "simulation_time", "at_s": 0.0},
        "recovery": "restore",
    }


def _events(runtime):
    path = Path(runtime.events.name)
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def _restore(text):
    match = re.match(r"DEF (\S+) (\S+) \{ translation ([\d.eE+-]+) ([\d.eE+-]+) ([\d.eE+-]+) \}",
                     text)
    assert match, text
    return _Node(match.group(1), match.group(2),
                 (float(match.group(3)), float(match.group(4)), float(match.group(5))))


def test_recovery_reports_success_only_after_getfromdef_returns_the_actor(tmp_path):
    node = _Node("GRID_PARKED_001", "ToyotaPriusSimple", (1.0, 2.0, 0.65))
    nodes = {"GRID_PARKED_001": node}

    def restore(text):
        restored = _restore(text)
        nodes["GRID_PARKED_001"] = restored

    supervisor = _Supervisor(nodes, restore)
    config = {"faults": [_fault()]}
    runtime = _runtime(tmp_path, supervisor, config)
    try:
        assert runtime._fault_active_now(_fault(), 0.0) is True
        assert supervisor.getFromDef("GRID_PARKED_001") is None
        supervisor.time = 1.0
        assert runtime._fault_active_now(_fault(), 1.0) is False
    finally:
        runtime.events.close()
    events = _events(runtime)
    kinds = [event["event"] for event in events]
    assert "fault_started" in kinds and "fault_recovered" in kinds
    assert "fault_recovery_failed" not in kinds
    assert supervisor.quit_code is None
    restored = supervisor.getFromDef("GRID_PARKED_001")
    assert restored.position == [1.0, 2.0, 0.65]
    assert restored.type_name == "ToyotaPriusSimple"


def test_missing_restored_actor_fails_fast_without_recovery_event(tmp_path):
    node = _Node("GRID_PARKED_001", "ToyotaPriusSimple", (1.0, 2.0, 0.65))
    nodes = {"GRID_PARKED_001": node}
    supervisor = _Supervisor(nodes, lambda text: None)
    runtime = _runtime(tmp_path, supervisor, {"faults": [_fault()]})
    try:
        runtime._fault_active_now(_fault(), 0.0)
        supervisor.time = 1.0
        assert runtime._fault_active_now(_fault(), 1.0) is False
    finally:
        runtime.events.close()
    kinds = [event["event"] for event in _events(runtime)]
    assert "fault_recovery_failed" in kinds
    assert "fault_recovered" not in kinds
    assert supervisor.quit_code == 2


@pytest.mark.parametrize("type_name,position", [("LincolnMKZSimple", (1.0, 2.0, 0.65)),
                                                ("ToyotaPriusSimple", (9.0, 9.0, 0.65))])
def test_changed_type_or_pose_is_a_recovery_failure(tmp_path, type_name, position):
    node = _Node("GRID_PARKED_001", "ToyotaPriusSimple", (1.0, 2.0, 0.65))
    nodes = {"GRID_PARKED_001": node}

    def restore(text):
        nodes["GRID_PARKED_001"] = _Node("GRID_PARKED_001", type_name, position)

    supervisor = _Supervisor(nodes, restore)
    runtime = _runtime(tmp_path, supervisor, {"faults": [_fault()]})
    try:
        runtime._fault_active_now(_fault(), 0.0)
        supervisor.time = 1.0
        runtime._fault_active_now(_fault(), 1.0)
    finally:
        runtime.events.close()
    kinds = [event["event"] for event in _events(runtime)]
    assert "fault_recovery_failed" in kinds
    assert "fault_recovered" not in kinds
    assert supervisor.quit_code == 2


def test_unregistered_vehicle_removal_is_verified(tmp_path):
    nodes = {}

    def restore(text):
        if "ISSUE22_UNREGISTERED" in text:
            nodes["ISSUE22_UNREGISTERED"] = _Node("ISSUE22_UNREGISTERED",
                                                  "Issue22DynamicVehicle", (5.0, 6.0, 0.65))

    supervisor = _Supervisor(nodes, restore)
    config = {"faults": [_fault("insert_unregistered_vehicle", "ISSUE22_UNREGISTERED")],
              "lane_change": {"target_lane_reference_xy_m": [5.0, 6.0]},
              "ego": {"initial_pose": {"heading_rad": 0.0}}}
    runtime = _runtime(tmp_path, supervisor, config)
    try:
        runtime._fault_active_now(config["faults"][0], 0.0)
        assert supervisor.getFromDef("ISSUE22_UNREGISTERED") is not None
        supervisor.time = 1.0
        runtime._fault_active_now(config["faults"][0], 1.0)
    finally:
        runtime.events.close()
    kinds = [event["event"] for event in _events(runtime)]
    assert "fault_recovered" in kinds
    assert "fault_recovery_failed" not in kinds
    assert supervisor.getFromDef("ISSUE22_UNREGISTERED") is None
