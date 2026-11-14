"""Reproduce the R1 before/after packet speed from the fake Supervisor model."""
from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "examples/webots_demo/controllers/lane_change_truth"))
from lane_change_scenario_runtime import LaneChangeScenarioRuntime  # noqa: E402

OUT = Path(__file__).resolve().parent / "r1_fake_scenario_table.json"
STEP_S = 0.06
DECAY = 0.98
COMMAND_MPS = 15.0


class Node:
    def __init__(self):
        self.physical = 0.0
        self.command = None
        self.x = 0.0

    def getField(self, name):
        assert name == "translation"
        return SimpleNamespace(getSFVec3f=lambda: [self.x, 0.0, 0.0])

    def getVelocity(self):
        speed = self.physical if self.command is None else self.command
        return [speed, 0.0, 0.0, 0.0, 0.0, 0.0]

    def setVelocity(self, velocity):
        self.command = float(velocity[0])

    def step(self):
        if self.command is not None:
            self.physical = self.command * DECAY
            self.command = None
        self.x += self.physical * STEP_S


def runtime_for(tmp_path):
    runtime = object.__new__(LaneChangeScenarioRuntime)
    runtime.config = {"actors": [{
        "def": "GRID_PARKED_001",
        "control_mode": "physics_solid_constant_velocity",
        "position": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.65, "heading_rad": 0.0},
        "velocity": {"speed_mps": COMMAND_MPS, "lane_tangent_xy": [1.0, 0.0]},
    }]}
    node = Node()
    runtime.supervisor = SimpleNamespace(getFromDef={"GRID_PARKED_001": node}.get)
    runtime.run_id = "r1-fake"
    runtime.scenario_id = "r1-fake"
    runtime.motion = tmp_path.open("w", encoding="utf-8", newline="\n")
    runtime._last_motion_at = -math.inf
    runtime._last_position = None
    runtime._recent_motion = []
    runtime._last_velocity_command_at = None
    return runtime, node


def sample(runtime, node, published):
    return {"published_speed_mps": float(published[0]),
            "motion_speed_mps": float(runtime._recent_motion[-1]["velocity_along_lane_mps"])}


def run(tmp_path, legacy):
    runtime, node = runtime_for(tmp_path)
    rows = []
    try:
        for timestamp in (0.0, 0.06, 0.12, 0.18, 0.24):
            runtime._drive_actors_and_log(timestamp)
            if legacy:
                runtime.after_publish(timestamp)
                published = node.getVelocity()
            else:
                published = node.getVelocity()
                runtime.after_publish(timestamp)
            rows.append({"simulation_time_s": timestamp, **sample(runtime, node, published)})
            node.step()
    finally:
        runtime.motion.close()
    return rows


def main():
    fixed = run(Path(OUT).with_name("tmp-fixed.jsonl"), legacy=False)
    legacy = run(Path(OUT).with_name("tmp-legacy.jsonl"), legacy=True)
    table = []
    for old, new in zip(legacy[1:], fixed[1:]):
        table.append({
            "simulation_time_s": new["simulation_time_s"],
            "commanded_mps": COMMAND_MPS,
            "legacy_packet_mps": old["published_speed_mps"],
            "legacy_motion_mps": old["motion_speed_mps"],
            "legacy_abs_error_mps": round(abs(old["published_speed_mps"]
                                            - old["motion_speed_mps"]), 6),
            "fixed_packet_mps": new["published_speed_mps"],
            "fixed_motion_mps": new["motion_speed_mps"],
            "fixed_abs_error_mps": round(abs(new["published_speed_mps"]
                                           - new["motion_speed_mps"]), 9),
        })
    payload = {
        "model": "fake Supervisor Solid; setVelocity is echoed by getVelocity until the next step; physics = 0.98 x command",
        "oracle_tolerance_mps": 1e-4,
        "rows": table,
        "legacy_correlated_samples": sum(row["legacy_abs_error_mps"] <= 1e-4 for row in table),
        "fixed_correlated_samples": sum(row["fixed_abs_error_mps"] <= 1e-4 for row in table),
    }
    OUT.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    for key in ("tmp-fixed.jsonl", "tmp-legacy.jsonl"):
        path = Path(OUT).with_name(key)
        if path.exists():
            path.unlink()
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
