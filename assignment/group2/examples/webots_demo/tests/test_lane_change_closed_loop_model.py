"""Command-driven bicycle-model checks for the navigation stopping gate.

This is a bounded model test. Its acceleration and braking response are
independent assumptions and must be checked against Webots before acceptance.
"""
from __future__ import annotations

import math
import sys
from collections import deque
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
CONTROLLER = ROOT / "examples" / "webots_demo" / "controllers" / "group2_demo"
sys.path.insert(0, str(CONTROLLER))

from navigation_guidance import make_instruction
from navigation_planner_bridge import (
    FRONT_SWEEP_M,
    GEOMETRIC_STOP_MARGIN_M,
    REAR_SWEEP_M,
    VEHICLE_BODY_WIDTH_M,
    WAIT_CLEARANCE_M,
    NavigationPlannerBridge,
)

from group2_autonomy.control import BasicController
from group2_autonomy.core import PerceptionResult, VehicleState
from group2_autonomy.planning import BasicPlanner
from group2_autonomy.planning.lane_change import TargetLaneObservation

DT_S = 0.02
COMMAND_DELAY_S = 0.20
THROTTLE_ACCELERATION_MPS2 = 2.0
BRAKE_DECELERATION_MPS2 = 4.0
WHEELBASE_M = 2.995
BOUNDARY_KEY = "model:test-dashed-white-boundary"


def _route(edge_distance_m: float) -> dict:
    source_x = edge_distance_m
    source_station = 20.0 + source_x
    source_lane_points = []
    x = 0.0
    while x < source_x - 1e-8:
        source_lane_points.append((x, f"source_lane_{len(source_lane_points)}"))
        x += 3.0
    source_lane_points.append((source_x, "source"))
    waypoints = [
        {"id": point_id, "x": point_x, "y": 0.0, "heading_rad": 0.0,
         "lane_id": "R:F0", "direction": "F", "road_s_m": 20.0 + point_x}
        for point_x, point_id in source_lane_points
    ]
    waypoints.append(
        {"id": "target", "x": source_x, "y": 3.5, "heading_rad": 0.0,
         "lane_id": "R:F1", "direction": "F", "road_s_m": source_station}
    )
    target_lane_points = []
    x = source_x + 3.0
    while x < source_x + 35.0 - 1e-8:
        target_lane_points.append((x, f"target_lane_{len(target_lane_points)}"))
        x += 3.0
    target_lane_points.append((source_x + 35.0, "destination"))
    waypoints.extend(
        {"id": point_id, "x": point_x, "y": 3.5, "heading_rad": 0.0,
         "lane_id": "R:F1", "direction": "F", "road_s_m": 20.0 + point_x}
        for point_x, point_id in target_lane_points
    )
    edges = [
        {"from": source_lane_points[index][1],
         "to": source_lane_points[index + 1][1], "type": "follow",
         "from_lane_id": "R:F0", "to_lane_id": "R:F0"}
        for index in range(len(source_lane_points) - 1)
    ]
    edge_key = f"1:{len(edges)}:source->target:change_left"
    edges.append(
        {"from": "source", "to": "target", "type": "change_left",
         "from_lane_id": "R:F0", "to_lane_id": "R:F1", "crossing_side": "left",
         "route_epoch": 1, "edge_key": edge_key,
         "boundary_permission_key": BOUNDARY_KEY,
         "permission_range_m": [0.0, 100.0],
         "crossing_range_m": [0.0, 125.0],
         "source_road_s_m": source_station, "direction": "F"}
    )
    target_ids = ["target", *(point_id for _, point_id in target_lane_points)]
    edges.extend(
        {"from": first, "to": second, "type": "follow",
         "from_lane_id": "R:F1", "to_lane_id": "R:F1"}
        for first, second in pairwise(target_ids)
    )
    return {
        "route_epoch": 1,
        "destination_id": "MODEL_DESTINATION",
        "arrival_tolerance_m": 0.85,
        "waypoints": waypoints,
        "edges": edges,
    }


def _footprint(state: VehicleState) -> tuple[tuple[float, float], ...]:
    """Conservative rectangular hull of the Webots R2025a BmwX5 body boxes."""
    c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
    local = ((FRONT_SWEEP_M, VEHICLE_BODY_WIDTH_M / 2.0),
             (FRONT_SWEEP_M, -VEHICLE_BODY_WIDTH_M / 2.0),
             (-REAR_SWEEP_M, -VEHICLE_BODY_WIDTH_M / 2.0),
             (-REAR_SWEEP_M, VEHICLE_BODY_WIDTH_M / 2.0))
    return tuple((state.position[0] + c * x - s * y,
                  state.position[1] + s * x + c * y) for x, y in local)


@dataclass
class CommandDrivenVehicle:
    """Kinematic vehicle driven only by delayed BasicController commands."""

    state: VehicleState
    dt_s: float = DT_S
    delay_s: float = COMMAND_DELAY_S
    throttle_acceleration_mps2: float = THROTTLE_ACCELERATION_MPS2
    brake_deceleration_mps2: float = BRAKE_DECELERATION_MPS2
    wheelbase_m: float = WHEELBASE_M
    max_steering_angle_rad: float = 0.5

    def __post_init__(self):
        delay_steps = round(self.delay_s / self.dt_s)
        self.command_queue = deque(
            [SimpleNamespace(throttle=0.0, brake=0.0, steering=0.0)] * delay_steps
        )

    def step(self, command):
        self.command_queue.append(command)
        applied = self.command_queue.popleft()
        acceleration = (float(applied.throttle) * self.throttle_acceleration_mps2
                        - float(applied.brake) * self.brake_deceleration_mps2)
        next_speed = max(0.0, self.state.speed_mps + acceleration * self.dt_s)
        average_speed = 0.5 * (self.state.speed_mps + next_speed)
        steering_angle = float(applied.steering) * self.max_steering_angle_rad
        yaw_rate = average_speed * math.tan(steering_angle) / self.wheelbase_m
        next_heading = self.state.heading_rad + yaw_rate * self.dt_s
        mid_heading = self.state.heading_rad + 0.5 * yaw_rate * self.dt_s
        next_position = (
            self.state.position[0] + average_speed * math.cos(mid_heading) * self.dt_s,
            self.state.position[1] + average_speed * math.sin(mid_heading) * self.dt_s,
        )
        self.state = VehicleState(
            speed_mps=next_speed,
            position=next_position,
            heading_rad=next_heading,
            yaw_rate_rad_s=yaw_rate,
            timestamp=self.state.timestamp + self.dt_s,
        )
        return self.state


class ModelHarness:
    def __init__(self, *, initial_speed_mps: float, edge_distance_m: float = 35.0):
        self.vehicle = CommandDrivenVehicle(VehicleState(
            speed_mps=initial_speed_mps, position=(0.0, 0.0), heading_rad=0.0,
            yaw_rate_rad_s=0.0, timestamp=0.0,
        ))
        self.planner = BasicPlanner(prefer_navigation_route=True, smoothing_window=1)
        self.bridge = NavigationPlannerBridge(self.planner)
        self.controller = BasicController()
        self.route = _route(edge_distance_m)
        self.edge_x = edge_distance_m
        self.edge_station = 20.0 + edge_distance_m
        self.edge_key = next(edge["edge_key"] for edge in self.route["edges"]
                             if edge["type"] == "change_left")
        self.edge_x = edge_distance_m
        self.edge_station = 20.0 + edge_distance_m
        self.route_index = 0
        self.completed: set[str] = set()
        self.history = []
        self.minimum_waiting_body_clearance_m = math.inf

    def _observation(self, mode: str):
        if mode == "missing":
            return None
        state = self.vehicle.state
        lateral = 3.5
        if self.planner.lane_change_state == "EXECUTING":
            target_x, target_y = self.planner._lane_change_target_world
            start_heading = self.planner._lane_change_start_heading
            dx, dy = target_x - state.position[0], target_y - state.position[1]
            alignment = math.cos(state.heading_rad - start_heading)
            lateral = ((-math.sin(start_heading) * dx + math.cos(start_heading) * dy)
                       / alignment)
        return TargetLaneObservation(
            lateral_offset_m=lateral,
            boundary_crossing_allowed=(mode != "blocked"),
            nearest_front_gap_m=None,
            nearest_rear_gap_m=None,
            lane_geometry_valid=True,
            observation_timestamp_s=(state.timestamp - 1.0 if mode == "stale" else state.timestamp),
            from_lane_id="R:F0", to_lane_id="R:F1", change_side="left",
            front_coverage_valid=True, rear_coverage_valid=True,
            front_clear=True, rear_clear=True,
            front_closing_speed_mps=None, rear_closing_speed_mps=None,
            route_epoch=1,
            edge_key=("wrong-edge" if mode == "wrong_identity" else self.edge_key),
            from_waypoint_id="source", to_waypoint_id="target",
            boundary_permission_key=BOUNDARY_KEY,
            observed_source_road_s_m=20.0 + state.position[0],
            observed_direction="F",
        )

    def step(self, evidence: str = "valid"):
        state = self.vehicle.state
        active_identity = self.planner._active_lane_change_identity
        active_edges = ({active_identity[1]}
                        if self.planner.lane_change_state == "EXECUTING" and active_identity
                        else set())
        instruction, index = make_instruction(
            self.route, state, previous_index=self.route_index,
            completed_edge_keys=self.completed,
            active_edge_keys=active_edges,
        )
        self.route_index = max(self.route_index, index)
        self.bridge.set_instruction(instruction)
        perception = PerceptionResult(timestamp=state.timestamp, lane_result=None)
        path = self.bridge.plan(
            state, perception,
            lane_change_observation=self._observation(evidence),
        )
        command = self.controller.compute(state, path)
        authorized = self.planner.lane_change_state == "EXECUTING"
        body = _footprint(state)
        body_front_x = max(point[0] for point in body)
        if not authorized:
            clearance = self.edge_x - body_front_x
            self.minimum_waiting_body_clearance_m = min(
                self.minimum_waiting_body_clearance_m, clearance
            )
        self.history.append({
            "state": state, "instruction": instruction, "path": path,
            "command": command, "planner_state": self.planner.lane_change_state,
            "gate_reason": self.bridge.last_lane_change_gate_reason,
            "body_clearance_m": self.edge_x - body_front_x,
            "evidence": evidence,
        })
        next_state = self.vehicle.step(command)
        feedback = self.bridge.pop_completed_change_edge()
        if feedback is not None:
            self.completed.add(feedback["edge_key"])
        return instruction, path, command, next_state

    def wait_for_safe_stop(self, mode: str = "blocked", max_steps: int = 3000):
        for _ in range(max_steps):
            _, _, _, state = self.step(mode)
            edge_distance = self.edge_x - state.position[0]
            if edge_distance <= GEOMETRIC_STOP_MARGIN_M + 0.15 and state.speed_mps <= 0.08:
                return state
            assert self.planner.lane_change_state == "IDLE"
            assert self.minimum_waiting_body_clearance_m >= WAIT_CLEARANCE_M + 0.35 - 0.05
        raise AssertionError("vehicle did not stop in the source-lane waiting region")


@pytest.mark.parametrize("initial_speed_mps", [0.0, 2.0, 4.0, 6.0, 8.0])
def test_controller_commands_stop_before_change_and_correct_evidence_recovers(initial_speed_mps):
    harness = ModelHarness(initial_speed_mps=initial_speed_mps)
    stopped = harness.wait_for_safe_stop("blocked")
    assert harness.minimum_waiting_body_clearance_m >= WAIT_CLEARANCE_M + 0.35 - 0.05
    assert stopped.speed_mps <= 0.08
    assert any(record["command"].brake > 0.0 for record in harness.history)
    assert any(record["gate_reason"] == "boundary_crossing_not_allowed"
               for record in harness.history)

    for _ in range(5):
        harness.step("valid")
        if harness.planner.lane_change_state == "EXECUTING":
            break
    assert harness.planner.lane_change_state == "EXECUTING"
    assert harness.planner._active_lane_change_identity == (1, harness.edge_key)
    assert harness.history[-1]["path"].waypoints
    # The 8 m/s limit belongs to EXECUTING, not distant approach.
    assert all(record["path"].target_speed_mps <= 8.0
               for record in harness.history
               if record["planner_state"] == "EXECUTING")
    assert all(record["body_clearance_m"] >= WAIT_CLEARANCE_M + 0.35 - 0.05
               for record in harness.history
               if record["planner_state"] != "EXECUTING")


def test_horizon_entry_at_8mps_still_reaches_the_source_wait_gate():
    harness = ModelHarness(initial_speed_mps=8.0, edge_distance_m=45.0)
    stopped = harness.wait_for_safe_stop("blocked")
    assert any(any(edge.edge_key == harness.edge_key for edge in record["instruction"].local_edges)
               for record in harness.history)
    assert stopped.speed_mps <= 0.08
    assert harness.minimum_waiting_body_clearance_m >= WAIT_CLEARANCE_M + 0.35 - 0.05


@pytest.mark.parametrize(("evidence_mode", "expected_reason"), [
    ("stale", "observation_stale"),
    ("wrong_identity", "observation_request_identity_mismatch"),
])
def test_stale_or_wrong_evidence_holds_then_correct_evidence_recovers(
        evidence_mode, expected_reason):
    harness = ModelHarness(initial_speed_mps=4.0)
    harness.wait_for_safe_stop(evidence_mode)
    assert harness.planner.lane_change_state == "IDLE"
    assert harness.bridge.last_lane_change_gate_reason == expected_reason
    for _ in range(5):
        _, path, command, _ = harness.step(evidence_mode)
        assert not path.emergency_stop
        assert command.brake == 0.0
        assert harness.vehicle.state.speed_mps <= 0.08
        assert (harness.edge_x - max(x for x, _ in _footprint(harness.vehicle.state))
                >= WAIT_CLEARANCE_M + 0.35 - 0.05)
        assert harness.planner.lane_change_state == "IDLE"
    assert harness.minimum_waiting_body_clearance_m >= WAIT_CLEARANCE_M + 0.35 - 0.05
    for _ in range(5):
        harness.step("valid")
        if harness.planner.lane_change_state == "EXECUTING":
            break
    assert harness.planner.lane_change_state == "EXECUTING"
    assert harness.planner._active_lane_change_identity == (1, harness.edge_key)


def test_command_delay_exposes_infeasible_initial_condition_and_emergency_braking():
    harness = ModelHarness(initial_speed_mps=8.0, edge_distance_m=15.0)
    emergency_seen = False
    emergency_command_seen = False
    for _ in range(300):
        _, path, command, state = harness.step("missing")
        emergency_seen |= path.emergency_stop
        emergency_command_seen |= (
            path.emergency_stop and command.throttle == 0.0 and command.brake == 1.0
        )
        if state.speed_mps <= 0.08:
            break
    assert emergency_seen
    assert emergency_command_seen
    assert state.speed_mps <= 0.08
    assert harness.edge_x - max(x for x, _ in _footprint(state)) >= WAIT_CLEARANCE_M + 0.35 - 0.05


def test_execution_evidence_loss_brakes_on_frozen_path_then_fresh_evidence_resumes():
    harness = ModelHarness(initial_speed_mps=4.0)
    harness.wait_for_safe_stop("blocked")
    for _ in range(5):
        harness.step("valid")
        if harness.planner.lane_change_state == "EXECUTING":
            break
    assert harness.planner.lane_change_state == "EXECUTING"
    frozen_path = harness.planner._lane_change_world_path

    loss_records = []
    for _ in range(45):  # 0.90 s after the 0.20 s command delay
        _, path, command, _ = harness.step("missing")
        loss_records.append((path, command))
    assert all(path.emergency_stop and path.target_speed_mps == 0.0
               for path, _ in loss_records)
    assert all(command.throttle == 0.0 and command.brake == 1.0
               for _, command in loss_records)
    assert harness.planner.lane_change_state == "EXECUTING"
    assert harness.planner._lane_change_world_path == frozen_path

    recovered = []
    for _ in range(1800):
        instruction, path, _, state = harness.step("valid")
        recovered.append((path, state, instruction.status))
        if (harness.planner.lane_change_state == "IDLE"
                and harness.edge_key in harness.completed):
            break
    assert harness.edge_key in harness.completed, (
        harness.bridge.last_lane_change_gate_reason,
        harness.vehicle.state,
        harness.planner.lane_change_state,
        harness.history[-1]["path"],
    )
    assert any(not path.emergency_stop for path, _, _ in recovered)
    assert all(status in ("NAVIGATING", "ARRIVAL_APPROACH")
               for _, _, status in recovered[:30])


@pytest.mark.parametrize("initial_speed_mps", [8.0, 10.0, 12.0])
def test_80m_horizon_blocked_change_stays_in_source_lane(initial_speed_mps):
    harness = ModelHarness(initial_speed_mps=initial_speed_mps, edge_distance_m=80.0)
    stopped = harness.wait_for_safe_stop("blocked")
    assert stopped.speed_mps <= 0.08
    assert harness.minimum_waiting_body_clearance_m >= WAIT_CLEARANCE_M + 0.35 - 0.05
    assert all(record["planner_state"] == "IDLE" for record in harness.history)
    assert all(record["body_clearance_m"] >= WAIT_CLEARANCE_M + 0.35 - 0.05
               for record in harness.history)
