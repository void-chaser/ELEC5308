"""Shared simulation helpers for the Issue #49 junction module tests.

These helpers are test instruments, not driving code: they synthesise a visual lane for a
declared map lane, advance a simple kinematic bicycle from the real controller commands, and
project a vehicle onto a route. The real BasicPlanner and BasicController are always used.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from group2_autonomy.core import LaneResult, VehicleState

WEBOTS = Path(__file__).resolve().parents[1]
CONTROLLER_DIR = WEBOTS / "controllers" / "group2_demo"
TOOLS_DIR = WEBOTS / "tools"
for _path in (CONTROLLER_DIR, TOOLS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_policy


@dataclass
class SimVehicle:
    x: float
    y: float
    heading_rad: float
    speed_mps: float
    timestamp: float = 0.0

    def state(self) -> VehicleState:
        return VehicleState(
            speed_mps=self.speed_mps,
            position=(self.x, self.y),
            heading_rad=self.heading_rad,
            yaw_rate_rad_s=0.0,
            timestamp=self.timestamp,
        )


def route_pose(plan: Any, station_m: float) -> tuple[float, float, float]:
    """World pose on the route polyline at an arc-length station."""
    points = plan.route_world
    stations = plan.route_stations_m
    station = max(0.0, min(station_m, stations[-1]))
    for index in range(len(stations) - 1):
        if stations[index] <= station <= stations[index + 1]:
            span = stations[index + 1] - stations[index]
            fraction = 0.0 if span <= 1e-12 else (station - stations[index]) / span
            (ax, ay), (bx, by) = points[index], points[index + 1]
            return (ax + fraction * (bx - ax), ay + fraction * (by - ay),
                    math.atan2(by - ay, bx - ax))
    (ax, ay), (bx, by) = points[-2], points[-1]
    return points[-1][0], points[-1][1], math.atan2(by - ay, bx - ax)


def lane_ahead_local(state: VehicleState, lane_points: tuple[tuple[float, float], ...],
                     *, extent_m: float = 24.0, heading_rad: float | None = None,
                     lateral_bias_m: float = 0.0) -> tuple[tuple[float, float], ...]:
    """Declared lane ahead of the vehicle, in the vehicle frame (optional extra heading)."""
    heading = float(state.heading_rad) if heading_rad is None else float(heading_rad)
    x0, y0 = float(state.position[0]), float(state.position[1])
    c, s = math.cos(heading), math.sin(heading)
    local = []
    for x, y in lane_points:
        dx, dy = x - x0, y - y0
        forward = c * dx + s * dy
        lateral = -s * dx + c * dy
        if 0.0 <= forward <= extent_m:
            local.append((forward, lateral + lateral_bias_m))
    return tuple(local)


def lane_result_from_points(points: tuple[tuple[float, float], ...],
                            confidence: float = 0.92) -> LaneResult:
    if len(points) < 2:
        return LaneResult(centreline=(), confidence=confidence)
    first, last = points[0], points[-1]
    heading = math.atan2(last[1] - first[1], last[0] - first[0])
    nearest = min(points, key=lambda point: point[0])
    return LaneResult(
        centreline=tuple(points),
        left_boundary=tuple((f, l + 1.75) for f, l in points),
        right_boundary=tuple((f, l - 1.75) for f, l in points),
        lateral_offset_m=float(nearest[1]),
        heading_error_rad=float(heading),
        confidence=confidence,
    )


def vision_for_state(state: VehicleState, lane_points: tuple[tuple[float, float], ...],
                     *, lateral_bias_m: float = 0.0,
                     heading_offset_rad: float = 0.0,
                     confidence: float = 0.92) -> LaneResult:
    points = lane_ahead_local(
        state, lane_points, lateral_bias_m=lateral_bias_m,
        heading_rad=float(state.heading_rad) + heading_offset_rad)
    return lane_result_from_points(points, confidence)


def advance(vehicle: SimVehicle, command: Any, dt_s: float, *,
            wheelbase_m: float = 3.0, max_steering_angle_rad: float = 0.5,
            throttle_accel_mps2: float = 2.0, brake_decel_mps2: float = 6.0,
            drag_mps2: float = 0.15) -> SimVehicle:
    """Advance a kinematic bicycle by one control period from a ControlCommand."""
    steering_angle = float(command.steering) * max_steering_angle_rad
    acceleration = (throttle_accel_mps2 * float(command.throttle)
                    - brake_decel_mps2 * float(command.brake)
                    - drag_mps2)
    speed = max(0.0, vehicle.speed_mps + acceleration * dt_s)
    yaw_rate = speed * math.tan(steering_angle) / wheelbase_m
    heading = vehicle.heading_rad + yaw_rate * dt_s
    x = vehicle.x + speed * math.cos(heading) * dt_s
    y = vehicle.y + speed * math.sin(heading) * dt_s
    return SimVehicle(x=x, y=y, heading_rad=heading, speed_mps=speed,
                      timestamp=vehicle.timestamp + dt_s)


def connector_lateral_error(plan: Any, state: VehicleState, connector_id: str) -> float | None:
    for segment in plan.segments:
        if segment.connector_id != connector_id:
            continue
        projected = junction_policy._project_world(
            segment.connector_world, float(state.position[0]), float(state.position[1]))
        return None if projected is None else projected[1]
    return None


def lane_of(state: VehicleState, policy: Any) -> tuple[str, str]:
    return policy.expected_lane_for_state()
