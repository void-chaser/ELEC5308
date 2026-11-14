"""Coordinate conventions shared across simulators and navigation code.

Core world frame (metres): horizontal right-handed Cartesian (X east/forward
in the reference map, Y left/north); positive heading is anticlockwise from +X.
Core vehicle-local frame: (forward_m, lateral_m), with lateral positive left.

Each simulator adapter must put positions/headings into this *core* frame.
These conversions do NOT align independently-authored simulator maps: each map
loader must provide its own world-frame origin, scale, and route graph.
"""

from __future__ import annotations

import math

from group2_autonomy.core import Point2D, VehicleState


def _finite_point(point: Point2D, name: str) -> tuple[float, float]:
    try:
        x, y = float(point[0]), float(point[1])
    except (ValueError, TypeError, IndexError) as exc:
        raise ValueError(f"{name} must be an (x, y) point") from exc
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(f"{name} must have finite coordinates")
    return x, y


def normalize_angle(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi), keeping positive rotation anticlockwise."""
    if not math.isfinite(angle_rad):
        raise ValueError("angle_rad must be finite")
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def carla_position_to_core(position: Point2D) -> Point2D:
    """Convert CARLA's left-handed XY position to the shared right-handed XY."""
    x, y = _finite_point(position, "position")
    return (x, -y)


def core_position_to_carla(position: Point2D) -> Point2D:
    """Convert core right-handed XY back into CARLA left-handed XY."""
    return carla_position_to_core(position)


def carla_heading_to_core(yaw_deg: float) -> float:
    """Convert CARLA clockwise-positive yaw in degrees to core radians."""
    if not math.isfinite(yaw_deg):
        raise ValueError("yaw_deg must be finite")
    return normalize_angle(-math.radians(yaw_deg))


def carla_yaw_rate_to_core(yaw_rate_deg_s: float) -> float:
    """Convert CARLA angular velocity Z (degrees/s) to anticlockwise rad/s."""
    if not math.isfinite(yaw_rate_deg_s):
        raise ValueError("yaw_rate_deg_s must be finite")
    return -math.radians(yaw_rate_deg_s)


def world_to_vehicle(point: Point2D, state: VehicleState) -> Point2D:
    """Convert core world XY point into local (forward_m, left_m)."""
    x, y = _finite_point(point, "point")
    ego_x, ego_y = _finite_point(state.position, "state.position")
    yaw = float(state.heading_rad)
    if not math.isfinite(yaw):
        raise ValueError("state.heading_rad must be finite")
    dx, dy = x - ego_x, y - ego_y
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx * c + dy * s, -dx * s + dy * c)


def vehicle_to_world(point: Point2D, state: VehicleState) -> Point2D:
    """Convert local (forward_m, left_m) into core world XY point."""
    forward, lateral = _finite_point(point, "point")
    ego_x, ego_y = _finite_point(state.position, "state.position")
    yaw = float(state.heading_rad)
    if not math.isfinite(yaw):
        raise ValueError("state.heading_rad must be finite")
    c, s = math.cos(yaw), math.sin(yaw)
    return (ego_x + forward * c - lateral * s, ego_y + forward * s + lateral * c)
