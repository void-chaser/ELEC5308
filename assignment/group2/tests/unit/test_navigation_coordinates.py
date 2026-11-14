"""Cross-simulator coordinate consistency without running simulators."""

import math

import pytest

from group2_autonomy.core import VehicleState
from group2_autonomy.navigation import (
    carla_heading_to_core,
    carla_position_to_core,
    carla_yaw_rate_to_core,
    core_position_to_carla,
    normalize_angle,
    vehicle_to_world,
    world_to_vehicle,
)


def state_at(x=10.0, y=20.0, heading=0.0):
    return VehicleState(
        speed_mps=2.0,
        position=(x, y),
        heading_rad=heading,
        yaw_rate_rad_s=0.0,
        timestamp=1.0,
    )


def test_world_to_vehicle_facing_east():
    assert world_to_vehicle((15.0, 22.0), state_at()) == pytest.approx((5.0, 2.0))


def test_world_to_vehicle_facing_north():
    assert world_to_vehicle((12.0, 25.0), state_at(heading=math.pi / 2)) == pytest.approx(
        (5.0, -2.0)
    )


@pytest.mark.parametrize("yaw", [-math.pi, -math.pi/2, 0.0, math.pi/3, math.pi])
def test_vehicle_to_world_is_inverse(yaw):
    state = state_at(heading=yaw)
    world_point = (13.7, -2.1)
    assert vehicle_to_world(world_to_vehicle(world_point, state), state) == pytest.approx(
        world_point
    )


def test_carla_position_roundtrip():
    source_position = (12.0, -5.0)
    core_point = carla_position_to_core(source_position)
    assert core_point == (12.0, 5.0)
    assert core_position_to_carla(core_point) == source_position


def test_carla_angles():
    assert carla_heading_to_core(90.0) == pytest.approx(-math.pi / 2.0)
    assert carla_yaw_rate_to_core(30.0) == pytest.approx(-math.pi / 6.0)
    assert normalize_angle(3.0 * math.pi) == pytest.approx(-math.pi)


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_invalid_angles_are_rejected(bad):
    with pytest.raises(ValueError):
        carla_heading_to_core(bad)
    with pytest.raises(ValueError):
        normalize_angle(bad)
