"""Tests for the highway-env simulator adapter."""

import numpy as np
import pytest

from group2_autonomy.adapters.highway_env import HighwayEnvAdapter
from group2_autonomy.core import ControlCommand, SimulatorAdapter


class FakeVehicle:
    def __init__(self):
        self.position = np.array([12.0, 4.5], dtype=float)
        self.speed = 18.0
        self.heading = 0.25


class FakeHighwayEnv:
    def __init__(self):
        self.time = 1.25
        self.vehicle = FakeVehicle()
        self.last_action = None
        self.rendered_image = np.array(
            [[[10, 20, 30], [40, 50, 60]], [[70, 80, 90], [100, 110, 120]]],
            dtype=np.uint8,
        )

    def step(self, action):
        self.last_action = action.copy()
        return None, 0.0, False, False, {}

    @property
    def unwrapped(self):
        return self

    def render(self):
        return self.rendered_image


def test_adapter_matches_simulator_protocol():
    assert isinstance(HighwayEnvAdapter(FakeHighwayEnv()), SimulatorAdapter)


def test_read_frame_returns_rgb_image_frame():
    env = FakeHighwayEnv()
    adapter = HighwayEnvAdapter(env)
    frame = adapter.read_frame()
    assert frame.image.shape == (2, 2, 3)
    assert frame.image.dtype == np.uint8
    assert np.array_equal(frame.image, env.rendered_image)
    assert frame.timestamp == pytest.approx(1.25)
    assert frame.frame_id == 0
    assert frame.camera_info["width"] == 2
    assert frame.camera_info["height"] == 2
    assert frame.camera_info["projection_model"] == "world_surface"
    for forbidden in (
        "horizontal_fov_rad", "vertical_fov_rad", "camera_height_m", "camera_pitch_rad"
    ):
        assert forbidden not in frame.camera_info


def test_read_frame_increments_frame_id():
    adapter = HighwayEnvAdapter(FakeHighwayEnv())
    assert adapter.read_frame().frame_id == 0
    assert adapter.read_frame().frame_id == 1


def test_read_frame_rejects_missing_render():
    env = FakeHighwayEnv()
    env.rendered_image = None
    with pytest.raises(RuntimeError, match="highway-env returned no rendered image"):
        HighwayEnvAdapter(env).read_frame()


def test_read_vehicle_state_returns_core_state():
    state = HighwayEnvAdapter(FakeHighwayEnv()).read_vehicle_state()
    assert state.speed_mps == pytest.approx(18.0)
    assert state.position == pytest.approx((12.0, 4.5))
    assert state.heading_rad == pytest.approx(0.25)
    assert state.yaw_rate_rad_s == pytest.approx(0.0)
    assert state.timestamp == pytest.approx(1.25)


def test_read_vehicle_state_estimates_yaw_rate():
    env = FakeHighwayEnv()
    adapter = HighwayEnvAdapter(env)
    adapter.read_vehicle_state()
    env.time = 1.75
    env.vehicle.heading = 0.35
    assert adapter.read_vehicle_state().yaw_rate_rad_s == pytest.approx(0.2)


@pytest.mark.parametrize("steering,throttle,brake,expected_longitudinal", [
    (0.25, 0.8, 0.2, 0.6),
    (0.0, 0.0, 1.0, -1.0),
    (0.5, 0.0, 0.0, 0.0),
    (-0.5, 0.0, 0.0, 0.0),
])
def test_apply_control_maps_command_to_continuous_action(
    steering, throttle, brake, expected_longitudinal
):
    env = FakeHighwayEnv()
    adapter = HighwayEnvAdapter(env)
    adapter.apply_control(ControlCommand(
        steering=steering, throttle=throttle, brake=brake, timestamp=1.25
    ))
    assert env.last_action is not None
    assert env.last_action.dtype == np.float32
    assert env.last_action[0] == pytest.approx(expected_longitudinal)
    # Positive core steering means left. highway-env positive steering is left.
    assert env.last_action[1] == pytest.approx(steering)
    assert adapter.last_step_result == (None, 0.0, False, False, {})
