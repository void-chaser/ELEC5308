"""CARLA adapter contract and right-handed coordinate conversion tests.

Runs with fake CARLA objects; the CARLA simulator is NOT required.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from group2_autonomy.adapters.carla import CarlaAdapter
from group2_autonomy.core import ControlCommand, SimulatorAdapter


class FakeVector3D:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class FakeLocation(FakeVector3D):
    pass


class FakeRotation:
    def __init__(self, yaw=90.0):
        self.yaw = yaw


class FakeTransform:
    def __init__(self, location=None, rotation=None):
        self.location = location or FakeLocation(12.0, -5.0)
        self.rotation = rotation or FakeRotation()


class FakeVehicle:
    def __init__(self):
        self.velocity = FakeVector3D(3.0, 4.0, 0.0)
        self.transform = FakeTransform()
        self.angular_velocity = FakeVector3D(0.0, 0.0, 30.0)
        self.applied_control = None

    def apply_control(self, control):
        self.applied_control = control

    def get_velocity(self):
        return self.velocity

    def get_transform(self):
        return self.transform

    def get_angular_velocity(self):
        return self.angular_velocity


class FakeVehicleControl:
    def __init__(self, *, throttle, steer, brake):
        self.throttle = throttle
        self.steer = steer
        self.brake = brake


class FakeImage:
    def __init__(self):
        self.width = 2
        self.height = 1
        self.timestamp = 3.5
        self.raw_data = bytes([10, 20, 30, 255, 40, 50, 60, 255])


class FakeCamera:
    def __init__(self):
        self.callback = None
        self.attributes = {"fov": "90.0"}

    def listen(self, callback):
        self.callback = callback

    def emit(self, image):
        assert self.callback is not None
        self.callback(image)


class FakeTimestamp:
    def __init__(self, elapsed_seconds):
        self.elapsed_seconds = elapsed_seconds


class FakeSnapshot:
    def __init__(self, elapsed_seconds):
        self.timestamp = FakeTimestamp(elapsed_seconds)


class FakeWorld:
    def __init__(self):
        self.elapsed_seconds = 2.5

    def get_snapshot(self):
        return FakeSnapshot(self.elapsed_seconds)


def make_adapter(vehicle=None, camera=None, **kwargs):
    return CarlaAdapter(
        vehicle or FakeVehicle(), camera or FakeCamera(), FakeWorld(), **kwargs
    )


def test_adapter_matches_simulator_protocol():
    assert isinstance(make_adapter(), SimulatorAdapter)


def test_read_vehicle_state_returns_core_state():
    state = make_adapter().read_vehicle_state()
    assert state.speed_mps == pytest.approx(5.0)
    # CARLA (12, -5) becomes shared right-handed (12, +5).
    assert state.position == pytest.approx((12.0, 5.0))
    assert state.heading_rad == pytest.approx(-math.pi / 2.0)
    assert state.yaw_rate_rad_s == pytest.approx(-math.pi / 6.0)
    assert state.timestamp == pytest.approx(2.5)


def test_read_vehicle_state_rejects_non_finite_velocity():
    vehicle = FakeVehicle()
    vehicle.velocity.x = float("nan")
    with pytest.raises(RuntimeError, match="non-finite vehicle velocity"):
        make_adapter(vehicle).read_vehicle_state()


@pytest.mark.parametrize("attribute,value,message", [
    ("position", float("inf"), "non-finite vehicle position"),
    ("heading", float("nan"), "non-finite vehicle heading"),
    ("yaw_rate", float("inf"), "non-finite yaw rate"),
])
def test_read_vehicle_state_rejects_invalid_state(attribute, value, message):
    vehicle = FakeVehicle()
    if attribute == "position":
        vehicle.transform.location.y = value
    elif attribute == "heading":
        vehicle.transform.rotation.yaw = value
    else:
        vehicle.angular_velocity.z = value
    with pytest.raises(RuntimeError, match=message):
        make_adapter(vehicle).read_vehicle_state()


def test_read_frame_converts_bgra_to_rgb():
    camera = FakeCamera()
    adapter = make_adapter(camera=camera)
    camera.emit(FakeImage())
    frame = adapter.read_frame()
    assert frame.image.shape == (1, 2, 3)
    assert frame.image.dtype == np.uint8
    assert np.array_equal(
        frame.image,
        np.array([[[30, 20, 10], [60, 50, 40]]], dtype=np.uint8),
    )
    assert frame.timestamp == pytest.approx(3.5)
    assert frame.frame_id == 0
    expected_horizontal_fov = math.radians(90.0)
    expected_vertical_fov = 2.0 * math.atan(
        0.5 * math.tan(expected_horizontal_fov / 2.0)
    )
    assert frame.camera_info["width"] == 2
    assert frame.camera_info["height"] == 1
    assert frame.camera_info["projection_model"] == "perspective"
    assert frame.camera_info["horizontal_fov_rad"] == pytest.approx(expected_horizontal_fov)
    assert frame.camera_info["vertical_fov_rad"] == pytest.approx(expected_vertical_fov)
    assert frame.camera_info["camera_height_m"] == pytest.approx(1.4)
    assert frame.camera_info["camera_pitch_rad"] == pytest.approx(0.0)


def test_read_frame_increments_frame_id():
    camera = FakeCamera()
    adapter = make_adapter(camera=camera)
    camera.emit(FakeImage())
    assert adapter.read_frame().frame_id == 0
    assert adapter.read_frame().frame_id == 1


def test_read_frame_rejects_missing_camera_data():
    with pytest.raises(RuntimeError, match="No CARLA camera frame"):
        make_adapter().read_frame()


def test_read_frame_rejects_wrong_buffer_size():
    camera = FakeCamera()
    adapter = make_adapter(camera=camera)
    image = FakeImage()
    image.raw_data = bytes([1, 2])
    camera.emit(image)
    with pytest.raises(RuntimeError, match="Unexpected CARLA camera buffer size"):
        adapter.read_frame()


@pytest.mark.parametrize("steering,throttle,brake,expected_steer", [
    (-0.25, 0.7, 0.1, 0.25),
    (0.0, 0.0, 1.0, 0.0),
    (0.5, 0.0, 0.0, -0.5),
    (-0.5, 0.0, 0.0, 0.5),
])
def test_apply_control_maps_core_command(
    steering, throttle, brake, expected_steer
):
    vehicle = FakeVehicle()
    adapter = make_adapter(vehicle, control_factory=FakeVehicleControl)
    adapter.apply_control(
        ControlCommand(steering=steering, throttle=throttle,
                       brake=brake, timestamp=2.5)
    )
    assert vehicle.applied_control is not None
    assert vehicle.applied_control.steer == pytest.approx(expected_steer)
    assert vehicle.applied_control.throttle == pytest.approx(throttle)
    assert vehicle.applied_control.brake == pytest.approx(brake)


def test_apply_control_reports_missing_carla_package(monkeypatch):
    def missing_carla(name):
        assert name == "carla"
        raise ModuleNotFoundError("No module named 'carla'")

    monkeypatch.setattr(
        "group2_autonomy.adapters.carla.adapter.importlib.import_module",
        missing_carla,
    )
    with pytest.raises(RuntimeError, match="CARLA Python package is required"):
        make_adapter().apply_control(
            ControlCommand(steering=0.0, throttle=0.5, brake=0.0, timestamp=2.5)
        )


@pytest.mark.parametrize("camera_height_m", [0, -1, float("nan"), float("inf")])
def test_adapter_rejects_invalid_camera_height(camera_height_m):
    with pytest.raises(ValueError, match="camera_height_m"):
        make_adapter(camera_height_m=camera_height_m)


@pytest.mark.parametrize(
    "camera_pitch_rad", [float("nan"), float("inf"), float("-inf")]
)
def test_adapter_rejects_non_finite_camera_pitch(camera_pitch_rad):
    with pytest.raises(ValueError, match="camera_pitch_rad"):
        make_adapter(camera_pitch_rad=camera_pitch_rad)


def test_read_frame_preserves_custom_camera_metadata():
    camera = FakeCamera()
    adapter = make_adapter(camera=camera, camera_height_m=1.7, camera_pitch_rad=0.2)
    camera.emit(FakeImage())
    frame = adapter.read_frame()
    assert frame.camera_info["camera_height_m"] == pytest.approx(1.7)
    assert frame.camera_info["camera_pitch_rad"] == pytest.approx(0.2)


@pytest.mark.parametrize("fov_value", ["0", "-10", "180", "nan", "inf"])
def test_read_frame_rejects_invalid_horizontal_fov(fov_value):
    camera = FakeCamera()
    camera.attributes["fov"] = fov_value
    adapter = make_adapter(camera=camera)
    camera.emit(FakeImage())
    with pytest.raises(RuntimeError, match="invalid horizontal FOV"):
        adapter.read_frame()
