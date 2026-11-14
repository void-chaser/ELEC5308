"""Unit tests for the Webots simulator adapter."""

import math

import numpy as np
import pytest

from group2_autonomy.adapters.webots import WebotsAdapter
from group2_autonomy.core import ControlCommand, SimulatorAdapter


class FakeCamera:
    """Minimal fake Webots camera."""

    def __init__(self) -> None:
        self.enabled_with = None

        self.width = 2
        self.height = 1

        # Two BGRA pixels:
        # pixel 1 = B=10, G=20, R=30
        # pixel 2 = B=40, G=50, R=60
        self.image: bytes | None = bytes(
            [
                10,
                20,
                30,
                255,
                40,
                50,
                60,
                255,
            ]
        )

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getImage(self) -> bytes | None:
        return self.image

    def getWidth(self) -> int:
        return self.width

    def getHeight(self) -> int:
        return self.height

    def getFov(self) -> float:
        return 1.0


class FakeGPS:
    """Minimal fake Webots GPS."""

    def __init__(self) -> None:
        self.enabled_with = None
        self.values = [-45.0, 45.9, 0.4]
        self.speed = 5.5

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getValues(self) -> list[float]:
        return self.values

    def getSpeed(self) -> float:
        return self.speed


class FakeGyro:
    """Minimal fake Webots gyro."""

    def __init__(self) -> None:
        self.enabled_with = None
        self.values = [0.0, 0.0, 0.15]

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getValues(self) -> list[float]:
        return self.values


class FakeIMU:
    """Minimal fake Webots inertial unit."""

    def __init__(self) -> None:
        self.enabled_with = None
        self.roll_pitch_yaw = [0.0, 0.0, 1.2]

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getRollPitchYaw(self) -> list[float]:
        return self.roll_pitch_yaw


class FakeDriver:
    """Minimal fake Webots Driver used by WebotsAdapter tests."""

    def __init__(self) -> None:
        self.camera = FakeCamera()
        self.gps = FakeGPS()
        self.gyro = FakeGyro()
        self.imu = FakeIMU()

        self.gear = None
        self.steering_angle = None
        self.throttle = None
        self.brake = None
        self.time = 2.5

    def getBasicTimeStep(self) -> float:
        return 10.0

    def getTime(self) -> float:
        return self.time

    def advance(self, seconds: float) -> None:
        """Advance the fake simulation clock by one control step."""
        self.time += seconds

    def getDevice(self, name: str):
        devices = {
            "camera": self.camera,
            "gps": self.gps,
            "gyro": self.gyro,
            "imu": self.imu,
        }
        return devices[name]

    def setGear(self, gear: int) -> None:
        self.gear = gear

    def setSteeringAngle(self, angle: float) -> None:
        self.steering_angle = angle

    def setThrottle(self, throttle: float) -> None:
        self.throttle = throttle

    def setBrakeIntensity(self, brake: float) -> None:
        self.brake = brake


@pytest.fixture
def driver() -> FakeDriver:
    """Return a fresh fake Webots driver."""
    return FakeDriver()


@pytest.fixture
def adapter(driver: FakeDriver) -> WebotsAdapter:
    """Return a WebotsAdapter using the fake driver."""
    return WebotsAdapter(driver)


def test_adapter_matches_simulator_protocol(adapter: WebotsAdapter) -> None:
    """WebotsAdapter should satisfy the shared SimulatorAdapter interface."""
    assert isinstance(adapter, SimulatorAdapter)


def test_adapter_enables_sensors(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """All required sensors should use the simulator timestep."""
    assert adapter.timestep_ms == 10
    assert driver.camera.enabled_with == 10
    assert driver.gps.enabled_with == 10
    assert driver.gyro.enabled_with == 10
    assert driver.imu.enabled_with == 10


def test_read_frame_converts_bgra_to_rgb(adapter: WebotsAdapter) -> None:
    """Camera BGRA data should become an RGB ImageFrame."""
    frame = adapter.read_frame()

    assert frame.image.shape == (1, 2, 3)
    assert frame.image.dtype == np.uint8

    expected = np.array(
        [
            [
                [30, 20, 10],
                [60, 50, 40],
            ]
        ],
        dtype=np.uint8,
    )

    np.testing.assert_array_equal(frame.image, expected)

    assert frame.timestamp == pytest.approx(2.5)
    assert frame.frame_id == 0
    assert frame.camera_info["width"] == 2
    assert frame.camera_info["height"] == 1
    expected_vertical_fov = 2.0 * math.atan(
        (1 / 2) * math.tan(1.0 / 2.0)
    )

    assert frame.camera_info["projection_model"] == "perspective"
    assert frame.camera_info["horizontal_fov_rad"] == pytest.approx(1.0)
    assert frame.camera_info["vertical_fov_rad"] == pytest.approx(
        expected_vertical_fov
    )
    assert frame.camera_info["camera_height_m"] == pytest.approx(1.4)
    assert frame.camera_info["camera_pitch_rad"] == pytest.approx(0.0)


def test_read_frame_increments_frame_id(driver: FakeDriver, adapter: WebotsAdapter) -> None:
    """Each new camera sample should receive a new frame ID."""
    first = adapter.read_frame()
    driver.advance(0.01)
    second = adapter.read_frame()

    assert first.frame_id == 0
    assert second.frame_id == 1


def test_camera_period_reuses_one_frame_across_control_steps(driver: FakeDriver) -> None:
    """A slower camera must return the same frame until the next sample."""
    adapter = WebotsAdapter(driver, camera_period_ms=50)

    first = adapter.read_frame()
    reused = []
    for _ in range(4):
        driver.advance(0.01)
        reused.append(adapter.read_frame())

    assert first.frame_id == 0
    assert all(frame.frame_id == 0 for frame in reused)
    assert all(frame.timestamp == pytest.approx(2.5) for frame in reused)

    driver.advance(0.01)
    fresh = adapter.read_frame()

    assert fresh.frame_id == 1
    assert fresh.timestamp == pytest.approx(2.55)


def test_camera_period_keeps_state_sensors_on_basic_timestep(driver: FakeDriver) -> None:
    """Decoupling the camera must not slow down GPS, gyro or IMU updates."""
    adapter = WebotsAdapter(driver, camera_period_ms=50)

    assert adapter.camera_period_ms == 50
    assert driver.camera.enabled_with == 50
    assert driver.gps.enabled_with == 10
    assert driver.gyro.enabled_with == 10
    assert driver.imu.enabled_with == 10


def test_camera_period_must_be_a_basic_timestep_multiple(driver: FakeDriver) -> None:
    """Reject camera periods that cannot align with the physics step."""
    with pytest.raises(ValueError, match="positive multiple"):
        WebotsAdapter(driver, camera_period_ms=15)


def test_read_vehicle_state(adapter: WebotsAdapter) -> None:
    """GPS, gyro and IMU values should map into VehicleState."""
    state = adapter.read_vehicle_state()

    assert state.speed_mps == pytest.approx(5.5)
    assert state.position == pytest.approx((-45.0, 45.9))
    assert state.heading_rad == pytest.approx(1.2)
    assert state.yaw_rate_rad_s == pytest.approx(0.15)
    assert state.timestamp == pytest.approx(2.5)


def test_apply_control_maps_command_to_webots(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Core control commands should be translated to Webots Driver calls."""
    command = ControlCommand(
        steering=0.25,
        throttle=0.4,
        brake=0.2,
        timestamp=2.5,
    )

    adapter.apply_control(command)

    # 0.25 normalised steering * 0.5 rad maximum angle
    assert driver.steering_angle == pytest.approx(-0.125)
    assert driver.throttle == pytest.approx(0.4)
    assert driver.brake == pytest.approx(0.2)

def test_adapter_rejects_missing_required_device() -> None:
    """Missing Webots devices should produce a clear initialization error."""
    driver = FakeDriver()

    with pytest.raises(
        RuntimeError,
        match="Required Webots device 'missing_camera' was not found",
    ):
        WebotsAdapter(driver, camera_name="missing_camera")

def test_read_frame_rejects_missing_camera_data(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Missing Webots camera data should produce a clear error."""
    driver.camera.image = None

    with pytest.raises(
        RuntimeError,
        match="Webots camera returned no image data",
    ):
        adapter.read_frame()

def test_read_frame_rejects_invalid_buffer_size(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Malformed Webots camera buffers should be rejected clearly."""
    driver.camera.image = bytes([10, 20, 30, 255])

    with pytest.raises(
        RuntimeError,
        match="Unexpected Webots camera buffer size",
    ):
        adapter.read_frame()

def test_read_vehicle_state_rejects_invalid_sensor_vector(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Three-axis Webots sensors must return exactly three values."""
    driver.gyro.values = [0.0, 0.0]

    with pytest.raises(
        RuntimeError,
        match="Webots gyro returned 2 values; expected 3",
    ):
        adapter.read_vehicle_state()

def test_read_vehicle_state_rejects_non_finite_speed(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Non-finite Webots speed measurements should be rejected."""
    driver.gps.speed = float("nan")

    with pytest.raises(
        RuntimeError,
        match="Webots GPS returned a non-finite speed measurement",
    ):
        adapter.read_vehicle_state()

def test_apply_control_uses_configured_max_steering_angle(
    driver: FakeDriver,
) -> None:
    """Steering commands should use the configured physical angle limit."""
    adapter = WebotsAdapter(
        driver,
        max_steering_angle_rad=0.8,
    )

    command = ControlCommand(
        steering=-0.5,
        throttle=0.6,
        brake=0.0,
        timestamp=2.5,
    )

    adapter.apply_control(command)

    # Core -0.5 means right, so Webots receives +0.4 rad.
    assert driver.steering_angle == pytest.approx(0.4)
    assert driver.throttle == pytest.approx(0.6)
    assert driver.brake == pytest.approx(0.0)

def test_adapter_rejects_invalid_max_steering_angle(
    driver: FakeDriver,
) -> None:
    """Maximum steering angle must be positive."""
    with pytest.raises(
        ValueError,
        match="max_steering_angle_rad must be a positive finite value",
    ):
        WebotsAdapter(
            driver,
            max_steering_angle_rad=0.0,
        )

def test_apply_control_maps_left_steering_to_webots(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Positive core steering should produce a physical left turn in Webots."""
    command = ControlCommand(
        steering=0.5,
        throttle=0.0,
        brake=0.0,
        timestamp=2.5,
    )

    adapter.apply_control(command)

    assert driver.steering_angle == pytest.approx(-0.25)


def test_apply_control_maps_right_steering_to_webots(
    driver: FakeDriver,
    adapter: WebotsAdapter,
) -> None:
    """Negative core steering should produce a physical right turn in Webots."""
    command = ControlCommand(
        steering=-0.5,
        throttle=0.0,
        brake=0.0,
        timestamp=2.5,
    )

    adapter.apply_control(command)

    assert driver.steering_angle == pytest.approx(0.25)

@pytest.mark.parametrize(
    "camera_height_m",
    [0.0, -1.0, float("nan"), float("inf")],
)
def test_adapter_rejects_invalid_camera_height(
    driver: FakeDriver,
    camera_height_m: float,
) -> None:
    """Camera height must be positive and finite."""
    with pytest.raises(ValueError, match="camera_height_m"):
        WebotsAdapter(
            driver,
            camera_height_m=camera_height_m,
        )


@pytest.mark.parametrize(
    "camera_pitch_rad",
    [float("nan"), float("inf"), float("-inf")],
)
def test_adapter_rejects_non_finite_camera_pitch(
    driver: FakeDriver,
    camera_pitch_rad: float,
) -> None:
    """Camera pitch must be finite."""
    with pytest.raises(ValueError, match="camera_pitch_rad"):
        WebotsAdapter(
            driver,
            camera_pitch_rad=camera_pitch_rad,
        )

def test_read_frame_preserves_custom_camera_metadata(
    driver: FakeDriver,
) -> None:
    """Valid custom camera metadata should be preserved in ImageFrame."""
    adapter = WebotsAdapter(
        driver,
        camera_height_m=1.7,
        camera_pitch_rad=0.2,
    )

    frame = adapter.read_frame()

    assert frame.camera_info["camera_height_m"] == pytest.approx(1.7)
    assert frame.camera_info["camera_pitch_rad"] == pytest.approx(0.2)

@pytest.mark.parametrize(
    "horizontal_fov_rad",
    [0.0, -1.0, math.pi, float("nan"), float("inf")],
)
def test_read_frame_rejects_invalid_horizontal_fov(
    driver: FakeDriver,
    horizontal_fov_rad: float,
) -> None:
    """Webots horizontal FOV must be finite and within (0, pi)."""
    driver.camera.getFov = lambda: horizontal_fov_rad

    adapter = WebotsAdapter(driver)

    with pytest.raises(
        RuntimeError,
        match="invalid horizontal FOV",
    ):
        adapter.read_frame()
