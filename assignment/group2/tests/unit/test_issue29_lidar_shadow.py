"""Issue #29 round 3: the lidar shadow channel (RangeScan and the Webots adapter)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

from group2_autonomy.adapters.webots import WebotsAdapter
from group2_autonomy.core import RangeScan

REPO = Path(__file__).resolve().parents[2]
CONTROLLER_DIR = REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"
WORLD = REPO / "examples" / "webots_demo" / "worlds" / "group2_city_demo.wbt"

# Webots' SickLms291 defaults used by the demo world (see sensor_geometry.py).
FOV_RAD = 3.14159
BEAMS = 180
STEP_RAD = FOV_RAD / BEAMS


def _sensor_geometry():
    sys.path.insert(0, str(CONTROLLER_DIR))
    try:
        import sensor_geometry
    finally:
        sys.path.remove(str(CONTROLLER_DIR))
    return sensor_geometry


class FakeCamera:
    def __init__(self) -> None:
        self.enabled_with = None
        self.image = bytes([10, 20, 30, 255, 40, 50, 60, 255])

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getImage(self) -> bytes:
        return self.image

    def getWidth(self) -> int:
        return 2

    def getHeight(self) -> int:
        return 1

    def getFov(self) -> float:
        return 1.0


class FakeGPS:
    def __init__(self) -> None:
        self.enabled_with = None

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getValues(self) -> list[float]:
        return [-45.0, 45.9, 0.4]

    def getSpeed(self) -> float:
        return 5.5


class FakeGyro:
    def __init__(self) -> None:
        self.enabled_with = None

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getValues(self) -> list[float]:
        return [0.0, 0.0, 0.15]


class FakeIMU:
    def __init__(self) -> None:
        self.enabled_with = None

    def enable(self, timestep: int) -> None:
        self.enabled_with = timestep

    def getRollPitchYaw(self) -> list[float]:
        return [0.0, 0.0, 1.2]


class FakeLidar:
    """Minimal fake Webots Lidar with the SickLms291 geometry."""

    def __init__(self, beams: int = BEAMS, fov: float = FOV_RAD,
                 max_range: float = 80.0, layers: int = 1,
                 image: list[float] | None = None) -> None:
        self.beams = beams
        self.fov = fov
        self.max_range = max_range
        self.layers = layers
        self.image = [1.0] * beams if image is None else image
        self.enabled_with = None

    def enable(self, period: int) -> None:
        self.enabled_with = period

    def getRangeImage(self) -> list[float]:
        return self.image

    def getHorizontalResolution(self) -> int:
        return self.beams

    def getNumberOfLayers(self) -> int:
        return self.layers

    def getFov(self) -> float:
        return self.fov

    def getMaxRange(self) -> float:
        return self.max_range


class FakeDriver:
    def __init__(self, lidar: FakeLidar | None = None) -> None:
        self.camera = FakeCamera()
        self.gps = FakeGPS()
        self.gyro = FakeGyro()
        self.imu = FakeIMU()
        self.lidar = lidar
        self.time = 2.5
        self.gear = None

    def getBasicTimeStep(self) -> float:
        return 10.0

    def getTime(self) -> float:
        return self.time

    def getDevice(self, name: str):
        devices = {
            "camera": self.camera,
            "gps": self.gps,
            "gyro": self.gyro,
            "imu": self.imu,
        }
        if self.lidar is not None:
            devices["Sick LMS 291"] = self.lidar
        return devices[name]

    def setGear(self, gear: int) -> None:
        self.gear = gear

    def setSteeringAngle(self, angle: float) -> None:
        pass

    def setThrottle(self, throttle: float) -> None:
        pass

    def setBrakeIntensity(self, brake: float) -> None:
        pass


def _adapter(**kwargs) -> tuple[WebotsAdapter, FakeDriver]:
    driver = FakeDriver(lidar=FakeLidar())
    adapter = WebotsAdapter(driver, lidar_name="Sick LMS 291", **kwargs)
    return adapter, driver


def test_range_scan_angle_convention_is_webots_left_to_right() -> None:
    """Beam 0 is the left edge of the field of view; the increment is negative.

    Webots WbLidar::updatePointCloud builds beam i at
    theta = fov / 2 - (i + 0.5) * fov / width with +y toward the left, so the
    raw range image runs from +fov/2 to -fov/2.
    """
    scan = RangeScan(
        timestamp=1.0,
        angle_min_rad=0.5 * FOV_RAD - 0.5 * STEP_RAD,
        angle_increment_rad=-STEP_RAD,
        ranges_m=tuple(1.0 for _ in range(BEAMS)),
        max_range_m=80.0,
    )

    assert scan.angle_at(0) == pytest.approx(0.5 * FOV_RAD - 0.5 * STEP_RAD)
    assert scan.angle_at(BEAMS - 1) == pytest.approx(-0.5 * FOV_RAD + 0.5 * STEP_RAD)
    # The middle beam is the closest one to straight ahead; the half-step offset
    # is part of the convention and is asserted, not rounded away.
    assert scan.angle_at(90) == pytest.approx(0.5 * FOV_RAD - 90.5 * STEP_RAD)
    assert abs(scan.angle_at(90)) < 0.01
    assert scan.angle_increment_rad < 0.0
    assert len(scan.angles_rad()) == BEAMS
    with pytest.raises(IndexError):
        scan.angle_at(BEAMS)


def test_range_scan_points_apply_the_mount_translation() -> None:
    """A beam to the left maps to +lateral and includes the mount offset."""
    step = math.pi / 2.0
    scan = RangeScan(
        timestamp=0.0,
        angle_min_rad=step,
        angle_increment_rad=-step,
        ranges_m=(2.0, 3.0, 4.0),
        max_range_m=80.0,
        mount_forward_m=3.91,
        mount_left_m=0.0,
        mount_up_m=0.45,
    )

    points = scan.points_vehicle_frame()

    assert points[0] == pytest.approx((3.91, 2.0), abs=1e-9)
    assert points[1] == pytest.approx((6.91, 0.0), abs=1e-9)
    assert points[2] == pytest.approx((3.91, -4.0), abs=1e-9)


def test_range_scan_points_apply_the_mount_yaw() -> None:
    """A 90-degree mount yaw turns the scan into the vehicle frame."""
    scan = RangeScan(
        timestamp=0.0,
        angle_min_rad=0.0,
        angle_increment_rad=1.0,
        ranges_m=(5.0,),
        max_range_m=80.0,
        mount_yaw_rad=math.pi / 2.0,
    )

    assert scan.points_vehicle_frame()[0] == pytest.approx((0.0, 5.0), abs=1e-9)


def test_range_scan_drops_beams_without_a_return() -> None:
    """inf and beyond-max-range beams map to None rather than a bogus point."""
    scan = RangeScan(
        timestamp=0.0,
        angle_min_rad=0.0,
        angle_increment_rad=0.1,
        ranges_m=(1.0, float("inf"), 81.0),
        max_range_m=80.0,
    )

    points = scan.points_vehicle_frame()

    assert points[0] is not None
    assert points[1] is None
    assert points[2] is None


@pytest.mark.parametrize(
    "kwargs",
    [
        {"timestamp": float("nan"), "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (1.0,), "max_range_m": 80.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.0,
         "ranges_m": (1.0,), "max_range_m": 80.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (), "max_range_m": 80.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (float("nan"),), "max_range_m": 80.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (-1.0,), "max_range_m": 80.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (1.0,), "max_range_m": 0.0},
        {"timestamp": 0.0, "angle_min_rad": 0.0, "angle_increment_rad": 0.1,
         "ranges_m": (1.0,), "max_range_m": 80.0, "mount_forward_m": float("inf")},
    ],
)
def test_range_scan_rejects_unusable_values(kwargs) -> None:
    with pytest.raises(ValueError):
        RangeScan(**kwargs)


def test_adapter_publishes_the_raw_scan_and_the_mount() -> None:
    """The published scan keeps device order, raw ranges and the mounting."""
    driver = FakeDriver(lidar=FakeLidar(beams=4, fov=math.pi, image=[1.5, float("inf"), 3.25, 7.0]))
    adapter = WebotsAdapter(
        driver,
        lidar_name="Sick LMS 291",
        camera_period_ms=50,
        lidar_mount_forward_m=3.91,
        lidar_mount_up_m=0.45,
    )

    scan = adapter.read_range_scan()

    # lidar_period_ms defaults to the camera period.
    assert driver.lidar.enabled_with == 50
    assert adapter.lidar_period_ms == 50
    assert len(scan.ranges_m) == 4
    assert scan.ranges_m[0] == pytest.approx(1.5)
    assert math.isinf(scan.ranges_m[1])
    assert scan.ranges_m[2] == pytest.approx(3.25)
    assert scan.max_range_m == pytest.approx(80.0)
    assert scan.angle_min_rad == pytest.approx(math.pi / 2.0 - math.pi / 8.0)
    assert scan.angle_increment_rad == pytest.approx(-math.pi / 4.0)
    assert scan.mount_forward_m == pytest.approx(3.91)
    assert scan.mount_up_m == pytest.approx(0.45)
    assert scan.timestamp == pytest.approx(2.5)


def test_adapter_without_lidar_name_is_unchanged() -> None:
    """Default construction publishes no scan and keeps the camera contract."""
    driver = FakeDriver(lidar=None)
    adapter = WebotsAdapter(driver)

    assert adapter.lidar is None
    assert adapter.read_range_scan() is None
    assert adapter.has_new_scan() is False

    frame = adapter.read_frame()

    assert frame.timestamp == pytest.approx(2.5)
    assert set(frame.camera_info) == {
        "width",
        "height",
        "projection_model",
        "horizontal_fov_rad",
        "vertical_fov_rad",
        "camera_height_m",
        "camera_pitch_rad",
        "camera_forward_offset_m",
    }
    assert frame.camera_info["camera_height_m"] == pytest.approx(1.40)
    assert frame.camera_info["camera_forward_offset_m"] == pytest.approx(0.0)


def test_adapter_rejects_a_lidar_period_that_is_not_a_whole_step() -> None:
    driver = FakeDriver(lidar=FakeLidar())
    with pytest.raises(ValueError):
        WebotsAdapter(driver, lidar_name="Sick LMS 291", lidar_period_ms=7)


def test_adapter_rejects_a_multi_layer_lidar() -> None:
    driver = FakeDriver(lidar=FakeLidar(layers=4))
    adapter = WebotsAdapter(driver, lidar_name="Sick LMS 291")
    with pytest.raises(RuntimeError):
        adapter.read_range_scan()


def test_adapter_rejects_a_range_image_of_the_wrong_size() -> None:
    driver = FakeDriver(lidar=FakeLidar(beams=4, image=[1.0, 2.0]))
    adapter = WebotsAdapter(driver, lidar_name="Sick LMS 291")
    with pytest.raises(RuntimeError):
        adapter.read_range_scan()


def test_adapter_caches_the_scan_between_lidar_samples() -> None:
    adapter, driver = _adapter(lidar_period_ms=50)

    first = adapter.read_range_scan()
    driver.time += 0.01
    assert adapter.read_range_scan() is first
    assert adapter.has_new_scan() is False

    driver.time += 0.05
    assert adapter.has_new_scan() is True
    second = adapter.read_range_scan()
    assert second is not first
    assert second.timestamp > first.timestamp


def test_adapter_publishes_nothing_before_the_first_lidar_sample() -> None:
    """A lidar writes its first range image only after one sampling period."""
    driver = FakeDriver(lidar=FakeLidar(beams=4, image=[0.0, 0.0, 0.0, 0.0]))
    driver.time = 0.01
    adapter = WebotsAdapter(driver, lidar_name="Sick LMS 291", lidar_period_ms=50)

    assert adapter.read_range_scan() is None


def test_adapter_ignores_an_uninitialised_all_zero_image() -> None:
    driver = FakeDriver(lidar=FakeLidar(beams=4, image=[0.0, 0.0, 0.0, 0.0]))
    adapter = WebotsAdapter(driver, lidar_name="Sick LMS 291", lidar_period_ms=10)

    assert adapter.read_range_scan() is None


def test_sensor_geometry_matches_the_committed_world() -> None:
    """The mount constants are derived from the world, not invented."""
    sensor = _sensor_geometry()
    world = WORLD.read_text(encoding="utf-8", errors="replace")

    assert sensor.LIDAR_NAME == "Sick LMS 291"
    # BmwX5.proto slot: Pose { translation 3.85 0 0.45 } for sensorsSlotFront.
    assert sensor.LIDAR_MOUNT_FORWARD_M == pytest.approx(3.85 + 0.06)
    assert sensor.LIDAR_MOUNT_UP_M == pytest.approx(0.45)
    assert sensor.LIDAR_MOUNT_LEFT_M == pytest.approx(0.0)
    assert sensor.LIDAR_MOUNT_YAW_RAD == pytest.approx(0.0)
    assert sensor.LIDAR_HEIGHT_ABOVE_ROAD_M == pytest.approx(0.79, abs=0.01)

    slot = world.index("sensorsSlotFront [")
    block = world[slot:slot + 200]
    assert "SickLms291 {" in block
    assert "translation 0.06 0 0" in block


def test_lidar_trace_record_rounds_ranges_to_millimetres() -> None:
    """The trace keeps raw beam order and millimetre integers."""
    sys.path.insert(0, str(CONTROLLER_DIR))
    try:
        from group2_demo import _lidar_scan_record
    finally:
        sys.path.remove(str(CONTROLLER_DIR))

    scan = RangeScan(
        timestamp=12.34,
        angle_min_rad=1.562,
        angle_increment_rad=-0.01745,
        ranges_m=(1.2345, float("inf"), 80.0),
        max_range_m=80.0,
        mount_forward_m=3.91,
        mount_up_m=0.45,
    )

    record = _lidar_scan_record(scan)

    assert record["range_mm"] == [1235, None, 80000]
    assert record["beam_count"] == 3
    assert record["timestamp_s"] == pytest.approx(12.34)
    assert record["mount_forward_m"] == pytest.approx(3.91)
    assert record["mount_up_m"] == pytest.approx(0.45)
    assert _lidar_scan_record(None) is None

