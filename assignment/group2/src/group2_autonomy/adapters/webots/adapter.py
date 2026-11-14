"""Webots simulator adapter."""

import math
from typing import Any

import numpy as np

from group2_autonomy.core import (
    ControlCommand,
    ImageFrame,
    RangeScan,
    VehicleState,
)

MAX_STEERING_ANGLE_RAD = 0.5  # 0.5 rad ≈ 28.6°


class WebotsAdapter:
    """Adapter between Webots and the simulator-independent core API."""

    @staticmethod
    def _get_required_device(driver: Any, device_name: str) -> Any:
        """Return a required Webots device or raise a clear error.

        Parameters
        ----------
        driver:
            Webots ``vehicle.Driver`` instance.
        device_name:
            Name of the device expected in the current Webots world.

        Returns
        -------
        Any
            The Webots device object.

        Raises
        ------
        RuntimeError
            If the requested device does not exist in the Webots world.
        """
        try:
            device = driver.getDevice(device_name)
        except (KeyError, TypeError) as exc:
            raise RuntimeError(
                f"Required Webots device '{device_name}' was not found."
            ) from exc

        if device is None:
            raise RuntimeError(
                f"Required Webots device '{device_name}' was not found."
            )

        return device

    @staticmethod
    def _validate_vector3(values: Any, sensor_name: str) -> np.ndarray:
        """Validate a three-axis Webots sensor measurement.

        Parameters
        ----------
        values:
            Raw values returned by a Webots three-axis sensor.
        sensor_name:
            Human-readable sensor name used in error messages.

        Returns
        -------
        np.ndarray
            A finite three-element floating-point vector.

        Raises
        ------
        RuntimeError
            If the sensor does not return exactly three finite values.
        """
        try:
            vector = np.asarray(values, dtype=float)
        except (TypeError, ValueError) as exc:
            raise RuntimeError(
                f"Webots {sensor_name} returned invalid sensor data."
            ) from exc

        if vector.shape != (3,):
            raise RuntimeError(
                f"Webots {sensor_name} returned {vector.size} values; "
                "expected 3."
            )

        if not np.all(np.isfinite(vector)):
            raise RuntimeError(
                f"Webots {sensor_name} returned non-finite sensor data."
            )

        return vector

    def __init__(
        self,
        driver: Any,
        *,
        camera_name: str = "camera",
        gps_name: str = "gps",
        gyro_name: str = "gyro",
        imu_name: str = "imu",
        max_steering_angle_rad: float = MAX_STEERING_ANGLE_RAD,
        camera_height_m: float = 1.40,
        camera_pitch_rad: float = 0.0,
        camera_forward_offset_m: float = 0.0,
        camera_period_ms: int | None = None,
        lidar_name: str | None = None,
        lidar_period_ms: int | None = None,
        lidar_mount_forward_m: float = 0.0,
        lidar_mount_left_m: float = 0.0,
        lidar_mount_up_m: float = 0.0,
        lidar_mount_yaw_rad: float = 0.0,
    ) -> None:
        """Initialize the adapter and enable the required Webots sensors.

        Parameters
        ----------
        driver:
            Webots ``vehicle.Driver`` instance used to access sensors and
            vehicle actuators.
        camera_name:
            Name of the front-facing camera device in the Webots world.
        gps_name:
            Name of the GPS device in the Webots world.
        gyro_name:
            Name of the gyroscope device in the Webots world.
        imu_name:
            Name of the inertial unit device in the Webots world.
        max_steering_angle_rad:
            Physical steering angle represented by a normalised steering
            command of magnitude 1.0.
        camera_height_m:
            Camera height above the ground in metres. This must be measured
            from the surface the detected objects rest on, not from the vehicle
            origin; the two differ by the ride height in the Webots worlds.
        camera_pitch_rad:
            Camera pitch angle relative to the vehicle frame in radians.
            Positive values indicate downward camera pitch.
        camera_forward_offset_m:
            Forward distance, in metres, between the camera optical centre and
            the vehicle origin that the planned local path uses. It is
            published in the frame camera metadata so downstream perception can
            report ground distances in the vehicle frame.
        camera_period_ms:
            Camera sampling period in simulation milliseconds. None keeps the
            legacy behaviour of sampling once per basic time step. A longer
            period lowers the camera frame rate without changing the physics or
            control step; callers that need every step image must leave this
            unset. Must be a positive multiple of the basic time step.
        lidar_name:
            Name of the planar lidar device in the Webots world, or None to
            disable lidar sampling entirely. None is the default so that every
            existing world and adapter user keeps exactly the current
            behaviour.
        lidar_period_ms:
            Lidar sampling period in simulation milliseconds. None reuses the
            camera period. Must be a positive multiple of the basic time step.
        lidar_mount_forward_m, lidar_mount_left_m, lidar_mount_up_m:
            Lidar origin in the vehicle frame: metres forward, left and up from
            the vehicle origin (rear axle, road surface). Published unchanged in
            every RangeScan so that consumers never re-declare the mounting.
        lidar_mount_yaw_rad:
            Rotation, in radians, from the lidar frame to the vehicle frame;
            positive turns toward the vehicle left. Published unchanged in
            every RangeScan.

        Notes
        -----
        Device names are configurable so that the adapter can be reused with
        different Webots worlds without changing the simulator-independent
        core library.
        """
        self.driver = driver

        if (
            not np.isfinite(max_steering_angle_rad)
            or max_steering_angle_rad <= 0.0
        ):
            raise ValueError(
                "max_steering_angle_rad must be a positive finite value."
            )

        if not np.isfinite(camera_height_m) or camera_height_m <= 0.0:
            raise ValueError(
                "camera_height_m must be a positive finite value."
            )

        if not np.isfinite(camera_pitch_rad):
            raise ValueError(
                "camera_pitch_rad must be a finite value."
            )

        if not np.isfinite(camera_forward_offset_m) or camera_forward_offset_m < 0.0:
            raise ValueError(
                "camera_forward_offset_m must be a non-negative finite value."
            )

        for name, value in (
            ("lidar_mount_forward_m", lidar_mount_forward_m),
            ("lidar_mount_left_m", lidar_mount_left_m),
            ("lidar_mount_up_m", lidar_mount_up_m),
            ("lidar_mount_yaw_rad", lidar_mount_yaw_rad),
        ):
            if not math.isfinite(value):
                raise ValueError(f"{name} must be a finite value.")

        self.max_steering_angle_rad = float(max_steering_angle_rad)
        self.camera_height_m = float(camera_height_m)
        self.camera_pitch_rad = float(camera_pitch_rad)
        self.camera_forward_offset_m = float(camera_forward_offset_m)
        self.lidar_mount_forward_m = float(lidar_mount_forward_m)
        self.lidar_mount_left_m = float(lidar_mount_left_m)
        self.lidar_mount_up_m = float(lidar_mount_up_m)
        self.lidar_mount_yaw_rad = float(lidar_mount_yaw_rad)

        # Use the simulator's basic time step for all sensors so their updates
        # remain synchronised with the Webots simulation loop.
        self.timestep_ms = int(driver.getBasicTimeStep())

        if self.timestep_ms <= 0:
            raise RuntimeError("Webots returned a non-positive basic time step.")

        # The camera may sample more slowly than the physics/control step. Only
        # the camera is decoupled here: GPS, gyro and IMU keep the basic step so
        # control and freshness checks always see the current vehicle state.
        period_ms = self.timestep_ms if camera_period_ms is None else int(camera_period_ms)

        if period_ms <= 0 or period_ms % self.timestep_ms != 0:
            raise ValueError(
                "camera_period_ms must be a positive multiple of the Webots "
                f"basic time step ({self.timestep_ms} ms); received {period_ms} ms."
            )

        self.camera_period_ms = period_ms
        self.camera_period_s = period_ms / 1000.0
        self._next_camera_sample_s = self.camera_period_s
        self._latest_frame: ImageFrame | None = None

        # Retrieve the simulator-specific sensor devices.  The default names
        # match the devices used by the Group 2 Webots demonstration world.
        self.camera = self._get_required_device(driver, camera_name)
        self.gps = self._get_required_device(driver, gps_name)
        self.gyro = self._get_required_device(driver, gyro_name)
        self.imu = self._get_required_device(driver, imu_name)

        # Sensors must be explicitly enabled in Webots before their values can
        # be read by the adapter.
        self.camera.enable(self.camera_period_ms)
        self.gps.enable(self.timestep_ms)
        self.gyro.enable(self.timestep_ms)
        self.imu.enable(self.timestep_ms)

        # Optional planar lidar. Everything below is skipped when lidar_name is
        # None, so a world without a lidar keeps the pre-lidar behaviour.
        self.lidar = None
        self.lidar_period_ms: int | None = None
        self.lidar_period_s: float | None = None
        self._next_lidar_sample_s = 0.0
        self._latest_scan: RangeScan | None = None

        if lidar_name is not None:
            lidar_period = (
                self.camera_period_ms if lidar_period_ms is None else int(lidar_period_ms)
            )

            if lidar_period <= 0 or lidar_period % self.timestep_ms != 0:
                raise ValueError(
                    "lidar_period_ms must be a positive multiple of the Webots "
                    f"basic time step ({self.timestep_ms} ms); received "
                    f"{lidar_period} ms."
                )

            self.lidar = self._get_required_device(driver, lidar_name)
            self.lidar_period_ms = lidar_period
            self.lidar_period_s = lidar_period / 1000.0
            self._next_lidar_sample_s = self.lidar_period_s
            self.lidar.enable(lidar_period)

        # Assign a monotonically increasing ID to each camera frame returned
        # through the simulator-independent ImageFrame interface.
        self.frame_id = 0

        # The current ControlCommand interface supports forward motion only,
        # so the Webots vehicle starts in first gear.
        self.driver.setGear(1)

    def has_new_frame(self) -> bool:
        """Return whether the camera has a sample the adapter has not read yet."""
        if self._latest_frame is None:
            return True
        sim_time = float(self.driver.getTime())
        half_step_s = 0.5 * self.timestep_ms / 1000.0
        return sim_time + half_step_s >= self._next_camera_sample_s

    def _camera_capture_time(self, sim_time: float) -> float:
        """Return the simulation time of the camera sample currently visible."""
        period_s = self.camera_period_s
        if period_s <= 0.0 or not math.isfinite(sim_time):
            return sim_time
        index = math.floor(sim_time / period_s + 1e-9)
        return min(sim_time, max(0.0, index * period_s))

    def read_frame(self) -> ImageFrame:
        """Read the latest Webots camera image as a core ImageFrame.

        Returns
        -------
        group2_autonomy.core.ImageFrame
            Simulator-independent RGB image together with timing and camera
            metadata.

        Raises
        ------
        RuntimeError
            If Webots does not provide image data or the returned camera
            buffer has an unexpected size.
        """
        sim_time = float(self.driver.getTime())
        half_step_s = 0.5 * self.timestep_ms / 1000.0

        # Reuse the cached frame until the camera sampling period elapses. The
        # simulator still steps physics and control on every call; only the
        # expensive per-image work is decoupled from the basic time step.
        if (
            self._latest_frame is not None
            and sim_time + half_step_s < self._next_camera_sample_s
        ):
            return self._latest_frame

        image_data = self.camera.getImage()

        if image_data is None:
            if self._latest_frame is not None:
                return self._latest_frame
            raise RuntimeError("Webots camera returned no image data.")

        # Advance to the next sample boundary without accumulating float drift.
        next_index = math.floor((sim_time + half_step_s) / self.camera_period_s) + 1
        self._next_camera_sample_s = next_index * self.camera_period_s

        width = int(self.camera.getWidth())
        height = int(self.camera.getHeight())

        # Webots Camera.getFov() returns the horizontal field of view.
        # Convert it to vertical FOV using the image aspect ratio so downstream
        # ground-plane projection receives the required vertical angle.
        horizontal_fov_rad = float(self.camera.getFov())

        if (
            not np.isfinite(horizontal_fov_rad)
            or not 0.0 < horizontal_fov_rad < math.pi
        ):
            raise RuntimeError(
                "Webots camera returned an invalid horizontal FOV."
            )

        vertical_fov_rad = 2.0 * math.atan(
            (height / width) * math.tan(horizontal_fov_rad / 2.0)
        )

        if (
            not np.isfinite(vertical_fov_rad)
            or not 0.0 < vertical_fov_rad < math.pi
        ):
            raise RuntimeError(
                "Webots camera produced an invalid vertical FOV."
            )

        # Webots camera images use four bytes per pixel in BGRA order.
        expected_buffer_size = width * height * 4
        bgra_data = np.frombuffer(image_data, dtype=np.uint8)

        # Validate the raw buffer before reshaping it so that simulator errors
        # produce a clear message instead of a NumPy reshape exception.
        if bgra_data.size != expected_buffer_size:
            raise RuntimeError(
                "Unexpected Webots camera buffer size: "
                f"expected {expected_buffer_size} bytes, "
                f"received {bgra_data.size}."
            )

        bgra = bgra_data.reshape((height, width, 4))

        # The autonomy core expects RGB images.  Webots supplies BGRA, so drop
        # the alpha channel and reverse the blue/red channel order here in the
        # simulator adapter.
        rgb = bgra[:, :, [2, 1, 0]].copy()

        frame = ImageFrame(
            image=rgb,
            # The visible image was captured on the most recent camera sample
            # boundary, which can be earlier than the current control step.
            timestamp=self._camera_capture_time(sim_time),
            frame_id=self.frame_id,
            camera_info={
                "width": width,
                "height": height,
                "projection_model": "perspective",
                "horizontal_fov_rad": horizontal_fov_rad,
                "vertical_fov_rad": vertical_fov_rad,
                "camera_height_m": self.camera_height_m,
                "camera_pitch_rad": self.camera_pitch_rad,
                "camera_forward_offset_m": self.camera_forward_offset_m,
            },
        )

        # Frame IDs increase independently of simulator timestamps and provide
        # downstream modules with a simple way to identify sequential frames.
        self.frame_id += 1
        self._latest_frame = frame

        return frame

    def has_new_scan(self) -> bool:
        """Return whether the lidar has a sample the adapter has not read yet."""
        if self.lidar is None:
            return False
        if self._latest_scan is None:
            return True
        sim_time = float(self.driver.getTime())
        half_step_s = 0.5 * self.timestep_ms / 1000.0
        return sim_time + half_step_s >= self._next_lidar_sample_s

    @staticmethod
    def _sample_capture_time(sim_time: float, period_s: float) -> float:
        """Return the sampling boundary of the sample currently visible."""
        if period_s <= 0.0 or not math.isfinite(sim_time):
            return sim_time
        index = math.floor(sim_time / period_s + 1e-9)
        return min(sim_time, max(0.0, index * period_s))

    def read_range_scan(self) -> RangeScan | None:
        """Read the latest Webots lidar scan as a core RangeScan.

        Returns
        -------
        group2_autonomy.core.RangeScan | None
            The current scan, or None when the adapter was built without
            'lidar_name'. The scan keeps the raw device ranges (including
            'inf' for no return) and the mounting published in the constructor.

        Raises
        ------
        RuntimeError
            If the lidar device reports an unusable geometry, a layer count
            other than one, or a range-image size that does not match its own
            resolution.

        Notes
        -----
        Webots 'WbLidar::updatePointCloud' builds beam 'i' at
        'theta = fov / 2 - (i + 0.5) * fov / width' with +y toward the left, so
        the range image runs from the left edge of the field of view to the
        right edge and the azimuth decreases with the beam index. That
        convention is asserted by the adapter unit tests and by the extrinsic
        oracle of the issue #29 shadow run.
        """
        if self.lidar is None:
            return None

        sim_time = float(self.driver.getTime())
        half_step_s = 0.5 * self.timestep_ms / 1000.0

        # A Webots lidar writes its first range image only after one sampling
        # period. Before that the buffer is the device's initial state, not a
        # measurement, so nothing is published.
        if self._latest_scan is None and sim_time + half_step_s < self.lidar_period_s:
            return None

        # Reuse the cached scan until the lidar sampling period elapses. The
        # device itself only refreshes its range image at that period.
        if (
            self._latest_scan is not None
            and sim_time + half_step_s < self._next_lidar_sample_s
        ):
            return self._latest_scan

        image = self.lidar.getRangeImage()

        if image is None:
            if self._latest_scan is not None:
                return self._latest_scan
            raise RuntimeError("Webots lidar returned no range image.")

        width = int(self.lidar.getHorizontalResolution())
        layers = int(self.lidar.getNumberOfLayers())
        horizontal_fov_rad = float(self.lidar.getFov())
        max_range_m = float(self.lidar.getMaxRange())

        if layers != 1:
            raise RuntimeError(
                "The planar RangeScan interface requires a single-layer lidar; "
                f"the device reports {layers} layers."
            )

        if width <= 0:
            raise RuntimeError("Webots lidar returned a non-positive resolution.")

        if (
            not math.isfinite(horizontal_fov_rad)
            or not 0.0 < horizontal_fov_rad <= 2.0 * math.pi
        ):
            raise RuntimeError("Webots lidar returned an invalid field of view.")

        if not math.isfinite(max_range_m) or max_range_m <= 0.0:
            raise RuntimeError("Webots lidar returned an invalid maximum range.")

        values = np.asarray(image, dtype=float).reshape(-1)

        if values.size != width * layers:
            raise RuntimeError(
                "Unexpected Webots lidar buffer size: "
                f"expected {width * layers} values, received {values.size}."
            )

        # An all-zero buffer is the device's uninitialised state: a real scan
        # returns +inf for "no return", so a row of exact zeros can only mean
        # the first image has not been rendered yet.
        if not np.any(values):
            if self._latest_scan is not None:
                return self._latest_scan
            return None

        step_rad = horizontal_fov_rad / float(width)

        scan = RangeScan(
            timestamp=self._sample_capture_time(sim_time, self.lidar_period_s),
            angle_min_rad=0.5 * horizontal_fov_rad - 0.5 * step_rad,
            angle_increment_rad=-step_rad,
            ranges_m=tuple(float(value) for value in values),
            max_range_m=max_range_m,
            mount_forward_m=self.lidar_mount_forward_m,
            mount_left_m=self.lidar_mount_left_m,
            mount_up_m=self.lidar_mount_up_m,
            mount_yaw_rad=self.lidar_mount_yaw_rad,
        )

        # Advance to the next sample boundary without accumulating float drift.
        next_index = math.floor((sim_time + half_step_s) / self.lidar_period_s) + 1
        self._next_lidar_sample_s = next_index * self.lidar_period_s
        self._latest_scan = scan

        return scan

    def read_vehicle_state(self) -> VehicleState:
        """Read the current Webots vehicle state in core SI units.

        Returns
        -------
        group2_autonomy.core.VehicleState
            Simulator-independent speed, planar position, heading, yaw rate,
            and timestamp.

        Raises
        ------
        RuntimeError
            If a required Webots state sensor returns malformed or non-finite
            data.
        """
        gps_values = self._validate_vector3(
            self.gps.getValues(),
            "GPS",
        )
        gyro_values = self._validate_vector3(
            self.gyro.getValues(),
            "gyro",
        )
        roll_pitch_yaw = self._validate_vector3(
            self.imu.getRollPitchYaw(),
            "IMU",
        )

        speed_mps = float(self.gps.getSpeed())
        timestamp = float(self.driver.getTime())

        if not np.isfinite(speed_mps):
            raise RuntimeError(
                "Webots GPS returned a non-finite speed measurement."
            )

        if not np.isfinite(timestamp):
            raise RuntimeError(
                "Webots Driver returned a non-finite simulation timestamp."
            )

        # The demonstration world uses Webots' default ENU coordinate system,
        # so X and Y form the horizontal ground plane used by the core API.
        position = (
            float(gps_values[0]),
            float(gps_values[1]),
        )

        # Webots InertialUnit returns roll, pitch, yaw.  The third value is
        # therefore the vehicle heading used by the simulator-independent API.
        heading_rad = float(roll_pitch_yaw[2])

        # In the ENU world frame, yaw is rotation about the Z axis, so the
        # third gyro component provides the vehicle yaw rate.
        yaw_rate_rad_s = float(gyro_values[2])

        return VehicleState(
            speed_mps=speed_mps,
            position=position,
            heading_rad=heading_rad,
            yaw_rate_rad_s=yaw_rate_rad_s,
            timestamp=timestamp,
        )

    def apply_control(self, command: ControlCommand) -> None:
        """Translate a core ControlCommand into Webots actuator commands.

        Parameters
        ----------
        command:
            Simulator-independent steering, throttle and brake command.

        Notes
        -----
        Core steering commands are normalised to ``[-1, 1]``.  The adapter
        converts this value into the physical steering-angle range configured
        for the Webots vehicle.  Throttle and brake already use the same
        normalised ``[0, 1]`` range as the Webots Driver API.
        """
        # Keep actuator values inside the documented core command ranges.
        # ControlCommand already validates these limits, but clipping here
        # provides an additional boundary at the simulator interface.
        steering = max(-1.0, min(1.0, float(command.steering)))
        throttle = max(0.0, min(1.0, float(command.throttle)))
        brake = max(0.0, min(1.0, float(command.brake)))

        # Convert normalised steering into the physical steering angle used
        # by the configured Webots vehicle.
        # Core uses positive steering for left turns, while Webots uses
        # positive steering angles for right turns, so reverse the sign.
        steering_angle = -steering * self.max_steering_angle_rad

        self.driver.setSteeringAngle(steering_angle)
        self.driver.setThrottle(throttle)
        self.driver.setBrakeIntensity(brake)