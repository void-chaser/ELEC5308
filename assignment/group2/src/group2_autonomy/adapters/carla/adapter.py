"""Adapter between CARLA and the simulator-independent core API."""

import importlib
import math
from typing import Any

import numpy as np

from group2_autonomy.core import ControlCommand, ImageFrame, VehicleState
from group2_autonomy.navigation.coordinates import (
    carla_heading_to_core,
    carla_position_to_core,
    carla_yaw_rate_to_core,
)


class CarlaAdapter:
    """Connect CARLA actors/sensors to the common simulator API.

    Coordinate contract:
        CARLA left-handed world XY and clockwise-positive yaw are converted to
        the shared right-handed core XY and anticlockwise-positive heading.
        The core positive steering is left; CARLA positive steering is right.

    Does not import the CARLA Python package when this module is loaded, so
    fake actors may be used for unit tests without CARLA installed.
    """

    def __init__(
        self,
        vehicle: Any,
        camera: Any,
        world: Any,
        *,
        control_factory: Any | None = None,
        camera_height_m: float = 1.4,
        camera_pitch_rad: float = 0.0,
    ) -> None:
        """Store actors, register camera callback and configure camera geometry."""
        self.vehicle = vehicle
        self.camera = camera
        self.world = world
        self.control_factory = control_factory
        self.frame_id = 0

        if not np.isfinite(camera_height_m) or camera_height_m <= 0.0:
            raise ValueError("camera_height_m must be a positive finite value.")
        if not np.isfinite(camera_pitch_rad):
            raise ValueError("camera_pitch_rad must be a finite value.")
        self.camera_height_m = float(camera_height_m)
        self.camera_pitch_rad = float(camera_pitch_rad)

        # Sensor callback is asynchronous in CARLA; reads use the latest frame.
        self._latest_image: Any | None = None
        self.camera.listen(self._on_camera_image)

    def _on_camera_image(self, image: Any) -> None:
        """Keep the newest camera image produced by CARLA."""
        self._latest_image = image

    def read_frame(self) -> ImageFrame:
        """Convert CARLA's BGRA sensor buffer into core RGB ImageFrame."""
        image = self._latest_image
        if image is None:
            raise RuntimeError("No CARLA camera frame has been received yet.")

        width = int(image.width)
        height = int(image.height)
        if width <= 0 or height <= 0:
            raise RuntimeError("CARLA camera returned invalid image dimensions.")

        try:
            horizontal_fov_deg = float(self.camera.attributes["fov"])
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(
                "CARLA camera does not provide a valid 'fov' attribute."
            ) from exc

        horizontal_fov_rad = math.radians(horizontal_fov_deg)
        if not np.isfinite(horizontal_fov_rad) or not 0.0 < horizontal_fov_rad < math.pi:
            raise RuntimeError("CARLA camera returned an invalid horizontal FOV.")

        vertical_fov_rad = 2.0 * math.atan(
            (height / width) * math.tan(horizontal_fov_rad / 2.0)
        )
        if not np.isfinite(vertical_fov_rad) or not 0.0 < vertical_fov_rad < math.pi:
            raise RuntimeError("CARLA camera produced an invalid vertical FOV.")

        # The CARLA RGB sensor encodes four bytes per pixel in BGRA order.
        bgra_data = np.frombuffer(image.raw_data, dtype=np.uint8)
        expected_buffer_size = width * height * 4
        if bgra_data.size != expected_buffer_size:
            raise RuntimeError(
                "Unexpected CARLA camera buffer size: "
                f"expected {expected_buffer_size} bytes, "
                f"received {bgra_data.size}."
            )

        bgra = bgra_data.reshape((height, width, 4))
        rgb = bgra[:, :, [2, 1, 0]].copy()
        timestamp = float(image.timestamp)
        frame = ImageFrame(
            image=rgb,
            timestamp=timestamp,
            frame_id=self.frame_id,
            camera_info={
                "width": width,
                "height": height,
                "projection_model": "perspective",
                "horizontal_fov_rad": horizontal_fov_rad,
                "vertical_fov_rad": vertical_fov_rad,
                "camera_height_m": self.camera_height_m,
                "camera_pitch_rad": self.camera_pitch_rad,
            },
        )
        self.frame_id += 1
        return frame

    def read_vehicle_state(self) -> VehicleState:
        """Convert CARLA's actor state into a right-handed core VehicleState."""
        velocity = self.vehicle.get_velocity()
        transform = self.vehicle.get_transform()
        angular_velocity = self.vehicle.get_angular_velocity()
        snapshot = self.world.get_snapshot()

        velocity_values = np.array(
            [float(velocity.x), float(velocity.y), float(velocity.z)], dtype=float
        )
        position_values = np.array(
            [float(transform.location.x), float(transform.location.y)], dtype=float
        )
        heading_deg = float(transform.rotation.yaw)
        yaw_rate_deg_s = float(angular_velocity.z)
        timestamp = float(snapshot.timestamp.elapsed_seconds)

        if not np.all(np.isfinite(velocity_values)):
            raise RuntimeError("CARLA returned non-finite vehicle velocity data.")
        if not np.all(np.isfinite(position_values)):
            raise RuntimeError("CARLA returned non-finite vehicle position data.")
        if not np.isfinite(heading_deg):
            raise RuntimeError("CARLA returned a non-finite vehicle heading.")
        if not np.isfinite(yaw_rate_deg_s):
            raise RuntimeError("CARLA returned a non-finite yaw rate.")
        if not np.isfinite(timestamp):
            raise RuntimeError("CARLA returned a non-finite simulation timestamp.")

        # Speed is a scalar norm: a change of coordinate handedness does not
        # affect its magnitude. All angular values use radians in core.
        speed_mps = float(np.linalg.norm(velocity_values))
        position = carla_position_to_core(
            (float(position_values[0]), float(position_values[1]))
        )
        heading_rad = carla_heading_to_core(heading_deg)
        yaw_rate_rad_s = carla_yaw_rate_to_core(yaw_rate_deg_s)

        return VehicleState(
            speed_mps=speed_mps,
            position=position,
            heading_rad=heading_rad,
            yaw_rate_rad_s=yaw_rate_rad_s,
            timestamp=timestamp,
        )

    def _create_vehicle_control(
        self, *, throttle: float, steer: float, brake: float
    ) -> Any:
        """Create control with injected test factory or CARLA's native class."""
        if self.control_factory is not None:
            return self.control_factory(throttle=throttle, steer=steer, brake=brake)
        try:
            carla_module = importlib.import_module("carla")
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "The CARLA Python package is required for real CARLA control. "
                "Install CARLA in a supported Python environment."
            ) from exc
        return carla_module.VehicleControl(
            throttle=throttle, steer=steer, brake=brake
        )

    def apply_control(self, command: ControlCommand) -> None:
        """Convert normalized core control into CARLA's vehicle control."""
        # Core positive steer means LEFT; CARLA positive steer means RIGHT.
        steering = -float(np.clip(command.steering, -1.0, 1.0))
        throttle = float(np.clip(command.throttle, 0.0, 1.0))
        brake = float(np.clip(command.brake, 0.0, 1.0))
        control = self._create_vehicle_control(
            throttle=throttle, steer=steering, brake=brake
        )
        self.vehicle.apply_control(control)
