"""Adapter between highway-env and the simulator-independent core API."""

from typing import Any

import numpy as np

from group2_autonomy.core import ControlCommand, ImageFrame, VehicleState


class HighwayEnvAdapter:
    """Connect a Gymnasium highway-env instance to the common core contract.

    highway-env's internal XY/heading convention is counterclockwise-positive,
    so no heading/position reflection is needed. Its vehicle's positive
    steering angle also causes an anticlockwise (left) turn. Unlike CARLA,
    steering MUST NOT be sign-inverted on the highway-env boundary.

    Caveat: highway-env render() is a 2D world-surface view, not a front-facing
    perspective camera. Core perception backends that require a perspective
    camera cannot directly consume that rendering as an equivalent input.
    """

    def __init__(self, env: Any) -> None:
        self.env = env
        self.frame_id = 0
        self.last_step_result: Any | None = None
        self._last_state_timestamp: float | None = None
        self._last_heading_rad: float | None = None

    def read_frame(self) -> ImageFrame:
        """Return a copy of highway-env rendered RGB as ImageFrame."""
        image = self.env.render()
        if image is None:
            raise RuntimeError(
                "highway-env returned no rendered image. "
                "Create the environment with render_mode='rgb_array'."
            )

        rgb = np.asarray(image)
        if rgb.ndim != 3 or rgb.shape[2] != 3:
            raise RuntimeError(
                "Unexpected highway-env render shape: "
                f"expected HxWx3 RGB image, received {rgb.shape}."
            )
        if rgb.dtype != np.uint8:
            rgb = np.clip(rgb, 0, 255).astype(np.uint8)
        rgb = rgb.copy()
        timestamp = float(self.env.unwrapped.time)
        frame = ImageFrame(
            image=rgb,
            timestamp=timestamp,
            frame_id=self.frame_id,
            camera_info={
                "width": int(rgb.shape[1]),
                "height": int(rgb.shape[0]),
                "projection_model": "world_surface",
            },
        )
        self.frame_id += 1
        return frame

    def read_vehicle_state(self) -> VehicleState:
        """Convert highway-env ego state into core coordinates and SI units."""
        env = self.env.unwrapped
        vehicle = env.vehicle
        position_values = np.asarray(vehicle.position, dtype=float)
        if position_values.shape != (2,):
            raise RuntimeError(
                "Unexpected highway-env vehicle position shape: "
                f"expected 2 values, received {position_values.shape}."
            )
        speed_mps = float(vehicle.speed)
        heading_rad = float(vehicle.heading)
        timestamp = float(env.time)
        if not np.all(np.isfinite(position_values)):
            raise RuntimeError("highway-env returned non-finite vehicle position data.")
        if not np.isfinite(speed_mps):
            raise RuntimeError("highway-env returned a non-finite vehicle speed.")
        if not np.isfinite(heading_rad):
            raise RuntimeError("highway-env returned a non-finite vehicle heading.")
        if not np.isfinite(timestamp):
            raise RuntimeError("highway-env returned a non-finite simulation timestamp.")

        yaw_rate_rad_s = 0.0
        if self._last_state_timestamp is not None and self._last_heading_rad is not None:
            delta_time = timestamp - self._last_state_timestamp
            if delta_time > 0.0:
                # Correctly handle wraparound across +/-pi.
                heading_delta = (
                    heading_rad - self._last_heading_rad + np.pi
                ) % (2.0 * np.pi) - np.pi
                yaw_rate_rad_s = heading_delta / delta_time
        self._last_state_timestamp = timestamp
        self._last_heading_rad = heading_rad

        return VehicleState(
            speed_mps=speed_mps,
            position=(float(position_values[0]), float(position_values[1])),
            heading_rad=heading_rad,
            yaw_rate_rad_s=float(yaw_rate_rad_s),
            timestamp=timestamp,
        )

    def apply_control(self, command: ControlCommand) -> None:
        """Send [longitudinal, steering] action and advance the environment.

        Unlike the Webots/CARLA APIs, the highway-env Gymnasium step is executed
        here, preserving the current project's run-loop behaviour. It can be
        moved into a dedicated SimulationLifecycle interface in a later PR.
        """
        # Highway-env vehicle kinematics: positive steering increases heading
        # and turns LEFT in its right-handed mathematical XY coordinates.
        steering = float(np.clip(command.steering, -1.0, 1.0))
        longitudinal = float(
            np.clip(command.throttle - command.brake, -1.0, 1.0)
        )
        action = np.array([longitudinal, steering], dtype=np.float32)
        self.last_step_result = self.env.step(action)
