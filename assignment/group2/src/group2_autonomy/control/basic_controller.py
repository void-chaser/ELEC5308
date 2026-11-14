"""Speed-aware steering and longitudinal control module."""

import math

from group2_autonomy.core import ControlCommand, PlannedPath, VehicleState


class BasicController:
    """Basic speed-aware controller for steering and longitudinal control."""

    def __init__(
        self,
        steering_gain: float = 1.0,
        speed_gain: float = 0.12,
        lookahead_distance_m: float = 5.0,
        lookahead_speed_gain: float = 0.15,
        minimum_steering_gain_scale: float = 0.70,
        steering_gain_speed_scale_mps: float = 20.0,
        wheelbase_m: float = 3.0,
        max_steering_angle_rad: float = 0.5,
        max_longitudinal_command: float = 0.8,
        left_turn_lookahead_distance_m: float | None = None,
        left_turn_lookahead_speed_gain: float = 0.08,
        lookahead_change_step_m: float = 0.16,
    ) -> None:
        """Initialise the controller.

        All vehicle, target, and lookahead distances use SI units.

        Args:
            steering_gain: Base gain applied to the steering heading error.
            speed_gain: Gain applied to the longitudinal speed error.
            lookahead_distance_m: Minimum physical lookahead distance in metres.
            lookahead_speed_gain: Additional lookahead distance in metres per
                metre-per-second of vehicle speed.
            minimum_steering_gain_scale: Minimum fraction of the base steering
                gain retained at high speed.
            steering_gain_speed_scale_mps: Speed scale used to reduce steering
                gain as vehicle speed increases.
            wheelbase_m: Vehicle wheelbase used by the Pure Pursuit bicycle
                model. This is a physical vehicle parameter, not a turn-specific
                tuning value.
            max_steering_angle_rad: Physical steering angle represented by a
                normalised steering command of magnitude one.
            max_longitudinal_command: Normal throttle/brake command limit.
        """

        if not math.isfinite(steering_gain) or steering_gain <= 0:
            raise ValueError("steering_gain must be finite and positive")

        if not math.isfinite(speed_gain) or speed_gain <= 0:
            raise ValueError("speed_gain must be finite and positive")

        if not math.isfinite(lookahead_distance_m) or lookahead_distance_m <= 0:
            raise ValueError("lookahead_distance_m must be finite and positive")

        if not math.isfinite(lookahead_speed_gain) or lookahead_speed_gain < 0:
            raise ValueError("lookahead_speed_gain must be finite and non-negative")

        if (
            not math.isfinite(minimum_steering_gain_scale)
            or not 0.0 < minimum_steering_gain_scale <= 1.0
        ):
            raise ValueError("minimum_steering_gain_scale must be in (0, 1]")

        if not math.isfinite(steering_gain_speed_scale_mps) or steering_gain_speed_scale_mps <= 0:
            raise ValueError("steering_gain_speed_scale_mps must be finite and positive")

        if not math.isfinite(wheelbase_m) or wheelbase_m <= 0:
            raise ValueError("wheelbase_m must be finite and positive")

        if not math.isfinite(max_steering_angle_rad) or max_steering_angle_rad <= 0:
            raise ValueError("max_steering_angle_rad must be finite and positive")

        if not math.isfinite(max_longitudinal_command) or not 0.0 < max_longitudinal_command <= 1.0:
            raise ValueError("max_longitudinal_command must be in (0, 1]")

        if left_turn_lookahead_distance_m is not None and (
            not math.isfinite(left_turn_lookahead_distance_m)
            or left_turn_lookahead_distance_m <= 0.0
            or left_turn_lookahead_distance_m > lookahead_distance_m
        ):
            raise ValueError(
                "left_turn_lookahead_distance_m must be positive and <= straight lookahead"
            )
        if (not math.isfinite(left_turn_lookahead_speed_gain)
                or left_turn_lookahead_speed_gain < 0.0):
            raise ValueError("left_turn_lookahead_speed_gain must be finite and nonnegative")
        if not math.isfinite(lookahead_change_step_m) or lookahead_change_step_m <= 0.0:
            raise ValueError("lookahead_change_step_m must be positive and finite")

        self.left_turn_lookahead_distance_m = left_turn_lookahead_distance_m
        self.left_turn_lookahead_speed_gain = left_turn_lookahead_speed_gain
        self.lookahead_change_step_m = lookahead_change_step_m
        self._left_turn_tracking = False
        self._smoothed_lookahead_m: float | None = None
        self.last_steering_lookahead_m: float | None = None

        self.steering_gain = steering_gain
        self.speed_gain = speed_gain
        self.lookahead_distance_m = lookahead_distance_m
        self.lookahead_speed_gain = lookahead_speed_gain
        self.minimum_steering_gain_scale = minimum_steering_gain_scale
        self.steering_gain_speed_scale_mps = steering_gain_speed_scale_mps
        self.wheelbase_m = wheelbase_m
        self.max_steering_angle_rad = max_steering_angle_rad
        self.max_longitudinal_command = max_longitudinal_command

    def compute(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> ControlCommand:
        """Compute steering, throttle and brake commands."""

        steering = self._compute_steering(
            vehicle_state=vehicle_state,
            path=path,
        )

        throttle, brake = self._compute_speed_control(
            vehicle_state=vehicle_state,
            path=path,
        )

        if path.emergency_stop:
            throttle, brake = 0.0, 1.0

        return ControlCommand(
            steering=steering,
            throttle=throttle,
            brake=brake,
            timestamp=path.timestamp,
        )

    def _lookahead_distance_for_speed(self, speed_mps: float) -> float:
        """Return the requested physical steering lookahead distance."""

        safe_speed_mps = max(0.0, float(speed_mps))

        return self.lookahead_distance_m + safe_speed_mps * self.lookahead_speed_gain

    def set_left_turn_tracking(self, enabled: bool) -> None:
        """Only the route-aware Webots driver toggles turn-specific preview."""
        if not isinstance(enabled, bool):
            raise TypeError("enabled must be bool")
        self._left_turn_tracking = enabled

    def _steering_lookahead(self, speed_mps: float) -> float:
        normal = self._lookahead_distance_for_speed(speed_mps)
        if self.left_turn_lookahead_distance_m is None:
            self.last_steering_lookahead_m = normal
            return normal
        goal = normal
        if self._left_turn_tracking:
            goal = (
                self.left_turn_lookahead_distance_m
                + max(0.0, speed_mps) * self.left_turn_lookahead_speed_gain
            )
        if self._smoothed_lookahead_m is None:
            self._smoothed_lookahead_m = normal
        error = goal - self._smoothed_lookahead_m
        step = self.lookahead_change_step_m
        self._smoothed_lookahead_m += max(-step, min(step, error))
        self.last_steering_lookahead_m = self._smoothed_lookahead_m
        return self._smoothed_lookahead_m

    def _select_lookahead_waypoint(
        self,
        path: PlannedPath,
        lookahead_distance_m: float,
    ) -> tuple[float, float]:
        """Select the waypoint at a requested accumulated path distance.

        Distance is accumulated along path segments, so the steering target is
        independent of waypoint sampling density. The final waypoint is used
        when the requested lookahead extends beyond the available local path.
        """

        if not path.waypoints:
            return (0.0, 0.0)

        if len(path.waypoints) == 1:
            return path.waypoints[0]

        accumulated_distance_m = 0.0

        for index in range(1, len(path.waypoints)):
            previous_x, previous_y = path.waypoints[index - 1]
            current_x, current_y = path.waypoints[index]

            segment_length_m = math.hypot(
                current_x - previous_x,
                current_y - previous_y,
            )

            if not math.isfinite(segment_length_m):
                continue

            next_distance_m = accumulated_distance_m + segment_length_m

            if segment_length_m > 1e-9 and next_distance_m >= lookahead_distance_m:
                remaining_distance_m = lookahead_distance_m - accumulated_distance_m

                interpolation_ratio = max(
                    0.0,
                    min(
                        1.0,
                        remaining_distance_m / segment_length_m,
                    ),
                )

                return (
                    previous_x + interpolation_ratio * (current_x - previous_x),
                    previous_y + interpolation_ratio * (current_y - previous_y),
                )

            accumulated_distance_m = next_distance_m

        return path.waypoints[-1]

    def _compute_steering(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> float:
        """Compute speed-aware steering from a local vehicle-coordinate path."""

        if not path.waypoints:
            return 0.0

        speed_mps = max(0.0, float(vehicle_state.speed_mps))

        lookahead_distance_m = self._steering_lookahead(speed_mps)

        target_x, target_y = self._select_lookahead_waypoint(
            path=path,
            lookahead_distance_m=lookahead_distance_m,
        )

        # PlannedPath uses local vehicle coordinates: +x is forward and +y is
        # left. Pure Pursuit turns the perception/planner-provided path geometry
        # directly into a curvature command. This keeps the *direction to drive*
        # in the path rather than encoding left/right turn strength in the
        # controller.
        target_distance_sq = target_x * target_x + target_y * target_y
        if target_distance_sq <= 1e-9:
            return 0.0

        path_curvature = 2.0 * target_y / target_distance_sq
        desired_steering_angle = math.atan(self.wheelbase_m * path_curvature)

        # Reduce steering sensitivity gradually as speed increases,
        # while retaining enough steering authority for curved roads.
        steering_gain_scale = max(
            self.minimum_steering_gain_scale,
            1.0 - speed_mps / self.steering_gain_speed_scale_mps,
        )

        steering = (
            self.steering_gain
            * steering_gain_scale
            * desired_steering_angle
            / self.max_steering_angle_rad
        )

        return max(-1.0, min(1.0, steering))

    def _compute_speed_control(
        self,
        vehicle_state: VehicleState,
        path: PlannedPath,
    ) -> tuple[float, float]:
        """Compute smoother throttle and brake commands from speed error."""

        # Fail safely when no valid path is available.
        if not path.waypoints:
            return 0.0, 1.0

        speed_error = path.target_speed_mps - vehicle_state.speed_mps

        if speed_error > 0:
            throttle = min(
                self.max_longitudinal_command,
                self.speed_gain * speed_error,
            )
            brake = 0.0

        elif speed_error < 0:
            throttle = 0.0

            # A zero target speed is an explicit stop request.
            # Allow full braking so STOP signs, obstacles, and other
            # safety stops are not weakened by the normal command limit.
            if path.target_speed_mps <= 0.0:
                brake = min(
                    1.0,
                    self.speed_gain * abs(speed_error),
                )
            else:
                brake = min(
                    self.max_longitudinal_command,
                    self.speed_gain * abs(speed_error),
                )

        else:
            throttle = 0.0
            brake = 0.0

        return throttle, brake
