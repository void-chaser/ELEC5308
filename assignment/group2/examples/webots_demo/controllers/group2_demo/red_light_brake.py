"""Distance-based red-light braking safeguard for the Webots BMW demo.

The normal BasicController is proportional in target-speed error and may not
achieve the 1.5 m/s² planning envelope. This optional assist uses the cached
*bumper-gap* to a confirmed map stop line and only raises brake authority for
an active verified RED stop. It does not alter steering, green-light driving,
lane-change gating or perception.
"""

from __future__ import annotations

import math
from dataclasses import replace

from group2_autonomy.core import ControlCommand, PlannedPath, VehicleState


def assist_verified_red_stop(
    vehicle: VehicleState,
    path: PlannedPath,
    command: ControlCommand,
    *,
    speed_sources: dict,
    stop_buffer_m: float = 3.0,
    braking_capacity_mps2: float = 5.0,
    response_allowance_m: float = 1.0,
    conservative_deceleration_mps2: float = 1.5,
    speed_tolerance_mps: float = 0.25,
) -> ControlCommand:
    """Increase brake demand when needed to stop before the painted stripe."""
    if (
        not speed_sources.get("red_light_latched", False)
        or not speed_sources.get("red_light_map_verified", False)
    ):
        return command
    distance = speed_sources.get("red_light_remaining_m")
    if distance is None:
        return command
    try:
        distance = float(distance)
        speed = float(vehicle.speed_mps)
    except (ValueError, TypeError, OverflowError):
        return command
    if not math.isfinite(distance) or not math.isfinite(speed):
        return command
    if speed <= 0.05:
        return replace(command, throttle=0.0, brake=max(command.brake, 0.15)) if distance <= stop_buffer_m else command

    # The original implementation always commanded extra brake whenever a
    # RED was latched, even ~100 m away at 1.4 m/s with a 9.8 m/s *target*.
    # That repeatedly zeroed the throttle and caused the video slow crawl.
    # Only intervene when actual speed exceeds the safe red-stop envelope.
    # Below the envelope, preserve the controller's throttle and brake.
    if (
        conservative_deceleration_mps2 <= 0.0
        or not math.isfinite(conservative_deceleration_mps2)
        or not math.isfinite(speed_tolerance_mps)
        or speed_tolerance_mps < 0.0
    ):
        raise ValueError("red-light brake safety parameters must be finite and valid")
    available = max(0.0, distance - stop_buffer_m - response_allowance_m)
    safe_speed = math.sqrt(
        2.0 * conservative_deceleration_mps2 * available
    )
    if speed <= safe_speed + speed_tolerance_mps:
        return command

    # The ego is above the verified red-light stopping envelope: add brake
    # proportional to required deceleration. Never weaken an existing brake
    # or release a different safety rule's emergency stop.
    required_decel = speed * speed / (2.0 * max(available, 0.05))
    desired_brake = min(1.0, required_decel / braking_capacity_mps2)
    if desired_brake <= command.brake:
        return command
    return replace(command, throttle=0.0, brake=desired_brake)
