"""Configuration and boundary rules for the road-only test drive.

This module is pure Python with no Webots import, so the start authorisation, the test
interval and the stop boundary can be unit-tested. The demo controller reads these
rules; it does not duplicate them.

Every number is fixed here with its source. The acceptance tolerances in the stage-1 plan
must not be relaxed after a run.
"""
from __future__ import annotations

import itertools
import math
import os
from dataclasses import dataclass

#: Mode selector and authorisation. Both are required; either one alone refuses to start.
MODE_ARGUMENT = "road_only_test"
AUTHORISATION_ENV = "GROUP2_ROAD_ONLY_AUTHORISED"
AUTHORISATION_VALUE = "1"

#: Test interval on the obstacle-free straight lane G_V_C_1_2:F0 (north-bound, 127 m).
#: Start: the first waypoint of the lane, y = -300.0 m. Source: the navigation graph.
TEST_LANE_ID = "G_V_C_1_2:F0"
TEST_START_Y_M = -300.0
TEST_LANE_X_M = -1.75
TEST_JUNCTION_ID = "G_C2"
JUNCTION_RADIUS_M = 23.0
#: The test end lies 25 m before the junction boundary. Source: the lane is 127 m long and the
#: junction boundary is at s = 127 m (23.07 m from the centre of G_C2); 25 m leaves a margin of
#: about 1.6 times the stop distance below.
TEST_END_MARGIN_BEFORE_JUNCTION_M = 25.0

#: Speed. Cruise on this road is 13.89 m/s; road-only uses a conservative cap instead.
ROAD_ONLY_SPEED_CAP_MPS = 5.0

#: Perception freshness. Stricter than the demo's 0.30 s because road-only does not tolerate
#: stale vision. Matches BasicPlanner's road_only_max_age_s default.
ROAD_ONLY_MAX_AGE_S = 0.2
#: Minimum lane confidence is the demo's existing value.
ROAD_ONLY_MIN_CONFIDENCE = 0.30
#: Centreline validity bounds, the planner's road-only defaults, stated here so the demo passes
#: the same values the offline tests check. The 0.5 m step is an engineering choice, not calibrated.
ROAD_ONLY_MIN_FORWARD_M = 10.0
ROAD_ONLY_MAX_STEP_M = 0.5

#: Stop dynamics. These are the planner's road-only defaults, stated here so the boundary
#: calculation and the planner use the same numbers.
COMFORT_DECEL_MPS2 = 1.5
CONTROL_DELAY_S = 0.3
STOP_MARGIN_M = 2.0
#: Front extent of the vehicle from its reference point (the BmwX5 collision box, sensor_geometry).
FRONT_EXTENT_M = 3.6775

#: The test lane runs in +y, so its heading is +90 degrees in the Webots world frame
#: (yaw from +X counter-clockwise). Stated here so the log can report the vehicle heading,
#: the lane heading and their normalised difference without inferring one from the other.
TEST_LANE_HEADING_RAD = math.pi / 2.0


def lateral_error_m(position_x_m: float) -> float:
    """Signed lateral error of the reference point from the lane centre (+ = vehicle left).

    With the lane heading at +90 degrees the vehicle local +y (left) maps to world -x, so
    the world-x error changes sign: lateral_error_m = -(x - TEST_LANE_X_M).
    """
    return -(_require_finite("position_x_m", position_x_m) - TEST_LANE_X_M)


def normalize_angle(angle_rad: float) -> float:
    """Wrap an angle to (-pi, pi] so a heading difference never reports multiples of 2*pi."""
    value = _require_finite("angle_rad", angle_rad)
    wrapped = math.fmod(value + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def heading_error_rad(vehicle_heading_rad: float,
                      lane_heading_rad: float = TEST_LANE_HEADING_RAD) -> float:
    """Normalised vehicle heading minus lane heading in radians (+ = vehicle points left)."""
    return normalize_angle(_require_finite("vehicle_heading_rad", vehicle_heading_rad)
                           - _require_finite("lane_heading_rad", lane_heading_rad))


def path_lateral_offset_m(position, points) -> float | None:
    """Signed lateral offset of a world position from a world polyline (+ = left of travel).

    The projection uses the nearest segment of the given order, with the same left-normal
    convention as the issue-#24 offset oracle: for segment direction (dx, dy) the signed
    distance is (dx * dy_delta - dy * dx_delta) / length. None when the polyline has no
    usable segment.
    """
    if points is None or len(points) < 2:
        return None
    x = float(position[0])
    y = float(position[1])
    best: tuple[float, float] | None = None
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        dx = float(bx) - float(ax)
        dy = float(by) - float(ay)
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = ((x - float(ax)) * dx + (y - float(ay)) * dy) / length_sq
        t = max(0.0, min(1.0, t))
        px = float(ax) + t * dx
        py = float(ay) + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            best = (distance, (dx * (y - py) - dy * (x - px)) / math.sqrt(length_sq))
    return None if best is None else best[1]


def boundary_entry_crossing_m(speed_mps: float = ROAD_ONLY_SPEED_CAP_MPS) -> float:
    """Front remaining distance at which the speed cap first falls below the ceiling.

    Solving v * tau + v^2 / (2a) + M = D_front at v = ROAD_ONLY_SPEED_CAP_MPS gives 11.8333 m
    for the declared constants. This is the correct ceiling crossing. The 4.92 m/s crossing is
    11.5448 m and must not be used as the 5.0 m/s entry threshold: the vehicle cannot be at
    5.0 m/s there by construction.
    """
    speed = _require_finite("speed_mps", speed_mps)
    if speed < 0.0:
        raise ValueError("speed must be non-negative")
    return (STOP_MARGIN_M + speed * CONTROL_DELAY_S
            + speed * speed / (2.0 * COMFORT_DECEL_MPS2))


def stop_cause(*, emergency_stop: bool, perception_stale: bool, vision_valid,
               boundary_reason, vision_fault_active: bool) -> str:
    """One explicit cause for the current cycle's speed target, so a stop is not inferred.

    The order follows the planner: an emergency stop and stale perception are fail-closed
    states; the test-end boundary is reported when it is the reason the target was lowered;
    a vision fault is reported only when the loss is what made the lane unusable.
    no_vision_geometry is the ordinary start-up state before the first valid frame, not a
    fault. There is no operator STOP input in this controller.
    """
    if emergency_stop:
        return "emergency_stop"
    if perception_stale:
        return "perception_stale"
    if boundary_reason in ("test_end_curve", "test_end_stop", "front_at_or_past_test_end"):
        return "test_end_boundary"
    if vision_valid is False and vision_fault_active:
        return "vision_unavailable"
    if vision_valid is False:
        return "no_vision_geometry"
    return "none"


@dataclass(frozen=True)
class StopBoundary:
    """Distances along the lane, in metres. reference_* uses the vehicle reference point.

    test_end_s_m and reference_at_stop_s_m are arc lengths from the lane start.
    reference_remaining_needed_m is the reference-point distance the vehicle needs to stop
    with its front front_margin_at_stop_m before the test end, so it includes the front
    extent. It is therefore never comparable with a front remaining distance.
    """

    test_end_s_m: float
    reference_remaining_needed_m: float
    reference_at_stop_s_m: float
    front_margin_at_stop_m: float


@dataclass(frozen=True)
class DistanceReading:
    """One cycle's distance to the test end, in the two frames this module distinguishes.

    reference_* is measured from the vehicle REFERENCE POINT, which is the Webots node
    position and the value carried by VehicleState.position. front_* is measured from the
    FRONT of the vehicle, FRONT_EXTENT_M ahead of the reference point.

    The stop is judged by the front, so the speed cap is a function of front_remaining_m
    alone. The front offset is converted exactly once, by front_remaining_from_reference or
    reference_remaining_from_front; no other function subtracts it.
    """

    reference_s_m: float
    reference_remaining_m: float
    front_remaining_m: float
    test_end_s_m: float


def authorised(argv, environ=None) -> bool:
    """Return True only when the mode argument and the authorisation variable are both present."""
    environ = os.environ if environ is None else environ
    return (MODE_ARGUMENT in list(argv)
            and environ.get(AUTHORISATION_ENV) == AUTHORISATION_VALUE)


def _require_finite(name: str, value: float) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def lane_reference_s_m(reference_y_m: float, lane_start_y_m: float) -> float:
    """Arc length of the vehicle REFERENCE POINT from the lane start.

    The test lane runs in +y and is straight, so arc length equals y minus the start y.
    """
    return (_require_finite("reference_y_m", reference_y_m)
            - _require_finite("lane_start_y_m", lane_start_y_m))


def test_end_s_m(lane_length_m: float) -> float:
    """Arc-length position of the test end on the lane: 25 m before the junction boundary."""
    if not math.isfinite(lane_length_m) or lane_length_m <= JUNCTION_RADIUS_M:
        raise ValueError("lane length must exceed the junction radius")
    boundary_s = lane_length_m  # the lane ends at the junction boundary
    return boundary_s - TEST_END_MARGIN_BEFORE_JUNCTION_M


def reference_remaining_to_test_end_m(
        reference_y_m: float, lane_start_y_m: float, lane_length_m: float) -> float:
    """Distance from the vehicle REFERENCE POINT to the test end.

    A negative value means the reference point is already past the test end.
    """
    end_s = test_end_s_m(_require_finite("lane_length_m", lane_length_m))
    return end_s - lane_reference_s_m(reference_y_m, lane_start_y_m)


def front_remaining_from_reference(reference_remaining_m: float) -> float:
    """Convert a REFERENCE-POINT remaining distance to a FRONT remaining distance.

    This is the single place in this module where the front offset is applied to a remaining
    distance.
    """
    return _require_finite("reference_remaining_m", reference_remaining_m) - FRONT_EXTENT_M


def reference_remaining_from_front(front_remaining_m: float) -> float:
    """Convert a FRONT remaining distance back to a REFERENCE-POINT remaining distance."""
    return _require_finite("front_remaining_m", front_remaining_m) + FRONT_EXTENT_M


def front_remaining_to_test_end_m(
        reference_y_m: float, lane_start_y_m: float, lane_length_m: float) -> float:
    """Distance from the vehicle FRONT to the test end.

    A negative value means the front is already past the test end.
    """
    return front_remaining_from_reference(
        reference_remaining_to_test_end_m(reference_y_m, lane_start_y_m, lane_length_m))


def distance_reading(
        reference_y_m: float, lane_start_y_m: float, lane_length_m: float) -> DistanceReading:
    """Both frames of one cycle's distance to the test end, from one measurement."""
    reference_remaining = reference_remaining_to_test_end_m(
        reference_y_m, lane_start_y_m, lane_length_m)
    return DistanceReading(
        reference_s_m=lane_reference_s_m(reference_y_m, lane_start_y_m),
        reference_remaining_m=reference_remaining,
        front_remaining_m=front_remaining_from_reference(reference_remaining),
        test_end_s_m=test_end_s_m(lane_length_m),
    )


def braking_reference_distance_m(speed_mps: float) -> float:
    """Distance the REFERENCE POINT travels while stopping: control delay plus deceleration.

    This is the bare curve v * delay + v^2 / (2a). It does not include the front extent or the
    margin; stop_distance_m adds those.
    """
    if not math.isfinite(speed_mps) or speed_mps < 0.0:
        raise ValueError("speed must be finite and non-negative")
    return speed_mps * CONTROL_DELAY_S + speed_mps * speed_mps / (2.0 * COMFORT_DECEL_MPS2)


def stop_distance_m(speed_mps: float) -> float:
    """REFERENCE-POINT distance needed so the FRONT stops STOP_MARGIN_M before the test end.

    It adds the front extent and the margin, because the requirement is stated by the front.
    The result is therefore a reference-point distance and must not be passed to
    speed_cap_for_front_remaining; convert it with front_remaining_from_reference (or subtract
    FRONT_EXTENT_M once) first.
    """
    return braking_reference_distance_m(speed_mps) + FRONT_EXTENT_M + STOP_MARGIN_M


def boundary_for(lane_length_m: float, speed_mps: float) -> StopBoundary:
    """Check that a stop at the test end is possible from the given speed.

    The vehicle front must be inside the test interval when it stops. If the reference-point
    distance needed does not fit before the test end, the interval is refused rather than
    extended.
    """
    end_s = test_end_s_m(lane_length_m)
    need = stop_distance_m(speed_mps)
    reference_at_stop = end_s - need
    if reference_at_stop < 0.0:
        raise ValueError(f"speed {speed_mps:.2f} m/s cannot stop inside the test interval")
    return StopBoundary(
        test_end_s_m=end_s,
        reference_remaining_needed_m=need,
        reference_at_stop_s_m=reference_at_stop,
        front_margin_at_stop_m=STOP_MARGIN_M,
    )


def speed_cap_for_front_remaining(front_remaining_m: float) -> float:
    """Largest speed that can stop within the remaining distance from the FRONT to the end.

    The contract is v * delay + v^2 / (2a) + STOP_MARGIN_M <= front_remaining_m, so
    budget = front_remaining_m - STOP_MARGIN_M. The front offset must already have been
    converted once by the caller. Subtracting FRONT_EXTENT_M here as well would double count
    it: the declared 2 m margin would become 5.6775 m and the vehicle would be forced to stop
    about 3.68 m early.

    The result is also bounded by ROAD_ONLY_SPEED_CAP_MPS, so a long remaining distance can
    only raise the cap to the ceiling, never above it.
    """
    front = _require_finite("front_remaining_m", front_remaining_m)
    budget = front - STOP_MARGIN_M
    if budget <= 0.0:
        return 0.0
    a = COMFORT_DECEL_MPS2
    d = CONTROL_DELAY_S
    # Solve v * d + v^2 / (2a) <= budget for v >= 0.
    v = math.sqrt((a * d) ** 2 + 2.0 * a * budget) - a * d
    return max(0.0, min(v, ROAD_ONLY_SPEED_CAP_MPS))


def limit_target_speed(target_speed_mps: float, front_remaining_m: float) -> float:
    """Return the target speed after the test-end boundary. It can only lower a target.

    front_remaining_m is the remaining distance from the vehicle FRONT to the test end;
    see front_remaining_to_test_end_m.
    """
    if not math.isfinite(target_speed_mps) or target_speed_mps < 0.0:
        raise ValueError("target speed must be finite and non-negative")
    cap = speed_cap_for_front_remaining(front_remaining_m)
    return min(target_speed_mps, cap)


#: Test lane geometry used by the boundary callback. Checked against the navigation graph by
#: the offline tests (lane start y and length of G_V_C_1_2:F0).
TEST_LANE_START_Y_M = -300.0
TEST_LANE_LENGTH_M = 127.0


def boundary_cap_for_state(state, planner_target_mps: float) -> dict:
    """Boundary cap for one vehicle state; the planner's road-only boundary callback.

    The planner calls this as (state, planner_target) and keeps the result in
    last_road_only_boundary; it then returns a path whose target is min(target, cap). The
    controller therefore computes once from the same target the log reports.

    planner_target_mps is accepted so the callback matches the planner protocol; the cap
    itself depends on the remaining distance only. It never raises a target and never clears
    an emergency stop.
    """
    return _boundary_cap(state, TEST_LANE_START_Y_M, TEST_LANE_LENGTH_M)


def _boundary_cap(state, lane_start_y_m: float, lane_length_m: float) -> dict:
    """Boundary cap for the given test-lane geometry."""
    reading = distance_reading(float(state.position[1]), lane_start_y_m, lane_length_m)
    cap = speed_cap_for_front_remaining(reading.front_remaining_m)
    if reading.front_remaining_m <= 0.0:
        reason = "front_at_or_past_test_end"
    elif cap <= 0.0:
        reason = "test_end_stop"
    elif cap >= ROAD_ONLY_SPEED_CAP_MPS:
        reason = "test_end_clear"
    else:
        reason = "test_end_curve"
    return {
        "cap_mps": cap,
        "reason": reason,
        "reference_s_m": reading.reference_s_m,
        "reference_remaining_m": reading.reference_remaining_m,
        "front_remaining_m": reading.front_remaining_m,
        "test_end_s_m": reading.test_end_s_m,
        "front_extent_m": FRONT_EXTENT_M,
        "stop_margin_m": STOP_MARGIN_M,
        "decel_mps2": COMFORT_DECEL_MPS2,
        "control_delay_s": CONTROL_DELAY_S,
        "speed_cap_mps": ROAD_ONLY_SPEED_CAP_MPS,
    }


#: Stop-model and stop-boundary parameters, as keyword arguments of BasicPlanner. They are the
#: same numbers as the constants above, so the planner and the boundary arithmetic agree.
COMFORT_DECELERATION_KWARG = "road_only_stop_decel_mps2"


def road_only_planner_options() -> dict:
    """Road-only keyword arguments for BasicPlanner, with this test's values.

    The demo passes them only when the road-only mode is authorised. The perception age limit
    and the minimum lane confidence are chosen by the demo, not here, so no keyword is given
    twice in one call.

    The test-end boundary is applied by the planner, not after the controller: the planner
    returns a path whose target is min(its own target, boundary cap), so the controller
    computes exactly once from the target the log reports.
    """
    return {
        "road_only_vision": True,
        "road_only_max_age_s": ROAD_ONLY_MAX_AGE_S,
        "road_only_stop_decel_mps2": COMFORT_DECEL_MPS2,
        "road_only_stop_margin_m": STOP_MARGIN_M,
        "road_only_control_delay_s": CONTROL_DELAY_S,
        "road_only_min_forward_m": ROAD_ONLY_MIN_FORWARD_M,
        "road_only_max_step_m": ROAD_ONLY_MAX_STEP_M,
        "road_only_boundary_cap_fn": boundary_cap_for_state,
    }


NAVIGATION_ARGUMENT = "navigation_guidance"


def resolve_run_mode(argv, environ=None) -> dict:
    """Decide the run mode from the command-line arguments and the environment.

    Returns a plain dictionary so that the demo and the tests read the same decision:

    * road_only: the mode argument is present.
    * navigation_enabled: the navigation argument is present and road-only is not.
    * error: None when the combination may start, otherwise the reason to refuse.

    Road-only needs the mode argument AND the authorisation variable. Road-only combined with
    navigation is refused, because the two drive paths are mutually exclusive.
    """
    args = list(argv)
    environ = os.environ if environ is None else environ
    road_only = MODE_ARGUMENT in args
    navigation = NAVIGATION_ARGUMENT in args
    error = None
    if road_only and not authorised(args, environ):
        error = "road_only_test needs " + AUTHORISATION_ENV + "=1 and the mode argument"
    elif road_only and navigation:
        error = "road_only_test and navigation_guidance are mutually exclusive"
    return {
        "road_only": road_only,
        "navigation_enabled": navigation and not road_only,
        "error": error,
    }


def planner_settings(road_only: bool, legacy_perception_age_s: float) -> dict:
    """The perception age and the road-only planner keywords for the chosen mode.

    The legacy mode returns the legacy age and no road-only keyword, so BasicPlanner keeps its
    defaults. The road-only mode returns the road-only age and the road-only keywords.
    """
    if road_only:
        return {
            "perception_age_s": ROAD_ONLY_MAX_AGE_S,
            "road_only_options": road_only_planner_options(),
        }
    return {"perception_age_s": legacy_perception_age_s, "road_only_options": {}}
