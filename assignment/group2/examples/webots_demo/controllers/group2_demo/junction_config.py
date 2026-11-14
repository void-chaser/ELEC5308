"""Frozen configuration for the Issue #49 junction validation mode.

This mode drives a small, explicitly declared set of real city junctions: it keeps the ordinary
road on the visual ego-corridor, uses a locked map connector only through the junction and its
bounded handover region, and hands lateral control back to vision on the declared exit lane.

Everything here is fixed BEFORE a run. The acceptance tolerances must not be relaxed after a
result. The module is pure Python (no Webots import) so the route catalogue, the phase limits
and the stop geometry can be unit-tested and hashed into the run record.

Scope (Issue #49 item 4):
- straight, left and right execution at G_C2, and a two-junction G_C2 -> G_C3 route;
- no lane change, no overtaking, no traffic-light, obstacle or LiDAR decision;
- only the lanes listed in ROUTES and CALIBRATION_PROFILES.

Issue #47 (multi-head traffic signals) is developed independently and is not used here.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

#: Mode selector and authorisation. Both are required; either one alone refuses to start.
MODE_ARGUMENT = "junction_test"
AUTHORISATION_ENV = "GROUP2_JUNCTION_AUTHORISED"
AUTHORISATION_VALUE = "1"

#: Operator control channel. A JSON file is polled; a new request can STOP the run or replace
#: the route with another catalogue entry. STOP is latched and is never cleared by a later
#: request. The file is never written by the controller.
REQUEST_ENV = "GROUP2_JUNCTION_REQUEST"
REQUEST_KEYS = ("request_id", "action", "route_id", "route_epoch")
ACTION_NAVIGATE = "navigate"
ACTION_STOP = "stop"

#: Road speed cap for the frozen test modes. The ordinary road remains limited by the usable
#: visual length; this cap is the ceiling the junction planner can never exceed there.
#:
#: The normal vision-navigation entry does NOT use this value as its road limit.  It builds the
#: policy with `road_speed_cap_mps=None` (dynamic mode) or with the low-speed profile's explicit
#: ceiling, so a recognised speed-limit sign can change the target.  The constant stays here
#: because the junction validation mode and the low-speed regression profile bind it by name.
ROAD_SPEED_CAP_MPS = 5.0
#: Absolute ceiling of the vehicle/planner chain (BasicPlanner.MAX_CRUISE_SPEED_MPS).  It is not a
#: road limit: it only stops the geometric stop curve from returning an unbounded number when the
#: route end is far away, and it lets a boundary report "clear" in dynamic mode.
ABSOLUTE_SPEED_CEILING_MPS = 25.0
#: Reacquire speed cap: after a junction the vehicle is slower than on the open road until the
#: visual lane is confirmed.
REACQUIRE_SPEED_CAP_MPS = 4.0
#: Comfort deceleration used by the approach and reacquire speed profiles and by the route-end
#: stop curve. The same value the accepted road-only baseline uses.
COMFORT_DECEL_MPS2 = 1.5
CONTROL_DELAY_S = 0.3
STOP_MARGIN_M = 2.0
#: Front extent of the BmwX5 collision box from the reference point, as in road_only_config.
FRONT_EXTENT_M = 3.6775
#: Maximum lateral acceleration used to derive the connector speed from its real radius.
#: 1.5 m/s^2 is a comfort value, below the planner's own curvature limit.
CONNECTOR_LATERAL_ACCEL_MPS2 = 1.5
#: Lowest traverse speed the speed profile asks for; a stop request still commands zero.
TRAVERSE_MIN_SPEED_MPS = 1.5

#: Bounded handover boundaries, in route arc length relative to the connector's entry station.
#: 20 m covers the observed expiry of the corridor model's usable length on the left approach
#: lane before the stop/lane-end markings; the executed geometry inside this window is still the
#: declared entry lane, not the connector, and the map path never starts before this station.
APPROACH_START_M = 20.0
#: Map control may start at most this far before the connector entry; earlier geometry is visual.
HANDOVER_LEAD_M = 2.0
#: If a continuous join is not available by this point past the entry, the cycle is a failure.
HANDOVER_LATEST_M = 4.0
#: Traverse ends this far past the connector exit station, so the whole body leaves the junction.
EXIT_CONFIRM_M = 2.0
#: Lateral and heading continuity required at the visual-to-connector join.
HANDOVER_MAX_LATERAL_M = 0.75
HANDOVER_MAX_HEADING_DEG = 12.0
#: Maximum lateral departure from the locked connector while traversing.
TRAVERSE_MAX_LATERAL_M = 2.0
#: Hard bounds on the map-controlled region, from the entry station.
TRAVERSE_MAX_TIME_S = 20.0
#: Reacquire must finish within this time and distance past the connector exit station.
REACQUIRE_MAX_TIME_S = 6.0
REACQUIRE_MAX_DISTANCE_M = 20.0
#: A stable visual lane is required before handing back. These are two separate quantities:
#: at least this many DISTINCT new observations (a reused camera frame keeps its original
#: timestamp and does not count), held continuously for at least REACQUIRE_STABLE_HOLD_S on the
#: control clock from the first accepted new observation. An invalid or unaligned observation
#: resets the count and the hold. The names match the criteria fields in
#: junction_closed_loop_tolerances_v2.json.
REACQUIRE_STABLE_FRAMES_MIN = 3
REACQUIRE_STABLE_HOLD_S = 0.3
#: Visual-to-exit-lane agreement at 5 m and 10 m ahead, and the heading bound.
REACQUIRE_MAX_LATERAL_NEAR_M = 0.65
REACQUIRE_MAX_LATERAL_FAR_M = 0.90
REACQUIRE_MAX_HEADING_DEG = 15.0
#: Ordinary road visual validity (same values as the accepted road-only mode).
VISION_MIN_CONFIDENCE = 0.30
VISION_MIN_FORWARD_M = 10.0
VISION_MAX_STEP_M = 0.5
VISION_MAX_AGE_S = 0.2

#: Route-end stop geometry (reference point to route end). The vehicle front must stop
#: STOP_MARGIN_M before the declared route end.
ROUTE_END_FRONT_TOLERANCE_M = 0.5

#: Junction geometry acceptance, copied from scenarios/junction_validation_J3.json
#: geometry_acceptance, which was fixed before the earlier connector verification. Reusing the
#: same numbers means a connector that the accepted offline check accepts is not re-tuned here.
GEOMETRY_VEHICLE_FRONT_M = 3.6775
GEOMETRY_VEHICLE_REAR_M = 0.8775
GEOMETRY_VEHICLE_WIDTH_M = 1.73
GEOMETRY_WHEELBASE_M = 3.0
GEOMETRY_MAX_STEERING_RAD = 0.5
GEOMETRY_JUNCTION_RADIUS_M = 23.0
GEOMETRY_LANE_HALF_BAND_M = 1.75
GEOMETRY_ENDPOINT_LATERAL_M = 0.05
GEOMETRY_ENDPOINT_HEADING_DEG = 1.0


@dataclass(frozen=True)
class RouteSpec:
    """One frozen test route: real start lane, real goal, and the expected connector chain."""

    route_id: str
    description: str
    start_lane_id: str
    start_waypoint_id: str
    goal_waypoint_id: str
    goal_lane_id: str
    #: (junction_id, connector_id, action, entry_lane_id, exit_lane_id), in traversal order.
    expected_connectors: tuple[tuple[str, str, str, str, str], ...]
    requires_lane: str
    scenario: str


ROUTES: dict[str, RouteSpec] = {
    "j-straight": RouteSpec(
        route_id="j-straight",
        description="G_C2 straight: G_V_C_1_2:F0 (right of two) -> G_V_C_2_3:F0; stop on the exit lane",
        start_lane_id="G_V_C_1_2:F0",
        start_waypoint_id="G_V_C_1_2:F0:00000",
        goal_waypoint_id="G_V_C_2_3:F0:00020",
        goal_lane_id="G_V_C_2_3:F0",
        expected_connectors=(
            ("G_C2", "G_C2:C00073", "straight", "G_V_C_1_2:F0", "G_V_C_2_3:F0"),
        ),
        requires_lane="G_V_C_1_2:F0",
        scenario="single_junction_straight",
    ),
    "j-left": RouteSpec(
        route_id="j-left",
        description="G_C2 left: G_V_C_1_2:F1 (left of two) -> G_H_2_B_C:B2; stop on the exit lane",
        start_lane_id="G_V_C_1_2:F1",
        start_waypoint_id="G_V_C_1_2:F1:00000",
        goal_waypoint_id="G_H_2_B_C:B2:00026",
        goal_lane_id="G_H_2_B_C:B2",
        expected_connectors=(
            ("G_C2", "G_C2:C00079", "left", "G_V_C_1_2:F1", "G_H_2_B_C:B2"),
        ),
        requires_lane="G_V_C_1_2:F1",
        scenario="single_junction_left",
    ),
    "j-right": RouteSpec(
        route_id="j-right",
        description="G_C2 right: G_V_C_1_2:F0 -> G_H_2_C_D:F0; stop on the exit lane",
        start_lane_id="G_V_C_1_2:F0",
        start_waypoint_id="G_V_C_1_2:F0:00000",
        goal_waypoint_id="G_H_2_C_D:F0:00026",
        goal_lane_id="G_H_2_C_D:F0",
        expected_connectors=(
            ("G_C2", "G_C2:C00074", "right", "G_V_C_1_2:F0", "G_H_2_C_D:F0"),
        ),
        requires_lane="G_V_C_1_2:F0",
        scenario="single_junction_right",
    ),
    "j-two-junction": RouteSpec(
        route_id="j-two-junction",
        description=(
            "G_C2 straight onto the right lane G_V_C_2_3:F0, then G_C3 right onto "
            "G_H_3_C_D:F0: the first exit lane is the second connector's entry lane"
        ),
        start_lane_id="G_V_C_1_2:F0",
        start_waypoint_id="G_V_C_1_2:F0:00000",
        goal_waypoint_id="G_H_3_C_D:F0:00026",
        goal_lane_id="G_H_3_C_D:F0",
        expected_connectors=(
            ("G_C2", "G_C2:C00073", "straight", "G_V_C_1_2:F0", "G_V_C_2_3:F0"),
            ("G_C3", "G_C3:C00102", "right", "G_V_C_2_3:F0", "G_H_3_C_D:F0"),
        ),
        requires_lane="G_V_C_1_2:F0",
        scenario="two_junctions",
    ),
}


@dataclass(frozen=True)
class CalibrationProfile:
    """A perception-output lateral calibration with its evidence and applicability."""

    name: str
    bias_m: float
    fitted_on: str
    evidence: str
    applies_to_lane_ids: tuple[str, ...]


#: The accepted road-only profile: a constant +0.099206 m corridor bias (model left of map),
#: fitted on six static poses of the G_V_C_1_2:F0 approach lane and held out on three. It is a
#: perception-output correction, not map feedback.
APPROACH_CALIBRATION = CalibrationProfile(
    name="issue49_static_approach_20261105",
    bias_m=0.099206,
    fitted_on="G_V_C_1_2:F0 lateral -0.5/0/+0.5 m, y=-300/-280 m (6 poses)",
    evidence="docs/issue49-evidence/20261105-offset-diagnosis/static_analysis.json",
    # Only the lane the profile was fitted on. The left approach (F1) is 3.5 m away; the
    # measured steady-state error with this profile applied there was 0.19 m, so extending the
    # fitted value would claim an applicability the static experiment never tested. F1 runs
    # uncalibrated and is accepted inside the frozen 0.40 m road band.
    applies_to_lane_ids=("G_V_C_1_2:F0",),
)

#: Independent static validation of the same constant on the exit lanes of this round. Filled in
#: only when a separate static capture supports it; an empty tuple means "not applied here".
EXIT_CALIBRATION = CalibrationProfile(
    name="issue49_static_exit_20261105",
    bias_m=0.099206,
    fitted_on="not fitted here: same constant as the approach profile",
    evidence="docs/issue49-evidence/20261105-junction-calibration/static_analysis.json",
    applies_to_lane_ids=(),
)

CALIBRATION_PROFILES: tuple[CalibrationProfile, ...] = (APPROACH_CALIBRATION, EXIT_CALIBRATION)


def calibration_for_lane(lane_id: str | None) -> CalibrationProfile | None:
    """Return the validated profile that applies to a lane, or None (no calibration)."""
    if not lane_id:
        return None
    for profile in CALIBRATION_PROFILES:
        if lane_id in profile.applies_to_lane_ids:
            return profile
    return None


def resolve_run_mode(argv, environ=None) -> dict:
    """Decide whether the junction mode may start.

    junction_test needs the mode argument AND the authorisation variable. It is mutually
    exclusive with road_only_test and navigation_guidance, because the three drive paths are
    distinct; a combination would make the source of the executed path ambiguous.
    """
    args = list(argv)
    environ = os.environ if environ is None else environ
    junction = MODE_ARGUMENT in args
    road_only = "road_only_test" in args
    navigation = "navigation_guidance" in args
    error = None
    if junction and environ.get(AUTHORISATION_ENV) != AUTHORISATION_VALUE:
        error = f"{MODE_ARGUMENT} needs {AUTHORISATION_ENV}=1 and the mode argument"
    elif junction and road_only:
        error = "junction_test and road_only_test are mutually exclusive"
    elif junction and navigation:
        error = "junction_test and navigation_guidance are mutually exclusive"
    return {
        "junction": junction,
        "road_only": road_only,
        "navigation_enabled": navigation and not junction and not road_only,
        "error": error,
    }


def planner_options(policy: object) -> dict:
    """BasicPlanner keyword arguments for the junction mode.

    The planner keeps the accepted road-only visual validation, stop curve and no-fallback
    rules (road_only_vision=True), and is given the explicit junction policy. The route-end
    boundary replaces the straight-lane test-end boundary; both can only lower a target.
    """
    return {
        "road_only_vision": True,
        "road_only_max_age_s": VISION_MAX_AGE_S,
        "road_only_stop_decel_mps2": COMFORT_DECEL_MPS2,
        "road_only_stop_margin_m": STOP_MARGIN_M,
        "road_only_control_delay_s": CONTROL_DELAY_S,
        "road_only_min_forward_m": VISION_MIN_FORWARD_M,
        "road_only_max_step_m": VISION_MAX_STEP_M,
        "road_only_boundary_cap_fn": policy.boundary_cap,
        "junction_path_policy": policy,
    }


def route_spec(route_id: str) -> RouteSpec:
    """Return a catalogue route; an unknown id is refused, never defaulted."""
    spec = ROUTES.get(route_id)
    if spec is None:
        raise ValueError(f"unknown junction route {route_id!r}; known: {sorted(ROUTES)}")
    return spec


def connector_speed_cap_mps(radius_m: float | None) -> float:
    """Conservative speed from the connector's real radius, capped at the road ceiling.

    A connector with no measurable curvature (a straight) is limited only by the road cap.
    """
    if radius_m is None or not math.isfinite(radius_m) or radius_m <= 0.0:
        return ROAD_SPEED_CAP_MPS
    return max(TRAVERSE_MIN_SPEED_MPS,
               min(ROAD_SPEED_CAP_MPS,
                   math.sqrt(CONNECTOR_LATERAL_ACCEL_MPS2 * float(radius_m))))


def approach_speed_cap_mps(distance_to_entry_m: float, entry_speed_mps: float) -> float:
    """Largest speed from which the entry speed is reachable at the handover boundary.

    distance_to_entry_m is measured to the handover point (the connector entry minus
    HANDOVER_LEAD_M). The vehicle may never exceed the road cap, and the result can only fall
    as the junction gets closer.
    """
    distance = max(float(distance_to_entry_m), 0.0)
    entry = max(min(float(entry_speed_mps), ROAD_SPEED_CAP_MPS), TRAVERSE_MIN_SPEED_MPS)
    allowed = math.sqrt(entry * entry + 2.0 * COMFORT_DECEL_MPS2 * distance)
    return min(ROAD_SPEED_CAP_MPS, allowed)


def speed_cap_for_front_remaining(front_remaining_m: float, *,
                                 ceiling_mps: float | None = ROAD_SPEED_CAP_MPS) -> float:
    """Largest speed that can stop with the front STOP_MARGIN_M before the route end.

    Mirrors road_only_config.speed_cap_for_front_remaining; the front offset must already be
    applied once by the caller.

    The returned value is a *stopping* bound, not a road limit.  With the default
    `ceiling_mps` it is additionally clamped to the frozen test ceiling, which is what the
    accepted junction / low-speed runs recorded.  Passing `ceiling_mps=None` removes that clamp:
    far from the route end the curve is then large and the target is decided by the road limit
    (a recognised speed-limit sign), curvature, obstacles, signals and the usable visual length.
    The clamp is never a way to raise a target; it can only lower this bound.
    """
    budget = float(front_remaining_m) - STOP_MARGIN_M
    if budget <= 0.0:
        return 0.0
    a = COMFORT_DECEL_MPS2
    d = CONTROL_DELAY_S
    v = math.sqrt((a * d) ** 2 + 2.0 * a * budget) - a * d
    if ceiling_mps is None:
        return max(0.0, min(v, ABSOLUTE_SPEED_CEILING_MPS))
    return max(0.0, min(v, float(ceiling_mps)))


def stop_distance_m(speed_mps: float) -> float:
    """Reference-point distance needed to stop STOP_MARGIN_M before the route end."""
    if not math.isfinite(speed_mps) or speed_mps < 0.0:
        raise ValueError("speed must be finite and non-negative")
    return (speed_mps * CONTROL_DELAY_S
            + speed_mps * speed_mps / (2.0 * COMFORT_DECEL_MPS2)
            + FRONT_EXTENT_M
            + STOP_MARGIN_M)
