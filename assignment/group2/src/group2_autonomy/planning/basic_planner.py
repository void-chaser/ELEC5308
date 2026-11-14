"""Basic local path-planning baseline."""

from __future__ import annotations

import itertools
import math
from collections import deque
from collections.abc import Callable
from dataclasses import replace
from typing import ClassVar

import numpy as np

from group2_autonomy.core import (
    Detection,
    LaneResult,
    NavigationGoal,
    PerceptionResult,
    PlannedPath,
    Point2D,
    VehicleState,
)

from .lane_change import LaneChangePlanner, TargetLaneObservation

#: Why a detection counted as an overlap of the planned path. Diagnostic only:
#: the speed rules read the boolean, never the reason.
#:
#: * corridor_confirmed -- the producer already applied the corridor rule (the
#:   range obstacles do, with a point-to-polyline test over the extended path);
#: * path_projection -- this planner projected the detection onto the path
#:   (for a degenerate path, onto the ego-heading fallback line);
#: * path_projection_extended -- the detection is past the path end, so this
#:   planner projected it onto the tangent extension the range channel uses
#:   (slow distance + front overhang along the last segment); a detection
#:   outside that extended corridor is not an overlap;
#: * lane_filter -- no planned path this cycle, so the lane-boundary rule (or a
#:   producer-supplied hazard subset) decided;
#: * fail_closed_* -- the cycle could not project the detection and kept it:
#:   no lateral bounds or distance, a degenerate path that cannot place it, a
#:   distance behind the path start, or a distance past the end of the path
#:   and of its tangent extension.
OVERLAP_REASON_CORRIDOR_CONFIRMED = "corridor_confirmed"
OVERLAP_REASON_PATH_PROJECTION = "path_projection"
OVERLAP_REASON_PATH_PROJECTION_EXTENDED = "path_projection_extended"
OVERLAP_REASON_LANE_FILTER = "lane_filter"
OVERLAP_REASON_NO_BOUNDS = "fail_closed_no_bounds"
OVERLAP_REASON_SHORT_PATH = "fail_closed_short_path"
OVERLAP_REASON_BEYOND_PATH_END = "fail_closed_beyond_path_end"

#: Every fail-closed reason starts with this, so "how many overlaps were
#: undecidable from the path geometry" is a prefix count.
FAIL_CLOSED_REASON_PREFIX = "fail_closed"

#: How long a stopped obstacle / signal observation may be reused as evidence
#: that the hold is a *legal traffic wait* rather than a lost sensor channel.
#: The junction mode pauses only its driving-phase clock on such a hold; it never
#: pauses the visual-reacquire bound. These are evidence windows, not a
#: permission to drive: releasing a stop is decided by the normal rules above.
OBSTACLE_HOLD_EVIDENCE_S = 0.5
TRAFFIC_HOLD_EVIDENCE_S = 1.0

#: A detection this close to the end of a short visual path explains the short
#: extent as occlusion by a road user. Used only by the road-only vision path.
SHORT_PATH_OBSTACLE_WINDOW_M = 8.0
#: How long that explanation survives a detection dropout. A single missed frame
#: must not turn the same obstacle stop into a vision-loss stop; beyond this the
#: short path is not accepted and the fail-closed stop applies.
SHORT_PATH_OBSTACLE_MEMORY_S = 0.5
#: A controlled stop that ends this close to the obstacle rule's own stop
#: distance is attributed to the obstacle. The last few centimetres can be taken
#: by the fail-closed vision-loss curve when the corridor model collapses at the
#: object; the physical cause is still the object, and the trace records which
#: mechanism actually produced the zero.
OBSTACLE_STOP_ATTRIBUTION_M = 0.5


def _finite_or_none(value):
    """Return value as a float when it is a finite number, else None."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(float(value)) else None


class BasicPlanner:
    """Lane-based local planner with speed-aware target selection.

    All speed values at the planner boundary are expressed in metres per second.

    Traffic-sign states are interpreted as km/h and converted internally.

    ``PerceptionResult.traffic_conditions`` is an upstream perception contract:

    entries supplied to the planner must already have passed the perception

    module's confidence filtering. The planner therefore acts on every supplied

    traffic condition and does not reinterpret detector confidence scores.

    """

    MAX_CRUISE_SPEED_MPS = 25.0

    #: Evidence required before a *higher* speed limit replaces a confirmed one.
    #: The classifier can call the same 60 km/h sign 80 km/h for seconds at a time;
    #: "the same wrong answer for long enough" is not proof, so a raise also needs
    #: one physical sign (tracker identity) that never produced a competing supported
    #: label and that was read at that value over a real distance interval.
    SPEED_LIMIT_RAISE_MIN_CONFIDENCE = 0.80
    SPEED_LIMIT_RAISE_MIN_SPAN_M = 4.0
    #: A raise is applied only after the sign has left the camera for this long, so the
    #: decision uses the sign's complete observation history.  A sign that flipped
    #: between two limits anywhere in that history is ambiguous and cannot raise.
    #: This is not a longer timer: the evidence set is closed before the decision.
    SPEED_LIMIT_RAISE_SETTLE_S = 1.0
    #: How long a sign's evidence is remembered after its last fresh observation.
    SPEED_LIMIT_TRACK_MEMORY_S = 30.0
    #: Interpreted km/h classes, used when a settled sign is turned into a target.
    SPEED_LIMIT_VALUES_MPS: ClassVar[dict[str, float]] = {
        "30": 30.0 / 3.6, "50": 50.0 / 3.6, "60": 60.0 / 3.6, "80": 80.0 / 3.6}


    DEFAULT_MAX_LATERAL_ACCELERATION_MPS2 = 3.2
    RED_LIGHT_REOBSERVATION_TOLERANCE_M = 0.5
    # Front-bumper passage past a *map-supplied stop line* is the only
    # geometric release.  The cached world anchor is distance-derived and may
    # drift, so an anchor-only passage never releases a latched red.  The
    # stop line must belong to the same map-verified current-approach identity
    # and must agree with the cached anchor within the reobservation tolerance.
    RED_LIGHT_PAST_STOP_MARGIN_M = 0.05
    # The 1280x720 D2 Webots run has a stable ~2.1 m discrepancy
    # between the initial ambiguity-constrained RED world anchor and the
    # later independently map-verified GREEN stop line. The previous 2.0 m
    # gate left a genuine green latched indefinitely. Only a matching
    # current-approach candidate ID can use this bounded recovery margin.
    CANDIDATE_GREEN_ANCHOR_TOLERANCE_M = 2.5

    # Geometric constants of the documented lane-change exit policy. The
    # divider is half of the 3.5 m lane spacing from the source lane centre;
    # the body half width comes from the 1.73 m BmwX5 collision-box union.
    LANE_CHANGE_DIVIDER_OFFSET_M = 1.75
    VEHICLE_HALF_WIDTH_M = 0.865
    LANE_CHANGE_ABORT_MARGIN_M = 0.30

    def __init__(
        self,
        cruise_speed_mps: float = 10.0,
        minimum_speed_mps: float = 1.5,
        fallback_speed_mps: float = 0.0,
        min_lane_confidence: float = 0.3,
        stop_distance_m: float = 5.0,
        slow_distance_m: float = 10.0,
        stop_sign_slow_distance_m: float | None = None,
        stop_sign_confirmation_s: float = 0.0,
        obstacle_lane_margin_m: float = 0.35,
        stop_hysteresis_m: float = 1.0,
        max_obstacle_missed_frames: int = 1,
        fallback_distance_m: float = 10.0,
        waypoint_spacing_m: float = 1.0,
        smoothing_window: int = 3,
        lane_outlier_residual_ratio: float = 0.5,
        max_lateral_acceleration_mps2: float = DEFAULT_MAX_LATERAL_ACCELERATION_MPS2,
        radius_speed_floor_mps: float = 0.0,
        speed_limit_increase_confirmation_s: float = 0.0,
        prefer_navigation_route: bool = False,
        traffic_comfort_deceleration_mps2: float = 2.5,
        traffic_stop_buffer_m: float = 1.0,
        yellow_dilemma_zone_enabled: bool = False,
        yellow_go_max_bumper_gap_m: float = 4.0,
        yellow_go_max_time_to_line_s: float = 0.5,
        pedestrian_crossing_speed_mps: float = 3.0,
        traffic_light_persistence_s: float = 2.0,
        max_perception_age_s: float | None = None,
        lane_change_hold_max_s: float = 3.0,
        lane_change_recovery_cycles: int = 3,
        lane_change_exit_speed_mps: float = 2.0,
        lane_change_return_max_s: float = 10.0,
        lane_change_return_min_gap_m: float = 8.0,
        front_overhang_m: float = 0.0,
        lidar_only_half_width_m: float | None = None,
        obstacle_envelope_decel_mps2: float | None = None,
        degraded_path_speed_cap_mps: float | None = None,
        road_only_vision: bool = False,
        road_only_stop_decel_mps2: float = 1.5,
        road_only_stop_margin_m: float = 2.0,
        road_only_max_age_s: float = 0.2,
        road_only_min_points: int = 3,
        road_only_min_forward_m: float = 10.0,
        road_only_max_step_m: float = 0.5,
        road_only_control_delay_s: float = 0.3,
        road_only_recover_frames: int = 3,
        road_only_recover_hold_s: float = 0.5,
        road_only_pose_history_s: float = 1.0,
        road_only_boundary_cap_fn: Callable[[VehicleState, float], dict] | None = None,
        junction_path_policy: object | None = None,
        parking_obstacle_admission: object | None = None,
    ) -> None:
        """Initialise the planner."""

        if (
            not math.isfinite(cruise_speed_mps)
            or cruise_speed_mps < 0
            or cruise_speed_mps > self.MAX_CRUISE_SPEED_MPS
        ):
            raise ValueError(
                f"cruise_speed_mps must be finite and between 0 and {self.MAX_CRUISE_SPEED_MPS} m/s"
            )

        if minimum_speed_mps < 0:
            raise ValueError("minimum_speed_mps must be non-negative")

        if minimum_speed_mps > cruise_speed_mps:
            raise ValueError("minimum_speed_mps must not exceed cruise_speed_mps")

        if fallback_speed_mps < 0:
            raise ValueError("fallback_speed_mps must be non-negative")

        if fallback_speed_mps > cruise_speed_mps:
            raise ValueError("fallback_speed_mps must not exceed cruise_speed_mps")

        if not 0.0 <= min_lane_confidence <= 1.0:
            raise ValueError("min_lane_confidence must be between 0 and 1")

        if stop_distance_m < 0:
            raise ValueError("stop_distance_m must be non-negative")

        if slow_distance_m <= stop_distance_m:
            raise ValueError("slow_distance_m must be greater than stop_distance_m")

        if stop_sign_slow_distance_m is None:
            stop_sign_slow_distance_m = slow_distance_m

        if (
            not math.isfinite(stop_sign_slow_distance_m)
            or stop_sign_slow_distance_m <= stop_distance_m
        ):
            raise ValueError(
                "stop_sign_slow_distance_m must be finite and greater than stop_distance_m"
            )

        if not math.isfinite(stop_sign_confirmation_s) or stop_sign_confirmation_s < 0:
            raise ValueError("stop_sign_confirmation_s must be finite and non-negative")

        if not math.isfinite(obstacle_lane_margin_m) or obstacle_lane_margin_m < 0:
            raise ValueError("obstacle_lane_margin_m must be finite and non-negative")

        if not math.isfinite(stop_hysteresis_m) or stop_hysteresis_m < 0:
            raise ValueError("stop_hysteresis_m must be finite and non-negative")

        if (
            isinstance(max_obstacle_missed_frames, bool)
            or not isinstance(max_obstacle_missed_frames, int)
            or max_obstacle_missed_frames < 0
        ):
            raise ValueError("max_obstacle_missed_frames must be a non-negative integer")

        if fallback_distance_m <= 0:
            raise ValueError("fallback_distance_m must be positive")

        if waypoint_spacing_m <= 0:
            raise ValueError("waypoint_spacing_m must be positive")

        if smoothing_window < 1:
            raise ValueError("smoothing_window must be at least 1")

        if not math.isfinite(lane_outlier_residual_ratio) or lane_outlier_residual_ratio <= 0:
            raise ValueError("lane_outlier_residual_ratio must be finite and positive")

        if not math.isfinite(max_lateral_acceleration_mps2) or max_lateral_acceleration_mps2 <= 0:
            raise ValueError("max_lateral_acceleration_mps2 must be finite and positive")

        if (
            not math.isfinite(radius_speed_floor_mps)
            or radius_speed_floor_mps < 0
            or radius_speed_floor_mps > cruise_speed_mps
        ):
            raise ValueError(
                "radius_speed_floor_mps must be finite, non-negative, "
                "and not exceed cruise_speed_mps"
            )

        if (
            not math.isfinite(speed_limit_increase_confirmation_s)
            or speed_limit_increase_confirmation_s < 0
        ):
            raise ValueError("speed_limit_increase_confirmation_s must be finite and non-negative")

        if not isinstance(yellow_dilemma_zone_enabled, bool):
            raise TypeError("yellow_dilemma_zone_enabled must be bool")
        if (
            not math.isfinite(yellow_go_max_bumper_gap_m)
            or yellow_go_max_bumper_gap_m <= 0.0
        ):
            raise ValueError("yellow_go_max_bumper_gap_m must be positive and finite")
        if (
            not math.isfinite(yellow_go_max_time_to_line_s)
            or yellow_go_max_time_to_line_s <= 0.0
        ):
            raise ValueError("yellow_go_max_time_to_line_s must be positive and finite")
        if not math.isfinite(traffic_stop_buffer_m) or traffic_stop_buffer_m < 1.0:
            raise ValueError("traffic_stop_buffer_m must be finite and >= 1.0")
        if traffic_comfort_deceleration_mps2 <= 0 or not math.isfinite(
            traffic_comfort_deceleration_mps2
        ):
            raise ValueError("traffic_comfort_deceleration_mps2 must be positive")

        if pedestrian_crossing_speed_mps < 0 or not math.isfinite(pedestrian_crossing_speed_mps):
            raise ValueError("pedestrian_crossing_speed_mps must be non-negative")

        if not math.isfinite(traffic_light_persistence_s) or traffic_light_persistence_s < 0:
            raise ValueError("traffic_light_persistence_s must be finite and non-negative")

        if max_perception_age_s is not None and (
            not math.isfinite(max_perception_age_s) or max_perception_age_s < 0.0
        ):
            raise ValueError("max_perception_age_s must be finite and non-negative")

        if not math.isfinite(lane_change_hold_max_s) or lane_change_hold_max_s <= 0.0:
            raise ValueError("lane_change_hold_max_s must be finite and positive")

        if (isinstance(lane_change_recovery_cycles, bool)
                or not isinstance(lane_change_recovery_cycles, int)
                or lane_change_recovery_cycles < 1):
            raise ValueError("lane_change_recovery_cycles must be a positive integer")

        if (not math.isfinite(lane_change_exit_speed_mps)
                or lane_change_exit_speed_mps <= 0.0):
            raise ValueError("lane_change_exit_speed_mps must be finite and positive")

        if (not math.isfinite(lane_change_return_max_s)
                or lane_change_return_max_s <= 0.0):
            raise ValueError("lane_change_return_max_s must be finite and positive")

        if (not math.isfinite(lane_change_return_min_gap_m)
                or lane_change_return_min_gap_m <= 0.0):
            raise ValueError("lane_change_return_min_gap_m must be finite and positive")

        if not math.isfinite(front_overhang_m) or front_overhang_m < 0.0:
            raise ValueError("front_overhang_m must be a non-negative finite value")

        if lidar_only_half_width_m is not None and (
            not math.isfinite(lidar_only_half_width_m)
            or not 0.0 < lidar_only_half_width_m <= 1.75 + obstacle_lane_margin_m
        ):
            raise ValueError(
                "lidar_only_half_width_m must be positive and within the lane corridor"
            )

        if obstacle_envelope_decel_mps2 is not None and (
            not math.isfinite(obstacle_envelope_decel_mps2)
            or obstacle_envelope_decel_mps2 <= 0.0
        ):
            raise ValueError(
                "obstacle_envelope_decel_mps2 must be finite and positive when set"
            )

        if degraded_path_speed_cap_mps is not None and (
            isinstance(degraded_path_speed_cap_mps, bool)
            or not math.isfinite(degraded_path_speed_cap_mps)
            or degraded_path_speed_cap_mps <= 0.0
        ):
            raise ValueError(
                "degraded_path_speed_cap_mps must be finite and positive when set"
            )

        self.obstacle_envelope_decel_mps2 = (
            None if obstacle_envelope_decel_mps2 is None
            else float(obstacle_envelope_decel_mps2)
        )

        # Optional cap for a cycle whose plan degenerated (fewer than two
        # waypoints). None keeps the previous behaviour: no cap at all.
        self.degraded_path_speed_cap_mps = (
            None if degraded_path_speed_cap_mps is None
            else float(degraded_path_speed_cap_mps)
        )

        # Road-only vision validation (explicit opt-in). When enabled the planner
        # follows only the ego-corridor centreline, never navigation waypoints or
        # the synthetic straight-line fallback, and brakes to a stop when that
        # centreline is unavailable. Disabled by default: legacy behaviour unchanged.
        if not isinstance(road_only_vision, bool):
            raise TypeError('road_only_vision must be a bool')
        if (
            not math.isfinite(road_only_stop_decel_mps2)
            or road_only_stop_decel_mps2 <= 0.0
        ):
            raise ValueError('road_only_stop_decel_mps2 must be finite and positive')
        if not math.isfinite(road_only_stop_margin_m) or road_only_stop_margin_m < 0.0:
            raise ValueError('road_only_stop_margin_m must be finite and non-negative')
        self.road_only_vision = road_only_vision
        self.road_only_stop_decel_mps2 = float(road_only_stop_decel_mps2)
        self.road_only_stop_margin_m = float(road_only_stop_margin_m)
        if not math.isfinite(road_only_max_age_s) or road_only_max_age_s <= 0.0:
            raise ValueError('road_only_max_age_s must be finite and positive')
        if isinstance(road_only_min_points, bool) or road_only_min_points < 2:
            raise ValueError('road_only_min_points must be an integer of at least 2')
        if not math.isfinite(road_only_min_forward_m) or road_only_min_forward_m <= 0.0:
            raise ValueError('road_only_min_forward_m must be finite and positive')
        if not math.isfinite(road_only_max_step_m) or road_only_max_step_m <= 0.0:
            raise ValueError('road_only_max_step_m must be finite and positive')
        if not math.isfinite(road_only_control_delay_s) or road_only_control_delay_s < 0.0:
            raise ValueError('road_only_control_delay_s must be finite and non-negative')
        if isinstance(road_only_recover_frames, bool) or road_only_recover_frames < 1:
            raise ValueError('road_only_recover_frames must be an integer of at least 1')
        if not math.isfinite(road_only_recover_hold_s) or road_only_recover_hold_s < 0.0:
            raise ValueError('road_only_recover_hold_s must be finite and non-negative')
        self.road_only_max_age_s = float(road_only_max_age_s)
        self.road_only_min_points = int(road_only_min_points)
        self.road_only_min_forward_m = float(road_only_min_forward_m)
        self.road_only_max_step_m = float(road_only_max_step_m)
        self.road_only_control_delay_s = float(road_only_control_delay_s)
        self.road_only_recover_frames = int(road_only_recover_frames)
        self.road_only_recover_hold_s = float(road_only_recover_hold_s)
        if not math.isfinite(road_only_pose_history_s) or road_only_pose_history_s <= 0.0:
            raise ValueError('road_only_pose_history_s must be finite and positive')
        # Bounded history of (time, x, y, heading) so a perception result can be
        # anchored to the vehicle pose at its own observation time. The window is
        # 5x the allowed perception age (0.2 s), which covers capture latency plus
        # alignment margin; at a 10 Hz control rate it holds about 10 samples.
        self.road_only_pose_history_s = float(road_only_pose_history_s)
        # Road-only test-end boundary (explicit opt-in). The demo supplies the callback;
        # the planner applies its cap to its own target and returns that path, so the
        # controller computes once from the target the log reports. None keeps the
        # previous behaviour: no boundary, legacy unchanged.
        if road_only_boundary_cap_fn is not None and not callable(road_only_boundary_cap_fn):
            raise TypeError('road_only_boundary_cap_fn must be callable or None')
        if road_only_boundary_cap_fn is not None and not road_only_vision:
            raise ValueError('road_only_boundary_cap_fn requires road_only_vision')
        self.road_only_boundary_cap_fn = road_only_boundary_cap_fn
        # Explicit junction policy (Issue #49 item 4). It is a decision object owned by the
        # caller: it receives the validated visual path and returns ONE executed path and its
        # source, so a map connector is never disguised as a LaneResult. None keeps the
        # accepted road-only baseline unchanged.
        if junction_path_policy is not None:
            if not road_only_vision:
                raise ValueError('junction_path_policy requires road_only_vision')
            if (not callable(getattr(junction_path_policy, 'update', None))
                    or not callable(getattr(junction_path_policy, 'boundary_cap', None))):
                raise TypeError('junction_path_policy must provide update() and boundary_cap()')
        self.junction_path_policy = junction_path_policy
        if parking_obstacle_admission is not None and not callable(
                parking_obstacle_admission):
            raise TypeError('parking_obstacle_admission must be callable')
        # Optional bounded-parking hook: it may only admit a detection when the
        # actual swept body of this cycle's executed path keeps the declared
        # clearance from an authored static vehicle.  None keeps every accepted
        # road/junction behaviour byte-identical.
        self.parking_obstacle_admission = parking_obstacle_admission
        self.last_junction_decision = None
        self._active_stop_margin_m = self.road_only_stop_margin_m if road_only_vision else None
        self._road_only_pose_history: deque = deque()
        # Anchored observation: the fixed world centreline and the identity of the
        # observation it came from. A reused frame never replaces this anchor.
        self._road_only_anchor_stamp: float | None = None
        # Startup waits for a stable valid centreline before moving.
        self._road_only_lost = True
        self._road_only_streak = 0
        self._road_only_streak_start_s: float | None = None
        self.last_path_source = 'none'
        self.last_road_only_stop: dict | None = None
        # Diagnostic only: planner target, boundary cap, final target and the reason for
        # the last road-only cycle. The final target is the one in the returned PlannedPath.
        self.last_road_only_boundary: dict = {}
        # Last valid ego-corridor centreline, kept in world coordinates so that a
        # road-only vision loss can brake along the same geometry (not a map path).
        self._road_only_last_valid_world: tuple[Point2D, ...] | None = None

        self.max_perception_age_s = (
            None if max_perception_age_s is None else float(max_perception_age_s)
        )
        self.last_perception_age_s: float | None = None
        # Diagnostic only: which rule produced the last speed target.
        self.last_speed_limit_sources: dict = {}
        self.last_obstacle_nearest: dict | None = None
        # Diagnostic only: how many overlapping detections this cycle could not
        # decide from the path geometry (see OVERLAP_REASON_* above).
        self.last_fail_closed_overlap_count = 0

        self.traffic_light_persistence_s = traffic_light_persistence_s
        self._red_light_world_position: Point2D | None = None
        self._red_light_heading: float | None = None
        self._red_light_last_seen_s: float | None = None
        self._red_light_last_distance_m: float | None = None
        self._red_light_signal_track_id: int | None = None
        self._red_light_map_verified = False
        self._red_light_candidate_id: int | None = None
        # World point of the map stop line bound to the same verified identity
        # as the cached anchor.  None means identity and/or geometry is not
        # available, so geometric passage must not release the red.
        self._red_light_map_stop_line_position: Point2D | None = None
        self.last_red_light_release: dict | None = None
        # Diagnostic only: why an anchor-past passage was held instead of
        # released (unverified anchor or a map line still ahead).
        self.last_red_light_hold: dict | None = None
        # Diagnostic only: a red/yellow observation whose verified map stop
        # line is already behind the front bumper. It cannot govern a new
        # approach and must not re-latch the vehicle inside the junction.
        self.last_red_light_ignored: dict | None = None
        # Identityless red recovery requires sustained, independently mapped
        # current-approach GREEN after coming to a near stop.
        self._identityless_green_site_id: int | None = None
        self._identityless_green_since_s: float | None = None
        self._identityless_green_observations = 0
        self._identityless_green_last_seen_s: float | None = None

        self.lane_change_hold_max_s = float(lane_change_hold_max_s)
        self.lane_change_recovery_cycles = int(lane_change_recovery_cycles)
        self.lane_change_exit_speed_mps = float(lane_change_exit_speed_mps)
        self.lane_change_return_max_s = float(lane_change_return_max_s)
        self.lane_change_planner = LaneChangePlanner(
            minimum_return_gap_m=lane_change_return_min_gap_m,
        )

        # A lane change is anchored in the world frame at initiation, so it

        # does not restart at the ego position on each planning cycle.

        self._lane_change_world_path: tuple[Point2D, ...] | None = None

        self._lane_change_target_world: Point2D | None = None

        self._lane_change_start_position: Point2D | None = None

        self._lane_change_start_heading: float | None = None

        self._lane_change_offset_m: float | None = None

        self._lane_change_request_latched = False

        self._active_lane_change_identity: tuple[int, str] | None = None

        self._last_lane_change_request_identity: tuple[int, str] | None = None

        self.completed_lane_change_identity: tuple[int, str] | None = None

        # Aborted edge identity, for the trace and the analyzer. Abort never
        # reports completion; the navigation route keeps the edge unfinished.
        self.aborted_lane_change_identity: tuple[int, str] | None = None

        # Evidence-loss lifecycle. The frozen world path is never replaced
        # while holding; the hold deadline only decides how the manoeuvre ends.
        self.lane_change_phase = "IDLE"
        self.last_plan_time_s: float | None = None
        self._lane_change_hold_started_s: float | None = None
        self._lane_change_hold_reason: str | None = None
        self._lane_change_recovery_count = 0
        self._lane_change_recovery_frame_id: int | None = None
        self._lane_change_exit_decision: str | None = None
        self._lane_change_length_m: float | None = None
        self._lane_change_return_started_s: float | None = None

        self.lane_change_state = "IDLE"

        self.prefer_navigation_route = prefer_navigation_route

        self.traffic_comfort_deceleration_mps2 = traffic_comfort_deceleration_mps2
        self.traffic_stop_buffer_m = float(traffic_stop_buffer_m)
        self.yellow_dilemma_zone_enabled = yellow_dilemma_zone_enabled
        self.yellow_go_max_bumper_gap_m = float(yellow_go_max_bumper_gap_m)
        self.yellow_go_max_time_to_line_s = float(yellow_go_max_time_to_line_s)
        self.last_yellow_dilemma_go_distance_m: float | None = None

        self.pedestrian_crossing_speed_mps = pedestrian_crossing_speed_mps

        self.cruise_speed_mps = cruise_speed_mps

        self.minimum_speed_mps = minimum_speed_mps

        self.fallback_speed_mps = fallback_speed_mps

        self.min_lane_confidence = min_lane_confidence

        self.stop_distance_m = stop_distance_m

        self.slow_distance_m = slow_distance_m

        self.stop_sign_slow_distance_m = stop_sign_slow_distance_m

        self.stop_sign_confirmation_s = stop_sign_confirmation_s

        self.obstacle_lane_margin_m = obstacle_lane_margin_m

        self.stop_hysteresis_m = stop_hysteresis_m

        self.max_obstacle_missed_frames = max_obstacle_missed_frames

        # Distance from the vehicle origin (rear axle) to the front bumper. The
        # obstacle stop / slow / hysteresis rules compare a clearance, i.e.
        # forward distance minus this overhang, never the raw forward distance.
        # Zero keeps every pre-#29 behaviour bit-identical.
        self.front_overhang_m = float(front_overhang_m)
        # Built on first use: the planner must stay importable (and the docs
        # build must stay runnable) without the perception package's optional
        # vision dependencies.
        self._range_obstacle_extractor = None
        self._obstacle_lane_margin_m = obstacle_lane_margin_m
        self._lidar_only_half_width_m = lidar_only_half_width_m
        self._slow_distance_m = slow_distance_m
        # Diagnostic only: what the last range-scan fusion saw.
        self.last_range_fusion: dict | None = None

        self.fallback_distance_m = fallback_distance_m

        self.waypoint_spacing_m = waypoint_spacing_m

        self.smoothing_window = smoothing_window

        self.lane_outlier_residual_ratio = lane_outlier_residual_ratio

        self.max_lateral_acceleration_mps2 = max_lateral_acceleration_mps2

        self.radius_speed_floor_mps = radius_speed_floor_mps

        self.speed_limit_increase_confirmation_s = speed_limit_increase_confirmation_s

        # Obstacle-stop state is retained briefly across missed detections.

        self._obstacle_stop_active = False

        self._obstacle_missed_frames = 0

        # Observation time of the most recent fresh in-path obstacle, so a hold that
        # survives a short detection dropout is still recognisable as a legal wait
        # instead of looking like a permanently clear road.
        self._obstacle_last_fresh_stamp: float | None = None

        # A visual path whose forward extent ends on a fresh in-path obstacle is
        # short for a *known physical reason*, not because the lane model failed.
        # The obstacle rule below then owns the stop distance instead of the
        # vision-loss curve. False unless a fresh overlapping detection explains it.
        self._road_only_short_path_explained = False
        self._short_path_obstacle_explained_at: float | None = None

        # Read-only: which constraint currently commands zero speed, and whether its
        # evidence is recent enough to count as a legal traffic wait. The junction
        # mode pauses its driving-phase clock on this and never on a stale channel.
        self.last_hold: dict = {}

        # Remember the most recently detected speed limit.

        # The speed limit remains active after the sign leaves the camera view.

        self._active_speed_limit_mps: float | None = None

        self._pending_speed_limit_mps: float | None = None

        self._pending_speed_limit_since: float | None = None

        # This cycle's speed-limit observations, in detection order. Evidence only:
        # the confirmed limit above is what shapes a target.

        self._speed_limit_observations: list[dict] = []

        # Per-physical-sign evidence.  A raise must be supported by ONE sign whose
        # supported labels never disagreed and whose high-confidence observations
        # span a real distance interval; a sign that flips between two limits is
        # ambiguous and can only lower the limit.

        self._speed_limit_tracks: dict[int, dict] = {}

        #: When the confirmed limit last changed.  A settled sign older than this is
        #: stale evidence and cannot raise a limit that was lowered later.

        self._active_speed_limit_since_s: float | None = None

        # Once a nearby STOP sign requests a complete stop, keep that stop

        # latched until explicitly released by the mission or supervisory layer.

        self._stop_sign_stop_active = False

        self._tracked_stop_sign_distance_m: float | None = None

        self._pending_stop_sign_distance_m: float | None = None

        self._pending_stop_sign_since: float | None = None

        self._last_traffic_timestamp: float | None = None

    def _perception_is_stale(self, age_s: float) -> bool:
        """Return whether the perception result is too old to act on.

        A negative age means the perception timestamp is ahead of the vehicle
        state, which is an inconsistent clock rather than fresh data.
        """
        limit = self.max_perception_age_s
        if limit is None and self.road_only_vision:
            limit = self.road_only_max_age_s
        if limit is None:
            return False
        if not math.isfinite(age_s) or age_s < -0.02:
            return True
        return age_s > limit

    def release_stop_sign_stop(self) -> None:
        """Release a STOP-sign stop latched by the planner.

        Detection loss does not release a latched STOP automatically. The mission

        or supervisory layer must call this method when it is safe to continue.

        Releasing the STOP does not clear the remembered speed limit.

        """

        self._stop_sign_stop_active = False

        self._tracked_stop_sign_distance_m = None

        self._clear_pending_stop_sign()

    def plan(
        self,
        vehicle_state: VehicleState,
        perception: PerceptionResult,
        goal: NavigationGoal | None = None,
        lane_change_observation: TargetLaneObservation | None = None,
        *,
        observation_denial: str | None = None,
    ) -> PlannedPath:
        """Generate a local path and target speed.

        ``observation_denial`` carries the consumer's rejection reason for a lane
        change sample it decided not to hand over, so a hold opened by that
        rejection reports the real cause instead of ``observation_missing``.
        """

        self.completed_lane_change_identity = None
        self.last_plan_time_s = float(vehicle_state.timestamp)
        if self.junction_path_policy is not None:
            self.last_junction_decision = None
        self._record_pose(vehicle_state)

        # A reused perception result keeps its original observation time. Once
        # it is older than the consumer limit it must not authorize motion:
        # drop every observation and let the fail-closed stop below apply.
        perception_age_s = float(vehicle_state.timestamp) - float(perception.timestamp)
        self.last_perception_age_s = perception_age_s
        perception_is_stale = self._perception_is_stale(perception_age_s)
        effective_perception = (
            replace(
                perception,
                lane_result=None,
                detections=(),
                hazard_detections=None,
                traffic_conditions=(),
                stop_line_distance_m=None,
                is_fresh=False,
            )
            if perception_is_stale
            else perception
        )

        lane = effective_perception.lane_result

        has_reliable_lane = (
            lane is not None
            and bool(lane.centreline)
            and lane.confidence >= self.min_lane_confidence
        )

        raw_path = self._select_base_path(
            perception=effective_perception,
            goal=goal,
            vehicle_state=vehicle_state,
        )

        # A request must be withdrawn between manoeuvres to prevent repeated

        # changes when an upstream request remains asserted.

        if lane_change_observation is None and self.lane_change_state == "IDLE":
            self._lane_change_request_latched = False
        elif (self.lane_change_state == "IDLE" and self._lane_change_request_latched
              and lane_change_observation is not None
              and lane_change_observation.edge_key):
            incoming_identity = (lane_change_observation.route_epoch,
                                 lane_change_observation.edge_key)
            if incoming_identity != self._last_lane_change_request_identity:
                # A newly bound route edge is a new request. The previous
                # request remains latched only while that same identity stays
                # asserted, so adjacent route changes can execute in sequence.
                self._lane_change_request_latched = False

        lane_change_active = False
        # The bridge intentionally delivers completion feedback to navigation
        # one control tick *after* EXECUTING becomes IDLE. During that tick it
        # calls this planner without a navigation goal. Preserve a short,
        # target-lane-aligned continuation so we never hit the generic
        # 2 m/s fallback or an ego-attachment curvature spike.
        lane_change_completion_handoff = False
        completion_curve_reference: tuple[Point2D, ...] | None = None

        lane_change_hold = False

        if self.lane_change_state == "RETURNING":
            lane_change_active = True
            if self._lane_change_return_is_complete(vehicle_state):
                aborted = self._active_lane_change_identity
                self._clear_lane_change()
                self.aborted_lane_change_identity = aborted
                self._lane_change_exit_decision = "returned_to_source"
                lane_change_hold = True  # one braking cycle at the end
                raw_path = self._select_base_path(effective_perception, goal, vehicle_state=vehicle_state)
            elif self._lane_change_return_expired(vehicle_state):
                self._lane_change_exit_decision = "return_timeout_wait"
                lane_change_hold = True
                self.lane_change_phase = "RETURNING"
                raw_path = self._remaining_lane_change_path(vehicle_state)
            else:
                self.lane_change_phase = "RETURNING"
                raw_path = self._remaining_lane_change_path(vehicle_state)

        elif self.lane_change_state == "EXECUTING":
            # The path remains fixed in world coordinates throughout the

            # manoeuvre. Never restart it from the current vehicle position.

            if self._lane_change_is_complete(vehicle_state):
                self.completed_lane_change_identity = self._active_lane_change_identity
                # Generate one-cycle target-lane continuation BEFORE clearing
                # the frozen world geometry. Do not fetch a source-lane
                # fallback when the Advisor has not acknowledged completion.
                completion_path = self._lane_change_completion_path(vehicle_state)
                if completion_path is not None:
                    raw_path = completion_path
                    lane_change_completion_handoff = True
                    completion_curve_reference = self._lane_change_world_path
                self._clear_lane_change()

            else:
                raw_path = self._remaining_lane_change_path(vehicle_state)

                lane_change_active = True

                # Missing/unsafe clearance data does not silently authorize

                # further motion. Keep the trajectory but request zero speed.

                hold_reason = self._lane_change_hold_denial(
                    vehicle_state, lane_change_observation, observation_denial
                )
                lane_change_hold = self._update_lane_change_hold(
                    vehicle_state, lane_change_observation, hold_reason
                )
                if (self._lane_change_exit_decision
                        == "complete_under_truth_after_visual_timeout"):
                    # Re-evaluate the truth evidence every cycle: the
                    # completion is withdrawn as soon as it stops holding.
                    if self._lane_change_truth_only_target_safe(
                        vehicle_state, lane_change_observation
                    ):
                        lane_change_hold = False
                        self.lane_change_phase = "ACTIVE"
                    else:
                        self._lane_change_exit_decision = "wait_in_place"
                        lane_change_hold = True
                        self.lane_change_phase = "WAIT_IN_PLACE"
                elif (lane_change_hold
                      and self._lane_change_exit_decision is None):
                    decision = self._lane_change_deadline_exit(
                        vehicle_state, lane_change_observation
                    )
                    if decision == "return_to_source":
                        self._start_lane_change_return(vehicle_state)
                        raw_path = self._remaining_lane_change_path(vehicle_state)
                        lane_change_active = True
                        lane_change_hold = False
                    elif decision is not None:
                        self._lane_change_exit_decision = decision
                        if decision == "complete_under_truth_after_visual_timeout":
                            lane_change_hold = False
                            self.lane_change_phase = "ACTIVE"

        if (
            self.lane_change_state == "IDLE"
            and not self._lane_change_request_latched
            and lane_change_observation is not None
        ):
            candidate = self.lane_change_planner.plan(
                lane_change_observation,
                spacing_m=self.waypoint_spacing_m,
                current_time_s=float(vehicle_state.timestamp),
            )

            if candidate is not None and candidate.waypoints:
                self._start_lane_change(
                    vehicle_state, candidate.waypoints, lane_change_observation.lateral_offset_m,
                    lane_change_observation,
                )

                raw_path = self._remaining_lane_change_path(vehicle_state)

                lane_change_active = True

        # Only detected lane centrelines are eligible for perception-noise

        # despiking. Trusted navigation-goal waypoints are never passed through

        # this lane-specific filter.

        if (
            has_reliable_lane
            and not lane_change_active
            and self.last_path_source == 'ego_corridor'
            and not (self.prefer_navigation_route and goal is not None)
        ):
            cleaned_path = self._despike_lateral_waypoints(raw_path)

        else:
            cleaned_path = raw_path

        smoothed_path = self._smooth_path(cleaned_path)

        waypoints = self._resample_path(smoothed_path)

        target_speed = self.cruise_speed_mps

        has_navigation_goal = (
            (goal is not None and (bool(goal.waypoints) or goal.position is not None))
            or lane_change_completion_handoff
        )

        # In road-only mode the no-vision speed is decided by the stop branch
        # below from the real external caps. The generic fallback speed must not
        # pre-empt that stopping-distance curve.
        if (not has_reliable_lane and not has_navigation_goal
                and not lane_change_active and not self.road_only_vision):
            target_speed = self.fallback_speed_mps

        # Evaluate curvature on both the cleaned source geometry and the final

        # resampled path. This prevents smoothing/resampling from hiding a valid

        # sparse curve while still allowing lane outliers to be removed first.

        if (lane_change_completion_handoff
                and completion_curve_reference is not None):
            # At completion, the continuation is a straight extrapolation
            # of the frozen target lane. Do not impose a false radius cap
            # from the artificial ego-to-target-lane join; true traffic,
            # obstacle and route speed caps still apply normally.
            source_curve_speed = self._speed_from_path_curvature(
                completion_curve_reference
            )
            resampled_curve_speed = source_curve_speed
            curvature_reference = "lane_change_completion_world"
        elif lane_change_active and self._lane_change_world_path is not None:
            # The local execution path begins with the synthetic ego point
            # (0, 0), followed by the nearest surviving frozen waypoint.
            # If the car is even slightly offset from that waypoint, the
            # artificial joining segment can make a >30-degree angle with
            # the true smooth 25 m quintic lane-change trajectory. Taking
            # the maximum angle then sets curvature_mps=minimum_speed_mps
            # (1 m/s in Webots), producing an unnecessary full brake every
            # few frames. Curvature is invariant under rigid transforms:
            # measure the original, physically planned frozen world path
            # instead of the ego-to-waypoint attachment segment.
            #
            # This does NOT change steering geometry or suppress any traffic,
            # obstacle, lane-change hold, or navigation execution speed cap.
            source_curve_speed = self._speed_from_path_curvature(
                self._lane_change_world_path
            )
            resampled_curve_speed = source_curve_speed
            curvature_reference = "frozen_lane_change_world"
        else:
            # Preserve the existing two-geometry check for normal navigation
            # and perception-lane planning, including genuine tight turns.
            source_curve_speed = self._speed_from_path_curvature(cleaned_path)
            resampled_curve_speed = self._speed_from_path_curvature(waypoints)
            curvature_reference = "current_path"

        target_speed = min(
            target_speed,
            source_curve_speed,
            resampled_curve_speed,
        )

        # Reduce speed for nearby detected objects.

        # The camera obstacle rule follows the path this cycle actually executes. In
        # road-only / junction mode that path is the validated visual centreline, the
        # locked connector or the exit-lane continuation -- never the straight-ahead
        # lane boundaries and never a corridor selected by the presence of a
        # NavigationGoal. A turn therefore cannot filter a real turning-path obstacle
        # through the straight lane geometry, and an ordinary-road cycle with no
        # navigation goal is not treated as having no corridor.
        following_executed_path = (
            lane_change_active
            or lane_change_completion_handoff
            or (self.prefer_navigation_route and goal)
            or self.road_only_vision
        )
        obstacle_speed = self._speed_from_obstacles(
            effective_perception,
            waypoints if following_executed_path else None,
            # The range-scan corridor always uses the path of this cycle, even
            # when the camera detections above are filtered against the lane
            # boundaries instead. The two channels keep their own rules.
            corridor_path=waypoints,
        )

        target_speed = min(target_speed, obstacle_speed)

        # Apply traffic-sign behaviour.

        traffic_speed = self._speed_from_traffic_conditions(
            effective_perception,
            vehicle_state,
        )

        target_speed = min(target_speed, traffic_speed)

        # A path with fewer than two points cannot be planned or projected on
        # (the corridors fall back to the ego heading, see
        # _obstacle_overlaps_path and range_obstacles.fallback_corridor_path),
        # so a configured cap bounds the target while the plan is degraded.
        # The empty-path rule below still forces 0.0, and the cap only ever
        # lowers a non-zero target.
        degraded_path = len(waypoints) < 2
        if degraded_path and self.degraded_path_speed_cap_mps is not None:
            target_speed = min(target_speed, self.degraded_path_speed_cap_mps)

        # Read-only breakdown of which rule produced the final speed target.
        # Nothing in the planner reads this back.
        self.last_speed_limit_sources = {
            "cruise_mps": self.cruise_speed_mps,
            "curvature_mps": min(source_curve_speed, resampled_curve_speed),
            "curvature_reference": curvature_reference,
            "obstacles_mps": obstacle_speed,
            "traffic_mps": traffic_speed,
            "active_road_speed_limit_mps": self._active_speed_limit_mps,
            "active_road_speed_limit_kmh": (
                None if self._active_speed_limit_mps is None
                else round(self._active_speed_limit_mps * 3.6)
            ),
            "pending_speed_limit_mps": self._pending_speed_limit_mps,
            "pending_speed_limit_since_s": self._pending_speed_limit_since,
            "speed_limit_increase_confirmation_s": self.speed_limit_increase_confirmation_s,
            "speed_limit_observations": tuple(self._speed_limit_observations),
            "speed_limit_tracks": [
                {"track_id": track_id,
                 "labels": sorted(entry["labels"]),
                 "blocked": bool(entry["blocked"]),
                 "settled": bool(entry.get("settled")),
                 "spans_m": {label: [round(value[0], 2), round(value[1], 2)]
                             for label, value in entry["spans"].items()}}
                for track_id, entry in sorted(self._speed_limit_tracks.items())],
            "fallback_active": not has_reliable_lane and not has_navigation_goal
                               and not lane_change_active,
            "degraded_path": degraded_path,
            "degraded_path_cap_mps": self.degraded_path_speed_cap_mps,
            "lane_change_hold": bool(lane_change_hold),
            "lane_change_hold_reason": self.lane_change_hold_reason,
            "lane_change_phase": self.lane_change_phase,
            "lane_change_completion_handoff": lane_change_completion_handoff,
            "red_light_latched": self._red_light_world_position is not None,
            "red_light_signal_track_id": self._red_light_signal_track_id,
            "red_light_candidate_id": self._red_light_candidate_id,
            "identityless_green_observations": self._identityless_green_observations,
            "identityless_green_site_id": self._identityless_green_site_id,
            "red_light_map_verified": self._red_light_map_verified,
            "red_light_release": self.last_red_light_release,
            "red_light_hold": self.last_red_light_hold,
            "red_light_ignored": self.last_red_light_ignored,
            "yellow_dilemma_go_distance_m": self.last_yellow_dilemma_go_distance_m,
            "red_light_remaining_m": (
                None if self._red_light_world_position is None
                or self._red_light_heading is None
                else (
                    (self._red_light_world_position[0] - vehicle_state.position[0])
                    * math.cos(self._red_light_heading)
                    + (self._red_light_world_position[1] - vehicle_state.position[1])
                    * math.sin(self._red_light_heading)
                )
            ),
            "red_light_map_stop_line_position_m": (
                None if self._red_light_map_stop_line_position is None
                else [
                    round(self._red_light_map_stop_line_position[0], 3),
                    round(self._red_light_map_stop_line_position[1], 3),
                ]
            ),
            "red_light_map_stop_line_remaining_m": (
                None if self._red_light_map_stop_line_position is None
                or self._red_light_heading is None
                else (
                    (self._red_light_map_stop_line_position[0] - vehicle_state.position[0])
                    * math.cos(self._red_light_heading)
                    + (self._red_light_map_stop_line_position[1] - vehicle_state.position[1])
                    * math.sin(self._red_light_heading)
                    - self.front_overhang_m
                )
            ),
            "red_light_age_s": (
                None if self._red_light_last_seen_s is None
                else float(vehicle_state.timestamp) - self._red_light_last_seen_s
            ),
            "stop_sign_latched": self._stop_sign_stop_active,
            "perception_stale": bool(perception_is_stale),
            "detection_count": len(effective_perception.detections),
            "traffic_condition_count": len(effective_perception.traffic_conditions),
            "obstacle_nearest": self.last_obstacle_nearest,
            "fail_closed_overlap_count": self.last_fail_closed_overlap_count,
            # Range-scan fusion of this cycle: the nearest in-corridor cluster,
            # how many detections adopted range geometry, how many kept camera
            # geometry, and which source produced the nearest obstacle.
            "range_fusion": self.last_range_fusion,
        }

        self.last_hold = self._hold_state(
            effective_perception,
            now_s=float(vehicle_state.timestamp),
            obstacle_speed=obstacle_speed,
            traffic_speed=traffic_speed,
            perception_is_stale=perception_is_stale,
            lane_change_hold=lane_change_hold,
        )

        # The abort return and the truth-only completion both start from a
        # standstill next to live traffic, so they are speed limited.
        if self._lane_change_exit_decision in (
            "return_to_source",
            "complete_under_truth_after_visual_timeout",
        ):
            target_speed = min(target_speed, self.lane_change_exit_speed_mps)

        if self.road_only_vision and not perception_is_stale and not lane_change_active:
            # Road-only / junction: the stopping-distance curve is evaluated on the geometry
            # that is actually executed this cycle (validated visual centreline, the locked
            # connector, or the bounded exit-lane continuation), never on a path that is only
            # a suggestion. A stop request from the junction policy uses the same curve, except
            # an operator STOP, which is an emergency stop.
            junction = self.last_junction_decision
            if junction is not None and getattr(junction, "stop", False):
                stop_path = tuple(waypoints) if len(waypoints) >= 2 else ()
                if getattr(junction, "emergency", False):
                    stop_speed = 0.0
                else:
                    stop_speed = self._road_only_stop_curve(
                        stop_path, vehicle_state.speed_mps, target_speed,
                        lead_in_m=(math.hypot(*stop_path[0]) if stop_path else 0.0),
                        front_extent_m=(self.front_overhang_m
                                        if self.last_path_source == "ego_corridor"
                                        else 0.0))
                self.last_road_only_stop = {
                    "vision_valid": False,
                    "usable_forward_m": self._road_only_forward_length_m(stop_path),
                    "vision_target_mps": stop_speed,
                    "margin_m": self.road_only_stop_margin_m,
                    "decel_mps2": self.road_only_stop_decel_mps2,
                    "junction_stop_reason": getattr(junction, "stop_reason", None),
                }
                return self._finalise_road_only_target(
                    vehicle_state=vehicle_state,
                    waypoints=stop_path,
                    planner_target_mps=stop_speed,
                    timestamp=perception.timestamp,
                    emergency_stop=bool(getattr(junction, "emergency", False)),
                )
            if junction is not None and getattr(junction, "speed_cap_mps", None) is not None:
                target_speed = min(target_speed, float(junction.speed_cap_mps))
            vision_valid = self.last_path_source == "ego_corridor" and bool(waypoints)
            executed_map_geometry = (
                self.last_path_source in ("junction_connector", "junction_exit_lane",
                                          "parking_approach", "parking_trajectory")
                and bool(waypoints)
            )
            # A parking path ends at the bay reference point, not one front
            # extent before it.  The policy declares that contract explicitly;
            # an ordinary road/junction decision leaves it at None and keeps the
            # accepted front-margin behaviour.
            active_margin = self.road_only_stop_margin_m
            if junction is not None:
                declared = getattr(junction, "terminal_stop_margin_m", None)
                if declared is not None:
                    active_margin = float(declared)
            self._active_stop_margin_m = active_margin
            if vision_valid:
                # Normal cruise on the validated visual centreline.  That centreline only
                # previews the next 15-19 m, so a stopping-distance envelope over its length
                # is not a road-speed limit: it held a 50 km/h road at about 6 m/s.  The
                # visual length therefore does not cap the cruise target; the confirmed sign
                # limit / cruise, curvature, obstacles, signals, STOP, the junction action and
                # the route-end boundary all still bind through target_speed and the boundary
                # below.  A *falling back* to the last valid centreline (vision invalid) keeps
                # the vision-loss stop curve, and an executed map path keeps the envelope
                # because there the path end really is a stop boundary.
                stop_path = waypoints
                stop_speed = target_speed
            elif executed_map_geometry:
                stop_path = waypoints
                usable_m = self._road_only_forward_length_m(waypoints)
                visual_cap = self._road_only_visual_speed_cap(
                    usable_m, vehicle_state.speed_mps, margin_m=active_margin,
                    lead_in_m=(math.hypot(*waypoints[0]) if waypoints else 0.0))
                stop_speed = min(target_speed, visual_cap)
            else:
                stop_path, stop_speed = self._road_only_stop_plan(vehicle_state, target_speed)
            self._attribute_road_only_stop(
                stop_speed, now_s=float(vehicle_state.timestamp))
            # Diagnostic only. vision_target_mps is this planner's own target from the
            # executed geometry, BEFORE the route/test-end boundary; the target that reaches
            # the controller is in last_road_only_boundary["final_target_mps"].  It is None
            # on a valid visual cruise, where no visual envelope was applied.
            self.last_road_only_stop = {
                "vision_valid": vision_valid,
                "usable_forward_m": self._road_only_forward_length_m(stop_path),
                "vision_target_mps": None if vision_valid else stop_speed,
                "margin_m": active_margin,
                "decel_mps2": self.road_only_stop_decel_mps2,
                "path_source": self.last_path_source,
            }
            return self._finalise_road_only_target(
                vehicle_state=vehicle_state,
                waypoints=stop_path,
                planner_target_mps=stop_speed,
                timestamp=perception.timestamp,
                emergency_stop=False,
            )

        if not waypoints or lane_change_hold or perception_is_stale:
            target_speed = 0.0

        if self.road_only_boundary_cap_fn is None:
            return PlannedPath(
                waypoints=waypoints,
                target_speed_mps=target_speed,
                timestamp=perception.timestamp,
                emergency_stop=bool(lane_change_hold or not waypoints or perception_is_stale),
            )

        return self._finalise_road_only_target(
            vehicle_state=vehicle_state,
            waypoints=waypoints,
            planner_target_mps=target_speed,
            timestamp=perception.timestamp,
            emergency_stop=bool(lane_change_hold or not waypoints or perception_is_stale),
        )

    def _finalise_road_only_target(
        self,
        *,
        vehicle_state: VehicleState,
        waypoints: tuple[Point2D, ...],
        planner_target_mps: float,
        timestamp: float,
        emergency_stop: bool,
    ) -> PlannedPath:
        """Apply the road-only test-end boundary and return the path the controller receives.

        The boundary can only lower a target, so a planner zero, a vision-loss stop, a stale
        stop and an emergency stop all survive unchanged. It never edits the waypoints, so the
        lateral path stays the planner's path and no lateral rule is added.

        The returned PlannedPath carries the final target, and last_road_only_boundary records
        the planner target, the cap and the final target for the same cycle. The controller
        computes once from that path, so the log, the path and the command agree.
        """
        planner_target = float(planner_target_mps)
        final_target = planner_target
        record: dict = {
            "planner_target_mps": planner_target,
            "boundary_cap_mps": None,
            "final_target_mps": planner_target,
            "reason": "boundary_not_configured",
            "emergency_stop": bool(emergency_stop),
        }
        if self.road_only_boundary_cap_fn is not None:
            reading = self.road_only_boundary_cap_fn(vehicle_state, planner_target)
            cap = float(reading["cap_mps"])
            final_target = min(planner_target, cap)
            if emergency_stop:
                reason = "emergency_stop"
            elif final_target < planner_target - 1e-12:
                reason = str(reading.get("reason") or "test_end_curve")
            else:
                reason = "planner_target_within_boundary"
            record.update(reading)
            record.update({
                "boundary_cap_mps": cap,
                "final_target_mps": final_target,
                "reason": reason,
                "emergency_stop": bool(emergency_stop),
            })
        self.last_road_only_boundary = record
        return PlannedPath(
            waypoints=waypoints,
            target_speed_mps=final_target,
            timestamp=timestamp,
            emergency_stop=emergency_stop,
        )

    def _road_only_visual_speed_cap(self, usable_m: float, speed_mps: float,
                                    margin_m: float | None = None,
                                    lead_in_m: float = 0.0,
                                    front_extent_m: float = 0.0) -> float:
        """Largest speed from which a stop fits in the usable visual forward length.

        `usable_m` runs from the path's first point to its end; the first point is
        normally several metres ahead of the reference point, and that lead-in is
        *not* credited as stopping distance.  The body front is `front_extent_m`
        ahead of the reference, so the reference budget is `usable - margin` minus
        whatever part of the front extent the lead-in does not already cover:
        `deficit = max(front_extent - lead_in, 0)`.  When the lead-in is already
        larger than the front extent nothing changes (the current model starts its
        path about 7.3 m ahead), and no length is invented or subtracted twice.  A
        bounded parking path passes zeros: its terminal is a reference-point
        contract, not a body boundary.
        """
        a = self.road_only_stop_decel_mps2
        margin = self.road_only_stop_margin_m if margin_m is None else float(margin_m)
        deficit = max(float(front_extent_m) - max(float(lead_in_m), 0.0), 0.0)
        budget = usable_m - margin - deficit
        # Solve v*delay + v^2/(2a) <= budget for v >= 0.
        delay = self.road_only_control_delay_s
        disc = delay * delay + 2.0 * budget / a
        if budget <= 0.0:
            return 0.0
        return max(-delay + math.sqrt(disc), 0.0) * a

    def _road_only_stop_curve(
        self,
        path: tuple[Point2D, ...],
        speed_mps: float,
        external_cap_mps: float,
        margin_m: float | None = None,
        lead_in_m: float = 0.0,
        front_extent_m: float = 0.0,
    ) -> float:
        """Controlled-stop target along an executed path (comfortable deceleration).

        Same curve as the vision-loss stop: the braking distance must fit in the usable
        forward length after the margin and the control-delay travel; the command always
        reduces speed and never exceeds the external cap already applied this cycle.  A
        visual path also keeps the body front clear of the path end, using only the part
        of the front extent the path lead-in does not already cover.
        """
        if len(path) < 2:
            return 0.0
        usable = self._road_only_forward_length_m(path)
        speed = max(float(speed_mps), 0.0)
        base_margin = self.road_only_stop_margin_m if margin_m is None else float(margin_m)
        deficit = max(float(front_extent_m) - max(float(lead_in_m), 0.0), 0.0)
        margin = base_margin + speed * self.road_only_control_delay_s + deficit
        braking = max(usable - margin, 0.0)
        curve_speed = math.sqrt(2.0 * self.road_only_stop_decel_mps2 * braking)
        decel_limit = max(speed - self.road_only_stop_decel_mps2 * self.road_only_control_delay_s,
                          0.0)
        return min(curve_speed, decel_limit, max(float(external_cap_mps), 0.0))

    def _record_pose(self, state: VehicleState) -> None:
        """Append the current pose to the bounded history and drop samples outside the window."""
        t = float(state.timestamp)
        if not math.isfinite(t):
            return
        history = self._road_only_pose_history
        if history and t <= history[-1][0]:
            # A repeated or rewound clock must not create a second sample for one instant.
            if t < history[-1][0]:
                history.clear()
            else:
                return
        history.append((t, float(state.position[0]), float(state.position[1]),
                        float(state.heading_rad)))
        horizon = t - self.road_only_pose_history_s
        while history and history[0][0] < horizon:
            history.popleft()

    def _pose_at(self, stamp: float) -> tuple[float, float, float] | None:
        """Vehicle (x, y, heading) at observation time `stamp`, or None if not covered.

        The pose is interpolated linearly in position between the two samples that bracket
        the stamp. Heading comes from the nearer sample, so no angle interpolation is done.
        A stamp outside the recorded window has no pose, and the caller must stop.
        """
        history = self._road_only_pose_history
        if not history or not math.isfinite(stamp):
            return None
        if stamp < history[0][0] - 1e-9 or stamp > history[-1][0] + 1e-9:
            return None
        for (t0, x0, y0, h0), (t1, x1, y1, h1) in itertools.pairwise(history):
            if t0 - 1e-9 <= stamp <= t1 + 1e-9:
                span = t1 - t0
                if span <= 1e-12:
                    return x0, y0, h0
                w = (stamp - t0) / span
                heading = h0 if abs(stamp - t0) <= abs(t1 - stamp) else h1
                return x0 + w * (x1 - x0), y0 + w * (y1 - y0), heading
        _, x, y, h = history[-1]
        return x, y, h

    def _obstacle_explains_short_path(self, perception, lane) -> bool:
        """Whether a fresh in-path detection sits at the end of a short visual lane.

        The ego-corridor model stops emitting usable geometry where an object
        occludes the road, so a real in-lane obstacle shortens the *visible* path
        before the vehicle is close enough for the obstacle rule to command zero.
        Without this check that cycle would be a vision-loss stop up to ten metres
        too early, and the obstacle decision could never own the stop distance.

        The explanation is deliberately narrow:

        * the detection must be fresh, and a vehicle or pedestrian (a road user);
        * its forward distance must be within SHORT_PATH_OBSTACLE_WINDOW_M of the
          visual end, so an unrelated distant object cannot excuse a short path;
        * its lateral interval must overlap the visual path, using the same
          corridor rule the speed decision uses.

        Any other invalidity reason (confidence, backtracking, duplicates, points
        behind the vehicle) is never explained this way, and with no detections
        this method returns False, leaving the accepted road-only behaviour
        byte-for-byte unchanged.
        """
        pts = tuple(getattr(lane, "centreline", ()) or ())
        if len(pts) < 2:
            return False
        end_forward = max(float(point[0]) for point in pts)
        observation_stamp = _finite_or_none(getattr(perception, "timestamp", None))
        for detection in getattr(perception, "detections", ()) or ():
            if str(getattr(detection, "class_name", "")) not in ("vehicle", "pedestrian"):
                continue
            if not self._detection_is_current_evidence(detection, observation_stamp):
                continue
            distance = _finite_or_none(getattr(detection, "distance_m", None))
            if distance is None or distance < 0.0:
                continue
            if abs(distance - end_forward) > SHORT_PATH_OBSTACLE_WINDOW_M:
                continue
            if self._obstacle_overlaps_path(detection, pts):
                self._short_path_obstacle_explained_at = observation_stamp
                return True
        # One missed detection frame must not convert the same obstacle stop into
        # a vision-loss stop. The remembered explanation is short-lived, and the
        # path itself is unchanged, so the worst case is still a stop at the end
        # of the visible geometry.
        remembered = self._short_path_obstacle_explained_at
        if remembered is not None and observation_stamp is not None:
            age = float(observation_stamp) - float(remembered)
            if 0.0 <= age <= SHORT_PATH_OBSTACLE_MEMORY_S:
                return True
        return False

    def _detection_is_current_evidence(self, detection, observation_stamp) -> bool:
        """Whether a detection may explain the geometry of this observation.

        is_fresh means "computed from this loop's camera image", not "the
        observation is new". The object detector runs at its own interval, so a
        reused camera frame can carry detections from an image up to one detection
        interval older than the lane being validated. That is still the same scene
        within the planner's perception-age budget, and rejecting it made the
        short-path explanation alternate with the detection interval.

        A detection is accepted when it is fresh, or when its observation time is
        not newer than the lane observation and not older than
        max_perception_age_s. A detection from an older, out-of-budget observation
        is not accepted: stale evidence must not excuse a short path.
        """
        if bool(getattr(detection, "is_fresh", True)):
            return True
        observed_at = _finite_or_none(getattr(detection, "observed_at", None))
        if observed_at is None or observation_stamp is None:
            return False
        age = float(observation_stamp) - float(observed_at)
        limit = 0.0 if self.max_perception_age_s is None else float(self.max_perception_age_s)
        return -1e-9 <= age <= limit + 1e-9

    def _road_only_follow_path(self, state):
        """Anchored observation geometry in the current vehicle frame, or None if unusable.

        The result is only used for normal following when it still has at least two points
        and enough continuous forward extent. Otherwise the caller stops; it never falls back to
        the raw observation centreline, which is in the observation-time frame.
        """
        world = self._road_only_last_valid_world
        if world is None or state is None:
            return None
        local = self._world_to_vehicle(state, world)
        if len(local) < 2:
            return None
        minimum_forward = (
            2.0 if self._road_only_short_path_explained else self.road_only_min_forward_m
        )
        if self._road_only_forward_length_m(local) < minimum_forward:
            return None
        return local

    @staticmethod
    def _world_to_vehicle(state, world):
        """Express fixed world points in the current vehicle frame.

        The inverse of the anchoring transform. Points behind the vehicle's reference
        point are dropped, so only the geometry ahead of the vehicle is returned.
        """
        x0, y0 = state.position
        c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
        local = tuple(
            (c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0))
            for x, y in world
        )
        return tuple(point for point in local if point[0] >= -1e-6)

    def _anchor_observation(self, lane, observation_stamp: float) -> bool:
        """Fix a new observation's centreline in world coordinates at its observation pose.

        Called once per NEW observation (a changed observation timestamp). A reused frame
        keeps its anchor, so repeated control cycles never re-anchor it to the current pose.
        Returns False when the observation pose is not available, which the caller treats
        as a fail-safe stop, never as a reason to use the current pose instead.
        """
        pose = self._pose_at(float(observation_stamp))
        if pose is None:
            self._road_only_last_valid_world = None
            self._road_only_anchor_stamp = None
            return False
        x0, y0, heading = pose
        c, s = math.cos(heading), math.sin(heading)
        self._road_only_last_valid_world = tuple(
            (x0 + c * x - s * y, y0 + s * x + c * y) for x, y in lane.centreline
        )
        self._road_only_anchor_stamp = float(observation_stamp)
        return True

    @staticmethod
    def _road_only_forward_length_m(path: tuple[Point2D, ...]) -> float:
        """Arc length of a path, used as the usable forward distance."""
        return float(sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in itertools.pairwise(path)
        ))

    def _road_only_centreline_valid(self, lane, state_timestamp: float) -> tuple[bool, str, float]:
        """Validate an ego-corridor centreline, in its given order, and measure its usable length.

        The points are never sorted or reordered. Each segment is checked in sequence:

        * finite coordinates, a minimum point count, and confidence at least
          `min_lane_confidence`; confidence alone never makes a centreline valid;
        * no duplicate point (a segment of near-zero length);
        * no backtracking: every segment must move forward (x does not decrease),
          so an internal reversal such as 0 -> 10 -> 5 -> 20 is rejected;
        * no lateral jump above `road_only_max_step_m` between consecutive points.
          Forward spacing is not a jump test: real perspective centrelines space out
          with distance, and that spacing is accepted;
        * no point behind the vehicle.

        The usable length is the arc length of the continuous forward run that starts
        at the first point and ends where the run stops being valid. A reversal or a
        duplicate does not add to it, so a detour cannot inflate the braking budget.

        Returns (valid, reason, usable_m).
        """
        if lane is None:
            return False, "no_lane", 0.0
        pts = tuple(lane.centreline or ())
        if len(pts) < self.road_only_min_points:
            return False, "too_few_points", 0.0
        if not all(math.isfinite(p[0]) and math.isfinite(p[1]) for p in pts):
            return False, "non_finite", 0.0
        if not math.isfinite(float(lane.confidence)) or lane.confidence < self.min_lane_confidence:
            return False, "low_confidence", 0.0
        if pts[0][0] < -1e-6:
            return False, "behind_vehicle", 0.0

        usable = 0.0
        for a, b in itertools.pairwise(pts):
            dx = b[0] - a[0]
            dy = b[1] - a[1]
            length = math.hypot(dx, dy)
            if length < 1e-6:
                return False, "duplicate_point", usable
            if dx < -1e-6:
                return False, "backtracking", usable
            if abs(dy) > self.road_only_max_step_m:
                return False, "geometry_jump", usable
            usable += length
        if usable < self.road_only_min_forward_m:
            return False, "forward_extent_short", usable
        return True, "valid", usable

    def _road_only_recovered(self, timestamp: float, valid: bool) -> bool:
        """Return True only after a stable run of valid frames has been observed.

        Single-frame confidence changes never restart motion while the vehicle is
        stopped: recovery needs road_only_recover_frames consecutive valid frames
        spanning at least road_only_recover_hold_s.
        """
        if not valid:
            self._road_only_streak = 0
            self._road_only_streak_start_s = None
            return False
        if self._road_only_streak == 0:
            self._road_only_streak_start_s = float(timestamp)
        self._road_only_streak += 1
        start_s = self._road_only_streak_start_s
        held_s = float(timestamp) - (float(timestamp) if start_s is None else float(start_s))
        return (self._road_only_streak >= self.road_only_recover_frames
                and held_s >= self.road_only_recover_hold_s)

    def _road_only_stop_plan(
        self,
        state: VehicleState,
        external_speed_cap_mps: float,
    ) -> tuple[tuple[Point2D, ...], float]:
        """Braking geometry and target speed when road-only vision is not usable.

        The geometry is the last valid ego-corridor centreline, transformed into
        the current vehicle frame and kept only ahead of the vehicle. The target
        is the smallest of:

        * the stopping-distance curve sqrt(2 * a * (usable - margin)), where the
          margin covers the control delay times the current speed plus a fixed
          front-of-vehicle allowance;
        * the current speed minus the comfort deceleration times the control delay,
          so the command always reduces speed and never accelerates into a stop;
        * the external speed cap already applied this cycle.

        With no usable geometry the path is empty and the target is zero.
        """
        world = self._road_only_last_valid_world
        if world is None:
            return (), 0.0
        ahead = self._world_to_vehicle(state, world)
        if len(ahead) < 2:
            return (), 0.0
        usable = self._road_only_forward_length_m(ahead)
        speed = max(float(state.speed_mps), 0.0)
        lead_in = math.hypot(*ahead[0])
        deficit = max(self.front_overhang_m - lead_in, 0.0)
        margin = (self.road_only_stop_margin_m + speed * self.road_only_control_delay_s
                  + deficit)
        braking = max(usable - margin, 0.0)
        curve_speed = math.sqrt(2.0 * self.road_only_stop_decel_mps2 * braking)
        decel_limit = max(speed - self.road_only_stop_decel_mps2 * self.road_only_control_delay_s, 0.0)
        target = min(curve_speed, decel_limit, max(external_speed_cap_mps, 0.0))
        return ahead, target

    def _start_lane_change(
        self,
        state: VehicleState,
        local_waypoints: tuple[Point2D, ...],
        lateral_offset_m: float,
        observation: TargetLaneObservation | None = None,
    ) -> None:
        """Freeze a locally generated lane change in world coordinates."""

        x0, y0 = state.position

        heading = state.heading_rad

        c, s = math.cos(heading), math.sin(heading)

        self._lane_change_world_path = tuple(
            (x0 + c * x - s * y, y0 + s * x + c * y) for x, y in local_waypoints
        )

        self._lane_change_target_world = self._lane_change_world_path[-1]

        self._lane_change_start_position = state.position

        self._lane_change_start_heading = heading

        self._lane_change_offset_m = lateral_offset_m

        self._lane_change_length_m = self.lane_change_planner.lane_change_length_m

        self._lane_change_request_latched = True

        self.lane_change_phase = "ACTIVE"

        self._active_lane_change_identity = (
            (observation.route_epoch, observation.edge_key)
            if observation is not None
            and isinstance(observation.route_epoch, int)
            and not isinstance(observation.route_epoch, bool)
            and isinstance(observation.edge_key, str)
            and observation.edge_key
            else None
        )
        self._last_lane_change_request_identity = self._active_lane_change_identity

        self.lane_change_state = "EXECUTING"

    def _lane_change_target_matches_observation(
        self, state: VehicleState, observation: TargetLaneObservation
    ) -> bool:
        """Compare ego-relative target offsets in the manoeuvre-start frame.

        ``observation.lateral_offset_m`` is a lane-normal distance from the
        current pose (positive left), not the current vehicle-frame ``y``
        intercept. The fixed target is retained in the start frame, so
        ``expected`` is its lateral coordinate there. A current-frame
        intercept would be ``expected / cos(theta - theta_start)``; dividing by
        ``alignment`` therefore targets that intercept. Because the observation
        is lane-normal, the residual is the second-order term
        ``d * (1 / cos(delta) - 1)``: at most 5.8 cm on the recorded traces and
        7.7 cm at the 12 deg start limit, inside the 0.5 m tolerance.
        """
        if self._lane_change_target_world is None or self._lane_change_start_heading is None:
            return False
        if not math.isfinite(observation.lateral_offset_m):
            return False
        heading = self._lane_change_start_heading
        dx = self._lane_change_target_world[0] - state.position[0]
        dy = self._lane_change_target_world[1] - state.position[1]
        expected = -math.sin(heading) * dx + math.cos(heading) * dy
        # The observation is lane-normal; this factor targets a current-frame
        # intercept, leaving the documented second-order residual.
        alignment = math.cos(state.heading_rad - heading)
        if alignment <= 0.5:
            return False
        return abs(observation.lateral_offset_m - expected / alignment) <= 0.5

    def _lane_change_endpoint_overshot(self, state: VehicleState) -> bool:
        """Detect longitudinal passage of the fixed trajectory endpoint."""
        if self._lane_change_target_world is None or self._lane_change_start_heading is None:
            return False
        dx = state.position[0] - self._lane_change_target_world[0]
        dy = state.position[1] - self._lane_change_target_world[1]
        heading = self._lane_change_start_heading
        return dx * math.cos(heading) + dy * math.sin(heading) > 0.0


    # ------------------------------------------------------------------
    # Lane-change evidence-loss lifecycle (see docs/lane_change_data_contract.md)
    # ------------------------------------------------------------------

    @property
    def lane_change_hold_elapsed_s(self) -> float | None:
        """Seconds spent in the current HOLD, or None when not holding."""
        if self._lane_change_hold_started_s is None or self.last_plan_time_s is None:
            return None
        elapsed = float(self.last_plan_time_s) - float(self._lane_change_hold_started_s)
        return elapsed if math.isfinite(elapsed) and elapsed >= 0.0 else None

    @property
    def lane_change_hold_reason(self) -> str | None:
        """The planner denial that opened the current HOLD."""
        return self._lane_change_hold_reason

    @property
    def lane_change_recovery_count(self) -> int:
        """Consecutive fresh same-identity samples accumulated while holding."""
        return self._lane_change_recovery_count

    @property
    def lane_change_exit_decision(self) -> str | None:
        """Current exit decision, or None while the manoeuvre is normal."""
        return self._lane_change_exit_decision

    def _reset_lane_change_hold(self) -> None:
        self._lane_change_hold_started_s = None
        self._lane_change_hold_reason = None
        self._lane_change_recovery_count = 0
        self._lane_change_recovery_frame_id = None

    def _lane_change_hold_denial(self, state: VehicleState,
                                observation: TargetLaneObservation | None,
                                observation_denial: str | None = None) -> str | None:
        """Return why this cycle cannot act on the frozen path, or None.

        ``observation_denial`` is the consumer's own denial for the sample it
        withheld (the navigation bridge rejects a sample before handing it over).
        Without it a rejected sample is indistinguishable from no sample at all,
        and every hold would be reported as ``observation_missing``.
        """
        if observation is None:
            if isinstance(observation_denial, str) and observation_denial:
                return observation_denial
            return "observation_missing"
        reason = self.lane_change_planner.denial_reason(
            observation, current_time_s=float(state.timestamp), active_change=True
        )
        if reason is not None:
            if (reason == "lane_geometry_invalid"
                    and isinstance(observation.evidence_status, str)
                    and observation.evidence_status):
                return observation.evidence_status
            return reason
        if self._active_lane_change_identity is not None:
            observed_identity = (observation.route_epoch, observation.edge_key)
            if observed_identity != self._active_lane_change_identity:
                return "observation_identity_mismatch"
        if not self._lane_change_target_matches_observation(state, observation):
            return "observation_target_mismatch"
        if self._lane_change_endpoint_overshot(state):
            return "frozen_path_endpoint_passed"
        return None

    def _update_lane_change_hold(self, state: VehicleState,
                                 observation: TargetLaneObservation | None,
                                 hold_reason: str | None) -> bool:
        """Advance the HOLD/recovery state machine and return whether to brake.

        Recovery needs lane_change_recovery_cycles consecutive safe samples
        with the same manoeuvre identity, each from a new camera frame, so a
        transient re-acquisition cannot resume the manoeuvre.
        """
        now_s = float(state.timestamp)
        if hold_reason is None and self._lane_change_hold_started_s is None:
            self.lane_change_phase = "ACTIVE"
            return False
        frame_id = None if observation is None else observation.visual_frame_id
        if hold_reason is None:
            if (self._lane_change_hold_reason is not None
                    and self._lane_change_exit_decision != "wait_in_place"
                    and (frame_id is None
                         or frame_id != self._lane_change_recovery_frame_id)):
                self._lane_change_recovery_count += 1
                self._lane_change_recovery_frame_id = frame_id
        else:
            if self._lane_change_hold_started_s is None:
                self._lane_change_hold_started_s = now_s
                self._lane_change_hold_reason = hold_reason
            self._lane_change_recovery_count = 0
            self._lane_change_recovery_frame_id = None
        if self._lane_change_recovery_count >= self.lane_change_recovery_cycles:
            self._reset_lane_change_hold()
            self.lane_change_phase = "ACTIVE"
            return False
        if self._lane_change_hold_started_s is None:
            self._lane_change_hold_started_s = now_s
        if self._lane_change_exit_decision == "wait_in_place":
            self.lane_change_phase = "WAIT_IN_PLACE"
        else:
            self.lane_change_phase = "HOLD"
        return True

    def _lane_change_lateral_progress(self, state: VehicleState) -> float | None:
        """Signed lateral progress from the manoeuvre start, positive to the left."""
        if (self._lane_change_start_position is None
                or self._lane_change_start_heading is None):
            return None
        heading = self._lane_change_start_heading
        dx = float(state.position[0]) - float(self._lane_change_start_position[0])
        dy = float(state.position[1]) - float(self._lane_change_start_position[1])
        return -math.sin(heading) * dx + math.cos(heading) * dy

    def _lane_change_abortable(self, state: VehicleState) -> bool:
        """Return whether the body still has not passed the divider."""
        progress = self._lane_change_lateral_progress(state)
        if progress is None or not math.isfinite(progress):
            return False
        return (abs(progress) + self.VEHICLE_HALF_WIDTH_M
                < self.LANE_CHANGE_DIVIDER_OFFSET_M + self.LANE_CHANGE_ABORT_MARGIN_M)

    def _lane_change_truth_only_target_safe(self, state: VehicleState,
                                           observation: TargetLaneObservation | None) -> bool:
        """Return whether only the visual gate fails and truth is still safe."""
        if observation is None:
            return False
        if observation.evidence_status != "visual_map_conflict":
            return False
        if not observation.geometry_internally_valid:
            return False
        if not observation.visual_conflict_source:
            return False
        return self.lane_change_planner.is_safe(
            replace(observation, lane_geometry_valid=True),
            current_time_s=float(state.timestamp),
        )

    def _lane_change_deadline_exit(self, state: VehicleState,
                                  observation: TargetLaneObservation | None) -> str | None:
        """Return the exit decision at the hold deadline, or None before it."""
        if self._lane_change_hold_started_s is None:
            return None
        elapsed = float(state.timestamp) - float(self._lane_change_hold_started_s)
        if not math.isfinite(elapsed) or elapsed < self.lane_change_hold_max_s:
            return None
        abortable = self._lane_change_abortable(state)
        if abortable and self.lane_change_planner.return_is_safe(
            observation, current_time_s=float(state.timestamp)
        ):
            return "return_to_source"
        if (not abortable
                and self._lane_change_truth_only_target_safe(state, observation)):
            return "complete_under_truth_after_visual_timeout"
        return "wait_in_place"

    def _start_lane_change_return(self, state: VehicleState) -> None:
        """Freeze a reverse quintic from the current pose to the source centre."""
        progress = self._lane_change_lateral_progress(state) or 0.0
        length = max(6.0, 2.0 * abs(progress) + 4.0)
        count = max(2, math.ceil(length / self.waypoint_spacing_m))
        points: list[Point2D] = []
        for index in range(count + 1):
            t = index / count
            x = length * t
            smooth = 10 * t**3 - 15 * t**4 + 6 * t**5
            points.append((x, -progress * smooth))
        x0, y0 = state.position
        c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
        self._lane_change_world_path = tuple(
            (x0 + c * x - s * y, y0 + s * x + c * y) for x, y in points
        )
        self._lane_change_target_world = self._lane_change_world_path[-1]
        self._lane_change_start_position = state.position
        self._lane_change_start_heading = state.heading_rad
        self._lane_change_offset_m = -progress
        self._lane_change_length_m = length
        self._lane_change_return_started_s = float(state.timestamp)
        self._lane_change_request_latched = True
        self._reset_lane_change_hold()
        self._lane_change_exit_decision = "return_to_source"
        self.lane_change_phase = "RETURNING"
        self.lane_change_state = "RETURNING"

    def _lane_change_return_is_complete(self, state: VehicleState) -> bool:
        """Return whether the frozen return path has been driven to its end."""
        return self._lane_change_is_complete(state, lateral_tolerance_m=1.0)

    def _lane_change_return_expired(self, state: VehicleState) -> bool:
        """Return whether the return manoeuvre exceeded its time budget."""
        if self._lane_change_return_started_s is None:
            return False
        elapsed = float(state.timestamp) - float(self._lane_change_return_started_s)
        return not math.isfinite(elapsed) or elapsed > self.lane_change_return_max_s
    def _lane_change_completion_path(
        self, state: VehicleState
    ) -> tuple[Point2D, ...] | None:
        """Short one-tick continuation of the *target* lane after completion.

        The navigation bridge receives the accepted change-edge feedback on
        the NEXT tick. Completing inside this tick while it supplies goal=None
        previously selected the source/fallback path and requested 2 m/s,
        briefly braking the car. Only a genuinely completed, frozen trajectory
        may produce this path, and all obstacle/red-light restrictions remain
        evaluated by the normal planner.
        """
        path = self._lane_change_world_path
        if path is None or len(path) < 2:
            return None
        end_x, end_y = path[-1]
        previous = next(
            (p for p in reversed(path[:-1])
             if math.hypot(end_x - p[0], end_y - p[1]) > 1e-4),
            None,
        )
        if previous is None:
            return None
        dx, dy = end_x - previous[0], end_y - previous[1]
        norm = math.hypot(dx, dy)
        ux, uy = dx / norm, dy / norm
        ego_x, ego_y = state.position
        c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
        # Project current ego onto the final target-lane tangent. The finite
        # forward extension follows the accepted target lane rather than the
        # previous source lane or an unvalidated next route edge.
        along = (ego_x - end_x) * ux + (ego_y - end_y) * uy
        points: list[Point2D] = [(0.0, 0.0)]
        for advance in (5.0, 10.0, 15.0, 22.0, 30.0):
            px = end_x + (along + advance) * ux - ego_x
            py = end_y + (along + advance) * uy - ego_y
            forward = c * px + s * py
            lateral = -s * px + c * py
            if not all(math.isfinite(v) for v in (forward, lateral)):
                return None
            # An implausibly misaligned or reversing ego must not be forced
            # onto an invented continuation. Preserve fallback safety then.
            if forward < 0.5 or abs(lateral) > 15.0:
                return None
            points.append((forward, lateral))
        return tuple(points)

    def _remaining_lane_change_path(self, state: VehicleState) -> tuple[Point2D, ...]:
        """Transform the unpassed world path into ego coordinates, never backwards."""
        assert self._lane_change_world_path is not None
        x0, y0 = state.position
        c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
        local = tuple(
            (c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0))
            for x, y in self._lane_change_world_path
        )
        forward = [i for i, point in enumerate(local) if point[0] >= -1e-6]
        if not forward:
            # Overshot with lateral error: hold speed zero, not a reverse target.
            return ((0.0, 0.0), (self.fallback_distance_m, 0.0))
        nearest = min(forward, key=lambda i: local[i][0] ** 2 + local[i][1] ** 2)
        return ((0.0, 0.0),) + local[nearest:]

    def _lane_change_is_complete(self, state: VehicleState,
                                 lateral_tolerance_m: float | None = None) -> bool:
        """Allow longitudinal overshoot only if target-lane lateral error is small.

        The lateral tolerance defaults to the manoeuvre planner's arrival
        tolerance so completion and the execution-phase sign rule cannot drift
        apart.
        """
        if lateral_tolerance_m is None:
            lateral_tolerance_m = self.lane_change_planner.arrival_lateral_tolerance_m
        if (
            self._lane_change_start_position is None
            or self._lane_change_start_heading is None
            or self._lane_change_target_world is None
        ):
            return False
        heading = self._lane_change_start_heading
        dx = state.position[0] - self._lane_change_start_position[0]
        dy = state.position[1] - self._lane_change_start_position[1]
        progress = dx * math.cos(heading) + dy * math.sin(heading)
        tx = state.position[0] - self._lane_change_target_world[0]
        ty = state.position[1] - self._lane_change_target_world[1]
        lateral_error = abs(-math.sin(heading) * tx + math.cos(heading) * ty)
        length = (self._lane_change_length_m
                  if self._lane_change_length_m is not None
                  else self.lane_change_planner.lane_change_length_m)
        return progress >= length - 1.5 and lateral_error <= lateral_tolerance_m

    def _clear_lane_change(self) -> None:

        self._lane_change_world_path = None

        self._lane_change_target_world = None

        self._lane_change_start_position = None

        self._lane_change_start_heading = None

        self._lane_change_offset_m = None

        self._active_lane_change_identity = None

        self._lane_change_length_m = None

        self._lane_change_return_started_s = None

        self._lane_change_exit_decision = None

        self._reset_lane_change_hold()

        self.lane_change_phase = "IDLE"

        self.lane_change_state = "IDLE"


    def _select_road_only_vision_path(
        self,
        lane,
        perception: PerceptionResult,
        vehicle_state: VehicleState | None,
    ) -> tuple[tuple[Point2D, ...], bool]:
        """Validated, anchored ego-corridor path for this cycle (road-only baseline behaviour).

        Returns (path, usable). usable is True only when a validated visual path is returned;
        a missing/invalid/reused-unrecovered observation yields an empty path.
        """
        valid, reason, usable_m = self._road_only_centreline_valid(lane, perception.timestamp)
        explained = False
        if not valid and reason in ("forward_extent_short", "low_confidence"):
            # The corridor model stops where an object occludes the lane, and its
            # confidence collapses once the object fills the near field. If a fresh
            # in-path detection sits at the end of a path that is already shorter
            # than the minimum forward extent, the short geometry is real, not a
            # perception failure: accept it so the obstacle rule (distance +
            # overlap + clearance) decides the stop instead of a vision-loss stop
            # a few decimetres too early. The low-confidence acceptance therefore
            # also requires the short extent; a confidently failed or a long
            # low-confidence observation is unchanged, and with no detections
            # nothing changes at all.
            points = tuple(getattr(lane, "centreline", ()) or ())
            short_geometry = (
                usable_m < self.road_only_min_forward_m
                if reason == "forward_extent_short"
                else (
                    len(points) >= 2
                    and self._road_only_forward_length_m(points)
                    < self.road_only_min_forward_m
                )
            )
            explained = short_geometry and self._obstacle_explains_short_path(
                perception, lane)
            if explained:
                valid = True
                reason = (
                    "forward_extent_short_obstacle"
                    if reason == "forward_extent_short"
                    else "low_confidence_obstacle"
                )
        self._road_only_short_path_explained = explained
        self.last_road_only_validity = reason
        observation_stamp = float(perception.timestamp)
        new_observation = observation_stamp != self._road_only_anchor_stamp
        if valid and new_observation:
            # A new observation is fixed in world coordinates once, at its own
            # observation pose. Later cycles convert that fixed geometry to the
            # current vehicle frame; they never re-anchor it.
            anchored = self._anchor_observation(lane, observation_stamp)
            if not anchored:
                valid = False
                reason = 'observation_pose_unavailable'
                self.last_road_only_validity = reason
            if anchored:
                # Length of the most recent VALID observation. Failed or reused cycles keep it.
                self.last_road_only_usable_m = usable_m
        if valid and new_observation and self._road_only_recovered(observation_stamp, True):
            self._road_only_lost = False
            follow = self._road_only_follow_path(vehicle_state)
            if follow is not None:
                self.last_path_source = 'ego_corridor'
                return follow, True
            # The transformed geometry is not usable: stop along it, never return raw points.
            self._road_only_lost = True
            self.last_path_source = 'none'
            return (), False
        if not valid:
            # An invalid observation resets the run. A reused valid frame is not a
            # new observation: it neither counts towards recovery nor re-anchors.
            self._road_only_recovered(observation_stamp, False)
        if valid and not new_observation and not self._road_only_lost:
            # Already recovered on this observation, which keeps its source. The fixed
            # world geometry is converted to the current vehicle frame on every cycle.
            follow = self._road_only_follow_path(vehicle_state)
            if follow is not None:
                self.last_path_source = 'ego_corridor'
                return follow, True
            self._road_only_lost = True
            self.last_path_source = 'none'
            return (), False
        self._road_only_lost = True
        self.last_path_source = 'none'
        return (), False

    def _select_base_path(
        self,
        perception: PerceptionResult,
        goal: NavigationGoal | None,
        *,
        vehicle_state: VehicleState | None = None,
    ) -> tuple[Point2D, ...]:
        """Select the best available source of waypoints."""

        lane = perception.lane_result

        if self.road_only_vision:
            path, vision_valid = self._select_road_only_vision_path(
                lane, perception, vehicle_state)
            if self.junction_path_policy is not None:
                context_setter = getattr(
                    self.junction_path_policy, "set_drive_context", None)
                if callable(context_setter):
                    hold = dict(getattr(self, "last_hold", None) or {})
                    context_setter(
                        detections=tuple(getattr(perception, "detections", ()) or ()),
                        range_scan=getattr(perception, "range_scan", None),
                        stamp=float(perception.timestamp),
                        is_fresh=bool(getattr(perception, "is_fresh", True)),
                        legal_wait=bool(hold.get("legal_wait")),
                        hold_reasons=tuple(hold.get("reasons") or ()),
                    )
                else:
                    setter = getattr(self.junction_path_policy, "set_detections", None)
                    if callable(setter):
                        setter(tuple(getattr(perception, "detections", ()) or ()))
                decision = self.junction_path_policy.update(
                    vehicle_state=vehicle_state,
                    lane=lane,
                    vision_path=path,
                    vision_valid=vision_valid,
                    vision_reason=self.last_road_only_validity,
                    observation_stamp=float(perception.timestamp),
                )
                self.last_junction_decision = decision
                self.last_path_source = decision.path_source
                return tuple(decision.path)
            return path

        if self.prefer_navigation_route and goal is not None and goal.waypoints:
            self.last_path_source = 'navigation_waypoints'
            return goal.waypoints

        if lane is not None and lane.centreline and lane.confidence >= self.min_lane_confidence:
            self.last_path_source = 'ego_corridor'
            return lane.centreline

        if goal is not None and goal.waypoints:
            self.last_path_source = 'navigation_waypoints'
            return goal.waypoints

        if goal is not None and goal.position is not None:
            self.last_path_source = 'navigation_position'
            return (
                (0.0, 0.0),
                goal.position,
            )

        self.last_path_source = 'fallback_line'
        return (
            (0.0, 0.0),
            (self.fallback_distance_m, 0.0),
        )

    def _smooth_path(
        self,
        path: tuple[Point2D, ...],
    ) -> tuple[Point2D, ...]:
        """Smooth waypoint noise using a moving average."""

        if len(path) < 3 or self.smoothing_window <= 1:
            return path

        points = np.asarray(
            path,
            dtype=float,
        )

        window = min(
            self.smoothing_window,
            len(points),
        )

        if window % 2 == 0:
            window -= 1

        if window < 3:
            return path

        half_window = window // 2

        smoothed = points.copy()

        for index in range(
            half_window,
            len(points) - half_window,
        ):
            local_points = points[index - half_window : index + half_window + 1]

            smoothed[index] = np.mean(
                local_points,
                axis=0,
            )

        return tuple((float(x), float(y)) for x, y in smoothed)

    def _resample_path(
        self,
        path: tuple[Point2D, ...],
    ) -> tuple[Point2D, ...]:
        """Resample waypoints with approximately uniform spacing."""

        if len(path) < 2:
            return path

        points = np.asarray(
            path,
            dtype=float,
        )

        segment_vectors = np.diff(
            points,
            axis=0,
        )

        segment_lengths = np.linalg.norm(
            segment_vectors,
            axis=1,
        )

        cumulative_distance = np.concatenate(
            (
                np.array([0.0]),
                np.cumsum(segment_lengths),
            )
        )

        total_distance = float(cumulative_distance[-1])

        if total_distance <= 0:
            return (path[0],)

        sample_distances = np.arange(
            0.0,
            total_distance,
            self.waypoint_spacing_m,
        )

        if len(sample_distances) == 0 or sample_distances[-1] < total_distance:
            sample_distances = np.append(
                sample_distances,
                total_distance,
            )

        x_values = np.interp(
            sample_distances,
            cumulative_distance,
            points[:, 0],
        )

        y_values = np.interp(
            sample_distances,
            cumulative_distance,
            points[:, 1],
        )

        return tuple(
            (float(x), float(y))
            for x, y in zip(
                x_values,
                y_values,
                strict=True,
            )
        )

    def _despike_lateral_waypoints(
        self,
        waypoints: tuple[Point2D, ...],
    ) -> tuple[Point2D, ...]:
        """Remove only scale-inconsistent isolated lane-perception spikes.

        For each interior point, the expected lateral position is interpolated

        from its two neighbours. The lateral residual is then normalised by the

        distance between those neighbours. This makes the decision depend on

        local sampling scale rather than a fixed displacement in metres.

        A dense, sharp one-point jump therefore has a large residual ratio,

        while the same lateral displacement spread over a long local span is

        preserved as valid geometry. Navigation-goal waypoints never enter this

        lane-specific filter.

        """

        points = np.asarray(
            waypoints,
            dtype=float,
        ).copy()

        if len(points) < 3:
            return tuple((float(x), float(y)) for x, y in points)

        original = points.copy()

        ratio_threshold = self.lane_outlier_residual_ratio

        for index in range(1, len(points) - 1):
            previous = original[index - 1]

            current = original[index]

            following = original[index + 1]

            x_span = float(following[0] - previous[0])

            if abs(x_span) < 1e-6:
                continue

            interpolation_ratio = float((current[0] - previous[0]) / x_span)

            # Only compare a point with neighbours that bracket it in the

            # forward direction.

            if not 0.0 <= interpolation_ratio <= 1.0:
                continue

            expected_lateral = float(
                previous[1] + interpolation_ratio * (following[1] - previous[1])
            )

            lateral_residual = abs(float(current[1]) - expected_lateral)

            # Scale the residual by the local neighbour-to-neighbour geometry.

            # A fixed 0.9 m jump over 0.4 m of local path is severe, whereas a

            # 1.1 m excursion over roughly 20 m is a gentle valid curve.

            neighbour_span = float(np.linalg.norm(following - previous))

            if neighbour_span < 1e-6:
                continue

            residual_ratio = lateral_residual / neighbour_span

            if residual_ratio > ratio_threshold:
                points[index, 1] = expected_lateral

        return tuple((float(x), float(y)) for x, y in points)

    def _speed_from_path_curvature(
        self,
        waypoints: tuple[Point2D, ...],
    ) -> float:
        """Limit speed using robust turn severity and physical curve radius.

        Turn-angle categories preserve the baseline planner behaviour. Physical

        curve radius provides an additional lateral-acceleration speed cap.

        Curvature estimates are made robust to isolated waypoint noise by

        requiring a severe local bend to have support from neighbouring

        curvature samples. This prevents a single anomalous three-point radius

        from dominating the speed decision while preserving genuine curves.

        """

        if len(waypoints) < 3:
            return self.cruise_speed_mps

        points = np.asarray(
            waypoints,
            dtype=float,
        )

        turn_angles: list[float] = []

        radius_samples: list[float] = []

        for index in range(1, len(points) - 1):
            point_a = points[index - 1]

            point_b = points[index]

            point_c = points[index + 1]

            vector_1 = point_b - point_a

            vector_2 = point_c - point_b

            norm_1 = float(np.linalg.norm(vector_1))

            norm_2 = float(np.linalg.norm(vector_2))

            if norm_1 < 1e-6 or norm_2 < 1e-6:
                continue

            signed_cross = float(vector_1[0] * vector_2[1] - vector_1[1] * vector_2[0])

            dot = float(
                np.dot(
                    vector_1,
                    vector_2,
                )
            )

            turn_angle = abs(
                math.atan2(
                    signed_cross,
                    dot,
                )
            )

            if math.isfinite(turn_angle):
                turn_angles.append(turn_angle)

            side_ac = float(np.linalg.norm(point_c - point_a))

            cross = abs(signed_cross)

            if side_ac < 1e-6 or cross < 1e-6:
                continue

            # Circumradius R = abc / (4A), with 2A = |cross|.

            radius_m = norm_1 * norm_2 * side_ac / (2.0 * cross)

            if math.isfinite(radius_m) and radius_m > 0.0:
                radius_samples.append(radius_m)

        if not turn_angles:
            return self.cruise_speed_mps

        # Use the strongest remaining turn after lane-specific despiking.

        # Do not reject a turn merely because it is the only severe angle in the

        # path: a genuine short curve can contain exactly one transition angle.

        # Isolated lane-perception spikes are handled earlier by

        # _despike_lateral_waypoints() in the public planning path.

        representative_turn_angle = max(turn_angles)

        if representative_turn_angle < math.radians(5.0):
            angle_speed_limit = self.cruise_speed_mps

        elif representative_turn_angle < math.radians(15.0):
            angle_speed_limit = max(
                self.minimum_speed_mps,
                self.cruise_speed_mps * 0.8,
            )

        elif representative_turn_angle < math.radians(30.0):
            angle_speed_limit = max(
                self.minimum_speed_mps,
                self.cruise_speed_mps * 0.6,
            )

        else:
            angle_speed_limit = self.minimum_speed_mps

        # Robustly preserve short genuine bends without allowing one isolated

        # three-point radius estimate to dominate the physical speed cap. For

        # each radius sample, take a local median over that sample and its

        # immediate neighbours, then select the tightest locally supported

        # radius. Unlike a global median, this keeps a short tight bend visible

        # even when most of the path is a long gentle curve.

        if radius_samples:
            radius_array = np.asarray(radius_samples, dtype=float)

            if len(radius_array) < 3:
                representative_radius_m = float(np.min(radius_array))

            else:
                locally_supported_radii = []

                for index in range(1, len(radius_array) - 1):
                    local_window = radius_array[index - 1 : index + 2]

                    locally_supported_radii.append(float(np.median(local_window)))

                representative_radius_m = min(locally_supported_radii)

            radius_speed_limit = math.sqrt(
                self.max_lateral_acceleration_mps2 * representative_radius_m
            )

            radius_speed_limit = max(
                radius_speed_limit,
                self.radius_speed_floor_mps,
            )

        else:
            radius_speed_limit = self.cruise_speed_mps

        return max(
            self.minimum_speed_mps,
            min(
                self.cruise_speed_mps,
                angle_speed_limit,
                radius_speed_limit,
            ),
        )

    def _speed_from_obstacles(
        self,
        perception: PerceptionResult,
        planned_waypoints: tuple[Point2D, ...] | None = None,
        *,
        corridor_path: tuple[Point2D, ...] | None = None,
    ) -> float:
        """Reduce speed according to the nearest valid detected object.

        Every threshold below compares a bumper clearance, not a range:
        clearance = forward distance - front_overhang_m, i.e. the ground
        distance between the front bumper and the nearest face of the object.
        With the default front_overhang_m = 0.0 the clearance equals the
        forward distance and every legacy behaviour is unchanged.

        When the perception result carries a range scan, the detections are
        first fused with it (see fuse_range_scan): associated detections adopt
        the range geometry, unassociated ones keep their camera geometry
        (fail-closed), and in-corridor range obstacles that no camera detection
        explains become obstacles of their own.

        Stop entry is inclusive at ``stop_distance_m``. While a stop is

        active and hysteresis is greater than zero, release occurs when the

        nearest valid obstacle distance is greater than or equal to

        ``stop_distance_m + stop_hysteresis_m``.

        A limited number of consecutive frames without a valid distance are

        treated as temporary detection dropouts. During that grace period an

        active stop is retained. Once the configured missed-frame allowance is

        exceeded, the obstacle is treated as genuinely absent and the stop is

        released.

        With zero hysteresis, the stop threshold remains inclusive: a distance

        exactly equal to ``stop_distance_m`` still produces a stop.

        ``obstacle_envelope_decel_mps2`` (default None, i.e. off) adds a kinematic

        envelope on top of the rule: a moving target is capped by

        ``sqrt(2 a max(0, clearance - stop_distance_m))``. It only tightens.

        """

        # PR #5 supplies a current-lane hazard subset. None means the producer

        # is legacy and the planner must fall back to its own lane filtering.

        # When following a selected navigation/lane-change path, use the raw

        # detections so target-lane vehicles are not discarded upstream.

        filtered = getattr(perception, "hazard_detections", None)

        detections = (
            perception.detections if planned_waypoints is not None or filtered is None else filtered
        )

        # Range-scan fusion happens here, once per cycle and before any
        # threshold. It uses the path corridor of this cycle even when the
        # camera detections below are filtered against the lane boundaries.
        detections, self.last_range_fusion = self._fuse_range_scan(
            perception,
            detections,
            corridor_path if corridor_path is not None else planned_waypoints,
        )
        if self.parking_obstacle_admission is not None:
            detections = self.parking_obstacle_admission(
                detections,
                corridor_path if corridor_path is not None else planned_waypoints,
            )

        # (detection, reason) for every detection this cycle treats as an
        # obstacle. The reason is diagnostic only -- nothing below reads it --
        # but it is the only way to tell a real path-projection verdict from a
        # fail-closed one after the fact.
        overlapping = []
        for detection in detections:
            if (
                detection.distance_m is None
                or not math.isfinite(float(detection.distance_m))
                or float(detection.distance_m) < 0.0
            ):
                continue
            if planned_waypoints is not None:
                is_overlapping, reason = self._obstacle_overlaps_path_detail(
                    detection, planned_waypoints
                )
            elif filtered is not None:
                # The producer already applied the current-lane rule.
                is_overlapping, reason = True, OVERLAP_REASON_LANE_FILTER
            else:
                is_overlapping = self._obstacle_overlaps_lane(
                    detection, perception.lane_result
                )
                reason = OVERLAP_REASON_LANE_FILTER
            if is_overlapping:
                overlapping.append((detection, reason))
        distances = [
            float(detection.distance_m) for detection, _reason in overlapping
        ]
        # Diagnostic only: which detection actually gated the speed.
        nearest_overlap, nearest_overlap_reason = min(
            overlapping,
            key=lambda item: float(item[0].distance_m),
            default=(None, None),
        )
        # Fail-closed overlaps are the ones the cycle could not decide from the
        # path geometry. The envelope then applies to them exactly as it does to
        # confirmed ones, so their count is worth recording.
        self.last_fail_closed_overlap_count = sum(
            1 for _detection, reason in overlapping
            if reason.startswith(FAIL_CLOSED_REASON_PREFIX)
        )
        self.last_obstacle_nearest = (None if nearest_overlap is None else {
            "class_name": nearest_overlap.class_name,
            "distance_m": float(nearest_overlap.distance_m),
            "lateral_bounds_m": (None if nearest_overlap.lateral_bounds_m is None
                                 else [float(v) for v in nearest_overlap.lateral_bounds_m]),
            "confidence": float(nearest_overlap.confidence),
            # Near-field diagnostics: False means distance_m is only an upper
            # bound because the ground contact is below the frame.
            "ground_contact_visible": getattr(nearest_overlap,
                                              "ground_contact_visible", None),
            "truncated_left": getattr(nearest_overlap, "truncated_left", None),
            "truncated_right": getattr(nearest_overlap, "truncated_right", None),
            # The metric fields are a forward distance from the rear axle; the
            # stop / slow rules compare clearance_m instead.
            "forward_m": float(nearest_overlap.distance_m),
            "clearance_m": float(nearest_overlap.distance_m) - self.front_overhang_m,
            "geometry_source": getattr(nearest_overlap, "geometry_source", "camera"),
            "corridor_confirmed": bool(
                getattr(nearest_overlap, "corridor_confirmed", False)),
            # Why this detection counted as an overlap: corridor_confirmed,
            # path_projection, lane_filter, or one of the fail_closed_* reasons.
            "overlap_reason": nearest_overlap_reason,
            "overlapping_count": len(overlapping),
            "detection_count": len(detections),
            # Freshness travels with the observation, not with the control cycle: a
            # detector result reused on a later control step is not new evidence and
            # must not be counted as a fresh hold.
            "is_fresh": bool(getattr(nearest_overlap, "is_fresh", True)),
            "observed_at": _finite_or_none(getattr(nearest_overlap, "observed_at", None)),
        })

        if nearest_overlap is not None and bool(getattr(nearest_overlap, "is_fresh", True)):
            fresh_stamp = _finite_or_none(getattr(nearest_overlap, "observed_at", None))
            if fresh_stamp is not None:
                self._obstacle_last_fresh_stamp = float(fresh_stamp)

        if not distances:
            if self._obstacle_stop_active:
                if self._obstacle_missed_frames < self.max_obstacle_missed_frames:
                    self._obstacle_missed_frames += 1

                    return 0.0

                self._obstacle_stop_active = False

                self._obstacle_missed_frames = 0

                return self.cruise_speed_mps

            self._obstacle_missed_frames = 0

            return self.cruise_speed_mps

        self._obstacle_missed_frames = 0

        # Every comparison below is a bumper clearance, so an object whose
        # nearest face is front_overhang_m ahead of the rear axle is a stop.
        nearest_clearance = min(distances) - self.front_overhang_m

        # Stop entry takes precedence, including the exact stop threshold.

        if nearest_clearance <= self.stop_distance_m:
            self._obstacle_stop_active = True

            return 0.0

        stop_release_distance = self.stop_distance_m + self.stop_hysteresis_m

        if self._obstacle_stop_active:
            if nearest_clearance < stop_release_distance:
                return 0.0

            # Equality at the release threshold releases the stop.

            self._obstacle_stop_active = False

        if nearest_clearance >= self.slow_distance_m:
            base_speed = self.cruise_speed_mps
        else:
            ratio = (nearest_clearance - self.stop_distance_m) / (
                self.slow_distance_m - self.stop_distance_m
            )

            reduced_speed = self.cruise_speed_mps * ratio

            base_speed = max(
                self.minimum_speed_mps,
                reduced_speed,
            )

        return self._apply_obstacle_envelope(base_speed, nearest_clearance)

    def _apply_obstacle_envelope(self, speed_mps: float, clearance_m: float) -> float:
        """Cap a non-zero obstacle speed with the kinematic stopping envelope.

        With obstacle_envelope_decel_mps2 set to a, the returned target never
        exceeds sqrt(2 * a * max(0, clearance - stop_distance_m)): the speed from
        which the remaining bumper clearance can still be brought to the stop
        distance at deceleration a. It is applied after the rule above, so it can
        only lower a moving target:

        * it never raises a speed (min with the rule's own output);
        * it never releases a stop - the stop branch and the hysteresis release
          branch return before it, so a stopped car stays stopped;
        * it reaches exactly 0 at clearance == stop_distance_m, i.e. at the same
          point the stop rule engages;
        * the minimum_speed_mps floor still shapes the rule's own slow-band
          output, but the envelope may command a lower speed (down to 0), which
          is exactly what a stopping envelope is for.
        """
        decel = self.obstacle_envelope_decel_mps2
        if decel is None:
            return speed_mps
        envelope = math.sqrt(
            2.0 * decel * max(0.0, clearance_m - self.stop_distance_m)
        )
        return min(speed_mps, envelope)

    def _hold_state(
        self,
        perception: PerceptionResult,
        *,
        now_s: float,
        obstacle_speed: float,
        traffic_speed: float,
        perception_is_stale: bool,
        lane_change_hold: bool,
    ) -> dict:
        """Read-only: which constraint commands zero speed, and is its evidence legal?

        A *legal traffic wait* is a stop this planner is imposing because of
        something it observed: a fresh in-path obstacle, a latched red/yellow
        signal seen within the evidence window, or a confirmed stop sign. Stale
        perception, a vision failure and a route failure are NOT legal waits: the
        caller must not pause a driving-phase clock for them.

        The obstacle evidence window covers the planner's own short missed-frame
        grace, so a one-frame detection dropout while stopped does not make a
        real obstacle look absent. Nothing here changes the speed target; it only
        reports what already happened.
        """
        nearest = self.last_obstacle_nearest or {}
        obstacle_stamp = _finite_or_none(nearest.get("observed_at"))
        if obstacle_stamp is None:
            obstacle_stamp = self._obstacle_last_fresh_stamp
        obstacle_age = (
            None if obstacle_stamp is None else float(now_s) - float(obstacle_stamp)
        )
        obstacle_hold = bool(
            obstacle_speed <= 1e-9
            and self._obstacle_stop_active
            and not perception_is_stale
            and obstacle_age is not None
            and 0.0 <= obstacle_age <= OBSTACLE_HOLD_EVIDENCE_S
        )

        red_age = (
            None if self._red_light_last_seen_s is None
            else float(now_s) - float(self._red_light_last_seen_s)
        )
        traffic_light_hold = bool(
            traffic_speed <= 1e-9
            and self._red_light_world_position is not None
            and not perception_is_stale
            and red_age is not None
            and 0.0 <= red_age <= TRAFFIC_HOLD_EVIDENCE_S
        )

        stop_sign_hold = bool(
            traffic_speed <= 1e-9
            and self._stop_sign_stop_active
            and not perception_is_stale
        )

        reasons = []
        if obstacle_hold:
            reasons.append("obstacle")
        if traffic_light_hold:
            reasons.append("traffic_light")
        if stop_sign_hold:
            reasons.append("stop_sign")
        return {
            "obstacle": obstacle_hold,
            "traffic_light": traffic_light_hold,
            "stop_sign": stop_sign_hold,
            "lane_change": bool(lane_change_hold),
            "perception_stale": bool(perception_is_stale),
            "obstacle_age_s": obstacle_age,
            "red_light_age_s": red_age,
            "legal_wait": bool(reasons),
            "reasons": reasons,
            "evidence_window_s": {
                "obstacle": OBSTACLE_HOLD_EVIDENCE_S,
                "traffic_light": TRAFFIC_HOLD_EVIDENCE_S,
            },
        }

    def _attribute_road_only_stop(self, stop_speed: float, *, now_s: float) -> None:
        """Attribute a road-only zero to the obstacle when it is at the rule's threshold.

        The corridor model collapses when an object fills the near field, so the
        fail-closed vision-loss curve can produce the final zero a few centimetres
        before the obstacle rule's own stop distance. The vehicle is still held by
        the obstacle; the trace records both facts instead of pretending the rule
        fired. This only classifies an existing zero: it never changes a speed.
        """
        hold = self.last_hold if isinstance(self.last_hold, dict) else {}
        hold.pop("obstacle_stop_mechanism", None)
        if float(stop_speed) > 1e-6:
            return
        nearest = self.last_obstacle_nearest or {}
        clearance = _finite_or_none(nearest.get("clearance_m"))
        if clearance is None:
            return
        stamp = _finite_or_none(nearest.get("observed_at"))
        if stamp is None:
            stamp = self._obstacle_last_fresh_stamp
        age = None if stamp is None else float(now_s) - float(stamp)
        if age is None or not 0.0 <= age <= OBSTACLE_HOLD_EVIDENCE_S:
            return
        if clearance > self.stop_distance_m + OBSTACLE_STOP_ATTRIBUTION_M:
            return
        hold["obstacle"] = True
        hold["obstacle_stop_mechanism"] = (
            "obstacle_rule" if self._obstacle_stop_active else "vision_loss_at_obstacle"
        )
        reasons = hold.setdefault("reasons", [])
        if "obstacle" not in reasons:
            reasons.append("obstacle")
        hold["legal_wait"] = True

    def _range_scan_skip_reason(self, scan, perception) -> str | None:
        """Return why this cycle's range scan must not be fused, else None.

        A scan is measurement data with its own timestamp: it can be older than
        the perception result that carries it. Fusing a stale scan could drop a
        live camera detection or invent a lidar obstacle from old geometry, so
        the budget is enforced here, before the extractor runs. A scan stamped
        later than its own perception result is rejected for the same reason.
        With max_perception_age_s unset (the default) the check is disabled and
        every pre-existing caller is unchanged.
        """
        if self.max_perception_age_s is None:
            return None
        try:
            scan_timestamp = float(scan.timestamp)
            perception_timestamp = float(perception.timestamp)
        except (TypeError, ValueError):
            return "scan_timestamp_invalid"
        if not (math.isfinite(scan_timestamp) and math.isfinite(perception_timestamp)):
            return "scan_timestamp_invalid"
        if scan_timestamp > perception_timestamp + 1e-9:
            return "scan_timestamp_in_future"
        if perception_timestamp - scan_timestamp > self.max_perception_age_s:
            return "scan_age_exceeded"
        return None

    def _fuse_range_scan(
        self,
        perception: PerceptionResult,
        detections,
        corridor_path,
    ):
        """Fuse this cycle's range scan into the detections, if there is one.

        Returns the detections to evaluate and the fusion diagnostics (None
        when the cycle carried no scan, so a scan-free cycle is unchanged).
        A scan outside the perception-age budget is reported as skipped and
        leaves every detection untouched (see _range_scan_skip_reason).
        """
        scan = getattr(perception, "range_scan", None)

        if scan is None:
            return tuple(detections), None

        skipped_reason = self._range_scan_skip_reason(scan, perception)
        if skipped_reason is not None:
            # Fail closed: the scan is not used for anything this cycle. Every
            # camera detection keeps its camera geometry, no lidar-only obstacle
            # is created, and the reason is published in the trace.
            scan_age_s = None
            try:
                candidate_age = float(perception.timestamp) - float(scan.timestamp)
            except (TypeError, ValueError):
                candidate_age = None
            if candidate_age is not None and math.isfinite(candidate_age):
                scan_age_s = candidate_age
            self.last_range_fusion = {
                "scan_timestamp_s": _finite_or_none(getattr(scan, "timestamp", None)),
                "perception_timestamp_s": _finite_or_none(
                    getattr(perception, "timestamp", None)),
                "scan_age_s": scan_age_s,
                "max_perception_age_s": self.max_perception_age_s,
                "beam_count": len(getattr(scan, "ranges_m", ())),
                "skipped_reason": skipped_reason,
            }
            return tuple(detections), self.last_range_fusion

        # Deferred import: group2_autonomy.perception pulls in the vision stack
        # (OpenCV), which a planner-only consumer such as the documentation
        # build does not install. Nothing imports it until a scan exists.
        from group2_autonomy.perception.range_obstacles import (
            RangeObstacleExtractor,
            fuse_range_scan,
        )

        if self._range_obstacle_extractor is None:
            self._range_obstacle_extractor = RangeObstacleExtractor(
                front_overhang_m=self.front_overhang_m,
                margin_m=self._obstacle_lane_margin_m,
                slow_distance_m=self._slow_distance_m,
                lidar_only_half_width_m=self._lidar_only_half_width_m,
            )

        return fuse_range_scan(
            scan=scan,
            detections=detections,
            camera_info=getattr(perception, "camera_info", None),
            path=corridor_path,
            extractor=self._range_obstacle_extractor,
        )

    def _obstacle_overlaps_path(
        self,
        detection: Detection,
        path: tuple[Point2D, ...],
        half_width_m: float = 1.75,
    ) -> bool:
        """Whether a detection overlaps the selected path corridor.

        Kept as the boolean entry point; the reason travelled with the answer
        is available from _obstacle_overlaps_path_detail.

        """
        return self._obstacle_overlaps_path_detail(
            detection, path, half_width_m
        )[0]

    def _obstacle_overlaps_path_detail(
        self,
        detection: Detection,
        path: tuple[Point2D, ...],
        half_width_m: float = 1.75,
    ) -> tuple[bool, str]:
        """Conservatively filter adjacent-lane objects using the selected path.

        ``distance_m`` is treated as forward distance in the ego frame. A path
        with fewer than two points is projected onto the ego-heading fallback
        corridor instead (see the branch below). A detection past the end of a
        real path is projected onto the tangent extension the range channel
        uses, with the same length and direction; only a detection past that
        extension, behind the path start, or without usable bounds fails
        closed.

        Returns ``(overlaps, reason)``, where reason is one of the
        OVERLAP_REASON_* constants. The reason never changes the boolean.

        """

        # A producer that already applied the corridor rule to the planned path
        # (the range obstacles do, with a point-to-polyline test that also
        # covers the path beyond its end) must not be re-projected onto a
        # shorter path: that would turn every object past the path end into a
        # fail-closed overlap.
        if getattr(detection, "corridor_confirmed", False):
            return True, OVERLAP_REASON_CORRIDOR_CONFIRMED

        if detection.lateral_bounds_m is None or detection.distance_m is None:
            return True, OVERLAP_REASON_NO_BOUNDS

        x = float(detection.distance_m)

        if len(path) < 2:
            # A degenerate path has no geometry to project onto. The range
            # channel already falls back to the ego heading in that case
            # (perception.range_obstacles.fallback_corridor_path: a straight
            # line along ego +x), so this channel projects onto the same line
            # instead of declaring every detection a threat. The line is
            # repeated here rather than imported because importing the
            # perception package pulls in the vision stack, which a
            # planner-only consumer does not install; it spans the extractor's
            # forward horizon, extension (slow distance + front overhang) plus
            # the front overhang.
            horizon_m = self._slow_distance_m + 2.0 * self.front_overhang_m
            if not math.isfinite(x) or x < 0.0:
                # The fallback line starts at the ego origin, so a detection
                # it cannot place (non-finite, or behind the ego) stays
                # fail-closed.
                return True, OVERLAP_REASON_SHORT_PATH
            if x > horizon_m:
                # Past the fallback horizon: fail closed, as before.
                return True, OVERLAP_REASON_BEYOND_PATH_END
            y = 0.0
        else:
            segments = [
                (a, b)
                for a, b in itertools.pairwise(path)
                if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]
            ]

            if not segments:
                xs = [point[0] for point in path]
                if x <= max(xs):
                    # Behind the start, or covered only by zero-length
                    # segments: still fail closed, with the reason this
                    # branch has always reported.
                    return True, OVERLAP_REASON_BEYOND_PATH_END
                extended = self._project_onto_tangent_extension(
                    detection, path, x, half_width_m
                )
                if extended is None:
                    # Past the end of the tangent extension as well.
                    return True, OVERLAP_REASON_BEYOND_PATH_END
                return extended, OVERLAP_REASON_PATH_PROJECTION_EXTENDED
            else:
                a, b = segments[0]

                y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])

        left, right = detection.lateral_bounds_m

        width = half_width_m + self.obstacle_lane_margin_m

        return (right >= y - width and left <= y + width), OVERLAP_REASON_PATH_PROJECTION

    def _project_onto_tangent_extension(
        self,
        detection: Detection,
        path: tuple[Point2D, ...],
        x: float,
        half_width_m: float,
    ) -> bool | None:
        """Overlap of a beyond-path-end detection with the tangent extension.

        The range channel extends the planned path by slow_distance_m +
        front_overhang_m along the last segment's tangent and then runs a
        point-to-polyline test against that extended polyline
        (perception.range_obstacles.path_with_tangent_extension, used by
        RangeObstacleExtractor.extract with extension_m = slow_distance +
        front_overhang). This camera-side projection must use exactly the same
        length and the same direction, so both channels agree on which
        detections lie on the road ahead. The two implementations are
        repeated rather than shared because importing the perception package
        pulls in the vision stack, which a planner-only consumer does not
        install; if one of them changes, the other must change with it.

        Returns None when the extension cannot place the detection: the last
        segment is degenerate or does not point forward, or the forward
        distance is past the end of the extension. The caller then keeps its
        previous fail-closed answer.
        """
        extension_m = self._slow_distance_m + self.front_overhang_m
        if extension_m <= 0.0 or not math.isfinite(extension_m):
            return None

        (x1, y1), (x2, y2) = path[-2], path[-1]
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            return None

        ux, uy = dx / length, dy / length
        if ux <= 0.0:
            # A tangent that does not move forward cannot cover a forward
            # distance past the path end.
            return None

        end_x = x2 + ux * extension_m
        if x > end_x:
            return None

        # Signed lateral offset from the extension line through the last path
        # point. The detection contributes the interval of lateral positions
        # it may occupy at this forward distance, so the corridor test is an
        # interval intersection, exactly like the in-path branch above.
        left, right = detection.lateral_bounds_m
        width = half_width_m + self.obstacle_lane_margin_m
        offset_left = ux * (left - y2) - uy * (x - x2)
        offset_right = ux * (right - y2) - uy * (x - x2)
        return offset_left <= width and offset_right >= -width

    def _obstacle_overlaps_lane(
        self,
        detection: Detection,
        lane: LaneResult | None,
    ) -> bool:
        """Return whether a detected object overlaps the current ego corridor.

        If lateral projection or usable lane boundaries are unavailable, keep

        the conservative legacy behaviour and treat the object as relevant.

        """

        if getattr(detection, "corridor_confirmed", False):
            return True

        lateral_bounds = detection.lateral_bounds_m

        if lateral_bounds is None or lane is None:
            return True

        if not lane.left_boundary or not lane.right_boundary:
            return True

        if detection.distance_m is None:
            return True

        forward_m = float(detection.distance_m)

        left_lateral_m = self._boundary_lateral_at_forward(
            lane.left_boundary,
            forward_m,
        )

        right_lateral_m = self._boundary_lateral_at_forward(
            lane.right_boundary,
            forward_m,
        )

        if left_lateral_m is None or right_lateral_m is None:
            return True

        lane_min_m = min(left_lateral_m, right_lateral_m)

        lane_max_m = max(left_lateral_m, right_lateral_m)

        object_min_m, object_max_m = lateral_bounds

        margin_m = self.obstacle_lane_margin_m

        return object_max_m >= lane_min_m - margin_m and object_min_m <= lane_max_m + margin_m

    @staticmethod
    def _boundary_lateral_at_forward(
        boundary: tuple[Point2D, ...],
        forward_m: float,
    ) -> float | None:
        """Interpolate one lane boundary at a requested forward distance."""

        finite_points = sorted(
            (
                (float(point_forward), float(point_lateral))
                for point_forward, point_lateral in boundary
                if (math.isfinite(float(point_forward)) and math.isfinite(float(point_lateral)))
            ),
            key=lambda point: point[0],
        )

        if not finite_points or not math.isfinite(forward_m):
            return None

        forward_values = np.asarray(
            [point[0] for point in finite_points],
            dtype=float,
        )

        lateral_values = np.asarray(
            [point[1] for point in finite_points],
            dtype=float,
        )

        return float(
            np.interp(
                forward_m,
                forward_values,
                lateral_values,
            )
        )

    def _approach_speed(self, distance_m: float, final_speed_mps: float = 0.0) -> float:
        """Kinematic approach cap with a configurable stand-off buffer."""

        remaining = max(0.0, distance_m - self.traffic_stop_buffer_m)

        return min(
            self.cruise_speed_mps,
            math.sqrt(
                final_speed_mps**2 + 2 * self.traffic_comfort_deceleration_mps2 * remaining,
            ),
        )

    def _clear_red_light_tracking(self) -> None:
        """Release the previously observed route-relevant red signal."""
        self._red_light_world_position = None
        self._red_light_heading = None
        self._red_light_last_seen_s = None
        self._red_light_last_distance_m = None
        self._red_light_signal_track_id = None
        self._red_light_map_verified = False
        self._red_light_candidate_id = None
        self._red_light_map_stop_line_position = None

    def release_red_light_stop(self, *, same_signal_confirmed: bool) -> bool:
        """Release a cached red restriction only after trusted confirmation.

        The caller must independently establish that the observed green
        belongs to the same route-relevant signal as the cached red.
        Distance agreement alone is not sufficient evidence of identity.
        """
        if not same_signal_confirmed:
            return False

        if self._red_light_world_position is None:
            return False

        self._clear_red_light_tracking()
        return True

    def _persistent_red_light_cap(
        self,
        perception: PerceptionResult,
        vehicle_state: VehicleState,
        red_distances: list[float],
        green_distances: list[float],
    ) -> float:
        """Preserve unresolved red-light restrictions conservatively.

        A tracked red signal is not released by observation timeout,
        an unassociated green observation, or a more distant red signal.
        Without reliable signal identity, green observations cannot
        automatically release the cached restriction. Release requires
        trusted external confirmation, a same-signal green, or front-bumper
        passage of the map stop line bound to the verified current-approach
        identity.  Passage of the distance-derived cached anchor is not
        evidence that the vehicle passed a real stop line.
        """
        now = float(perception.timestamp)
        finite_time = math.isfinite(now)

        tracked = self._red_light_world_position is not None
        remaining = None

        if tracked:
            anchor = self._red_light_world_position
            heading = self._red_light_heading
            assert anchor is not None and heading is not None

            dx = anchor[0] - vehicle_state.position[0]
            dy = anchor[1] - vehicle_state.position[1]
            remaining = dx * math.cos(heading) + dy * math.sin(heading)

            map_stop_line = self._red_light_map_stop_line_position
            map_remaining = None
            if self._red_light_map_verified and map_stop_line is not None:
                # The producer supplied the current approach's true painted
                # stop line together with the verified identity.  Measure the
                # front bumper against that fixed world point, not against the
                # cached distance estimate.
                map_remaining = (
                    (map_stop_line[0] - vehicle_state.position[0])
                    * math.cos(heading)
                    + (map_stop_line[1] - vehicle_state.position[1])
                    * math.sin(heading)
                    - self.front_overhang_m
                )

            if (
                map_remaining is not None
                and map_remaining < -self.RED_LIGHT_PAST_STOP_MARGIN_M
            ):
                # The real stop line is behind the front bumper.  This is the
                # only geometric release: it cannot fire while the vehicle is
                # still before or on the painted line, regardless of how far
                # the estimated anchor has drifted.
                self.last_red_light_release = {
                    "reason": "map_verified_stop_line_passed",
                    "signal_id": self._red_light_signal_track_id,
                    "cached_remaining_m": round(remaining, 2),
                    "map_stop_line_remaining_m": round(map_remaining, 2),
                    "map_stop_line_position_m": [
                        round(map_stop_line[0], 3),
                        round(map_stop_line[1], 3),
                    ],
                }
                self._clear_red_light_tracking()
                tracked = False
                remaining = None
            elif remaining < -self.RED_LIGHT_PAST_STOP_MARGIN_M:
                # The cached anchor is behind the vehicle, but there is no
                # usable map line (or the map line is still ahead).  Do not
                # infer passage from the estimate; keep the red and report the
                # exact reason.  A later same-signal green can still release.
                if not self._red_light_map_verified:
                    hold_reason = (
                        "estimated_anchor_past_line_without_verified_map_identity"
                    )
                elif map_stop_line is None:
                    hold_reason = "verified_identity_without_map_stop_line"
                else:
                    hold_reason = "map_stop_line_not_passed"
                self.last_red_light_hold = {
                    "reason": hold_reason,
                    "signal_id": self._red_light_signal_track_id,
                    "cached_remaining_m": round(remaining, 2),
                    "map_stop_line_remaining_m": (
                        None if map_remaining is None else round(map_remaining, 2)
                    ),
                    "map_verified": bool(self._red_light_map_verified),
                }
                remaining = max(remaining, 0.0)

        if red_distances:
            distance = min(red_distances)

            # Invalid or out-of-order observations must not bypass
            # the conservative red-light persistence fallback.
            last_seen = self._red_light_last_seen_s
            invalid_time = not finite_time or (
                tracked and (last_seen is None or not math.isfinite(last_seen) or now < last_seen)
            )

            if invalid_time:
                return 0.0

            if tracked:
                assert remaining is not None

                cached_distance = max(0.0, remaining)

                # Reobservations within the tolerance may refresh the
                # timestamp, but must never weaken the stopping constraint.
                if abs(distance - cached_distance) <= self.RED_LIGHT_REOBSERVATION_TOLERANCE_M:
                    self._red_light_last_seen_s = now

                    # A closer observation tightens the speed cap.
                    # A slightly farther observation cannot relax it.
                    if distance < cached_distance:
                        heading = vehicle_state.heading_rad
                        self._red_light_world_position = (
                            vehicle_state.position[0] + distance * math.cos(heading),
                            vehicle_state.position[1] + distance * math.sin(heading),
                        )
                        self._red_light_heading = heading
                        self._red_light_last_distance_m = distance

                    return self._approach_speed(min(distance, cached_distance))

                # A distant red must not replace the nearer restriction.
                # Even when that original red's observation has expired, its
                # world-anchored stop target still controls our approach.
                # Expiry is NOT a command to stop *immediately* tens of metres
                # before the crossing; the approaching speed cap reaches zero
                # only at the remembered stopping line. Do not refresh the
                # cached timestamp or substitute the unrelated distant red.
                if distance > cached_distance:
                    return self._approach_speed(cached_distance)

            # No tracked red, or a newly observed red is nearer.
            # Replace the cached restriction with the stricter one.
            heading = vehicle_state.heading_rad
            self._red_light_world_position = (
                vehicle_state.position[0] + distance * math.cos(heading),
                vehicle_state.position[1] + distance * math.sin(heading),
            )
            self._red_light_heading = heading
            self._red_light_last_seen_s = now
            self._red_light_last_distance_m = distance

            return self._approach_speed(distance)

        if not tracked:
            return self.cruise_speed_mps

        assert remaining is not None

        last_seen = self._red_light_last_seen_s
        if (
            not finite_time
            or last_seen is None
            or not math.isfinite(last_seen)
            or now < last_seen
        ):
            # Invalid or out-of-order timestamps are an actual sensing-clock
            # fault, not an ordinary lamp dropout. Remain fail-closed.
            return 0.0

        # A previously confirmed red remains restrictive even after the
        # observation timeout. Preserve its world-anchored stop line and the
        # same braking envelope instead of demanding an immediate full stop
        # dozens of metres before the junction. <=1 m still commands zero.
        # Only trusted same-signal green or passage of the anchor clears it.
        return self._approach_speed(max(0.0, remaining))

    def _bind_red_light_identity(
        self,
        red_signal_observations,
        remaining: float,
        *,
        anchor_changed: bool,
        vehicle_position: Point2D,
    ) -> None:
        """Bind the current stop anchor to red observations deterministically.

        Only observations within the existing 0.5 m reobservation tolerance
        can speak for the current anchor. A verified identity wins over an
        ambiguous candidate regardless of input order; an ambiguous candidate
        is a hint and never becomes a verified identity. A previous verified
        identity is retained when the frame only contains ambiguous copies at
        the same anchor, but is cleared when the anchor moved, when two
        different verified identities contend, or when a different verified
        identity replaces the current one at the same anchor.

        The map stop line is bound only with a verified identity *and* when
        its projection agrees with the anchor distance that identity owns.
        This keeps "the lamp identity is map-verified" separate from "the
        cached anchor is on that signal's painted stop line".
        """
        tolerant = [
            (distance, track_id, verified, candidate_id, stop_line)
            for distance, track_id, verified, candidate_id, stop_line
            in red_signal_observations
            if abs(distance - remaining)
            <= self.RED_LIGHT_REOBSERVATION_TOLERANCE_M
        ]
        if not tolerant:
            return
        if anchor_changed:
            self._red_light_signal_track_id = None
            self._red_light_map_verified = False
            self._red_light_candidate_id = None
            self._red_light_map_stop_line_position = None

        verified_ids = {
            track_id
            for _distance, track_id, verified, _candidate_id, _stop_line in tolerant
            if verified and track_id is not None
        }
        tracked_ids = {
            track_id
            for _distance, track_id, verified, _candidate_id, _stop_line in tolerant
            if not verified and track_id is not None
        }
        candidate_ids = {
            candidate_id
            for _distance, track_id, verified, candidate_id, _stop_line in tolerant
            if not verified and track_id is None and candidate_id is not None
        }
        stop_lines_by_id: dict[int, set[tuple[float, float]]] = {}
        for _distance, track_id, verified, _candidate_id, stop_line in tolerant:
            if verified and track_id is not None and stop_line is not None:
                stop_lines_by_id.setdefault(track_id, set()).add(stop_line)
        current_id = self._red_light_signal_track_id
        current_verified = self._red_light_map_verified

        def consistent_stop_line(track_id: int) -> Point2D | None:
            positions = stop_lines_by_id.get(track_id)
            heading = self._red_light_heading
            if not positions or len(positions) != 1 or heading is None:
                return None
            stop_line = next(iter(positions))
            projected = (
                (stop_line[0] - vehicle_position[0]) * math.cos(heading)
                + (stop_line[1] - vehicle_position[1]) * math.sin(heading)
                - self.front_overhang_m
            )
            if abs(projected - remaining) > self.RED_LIGHT_REOBSERVATION_TOLERANCE_M:
                return None
            return stop_line

        def bind_verified(track_id: int) -> None:
            self._red_light_signal_track_id = track_id
            self._red_light_map_verified = True
            self._red_light_candidate_id = None
            self._red_light_map_stop_line_position = consistent_stop_line(track_id)

        if len(verified_ids) == 1:
            verified_id = next(iter(verified_ids))
            if current_id is None or current_id == verified_id:
                bind_verified(verified_id)
            elif current_verified:
                # Two different confirmed identities claim this anchor.
                self._red_light_signal_track_id = None
                self._red_light_map_verified = False
                self._red_light_candidate_id = None
                self._red_light_map_stop_line_position = None
            else:
                # A verified map identity is stronger than a previous
                # track-only identity at the same anchor.
                bind_verified(verified_id)
            return

        if len(verified_ids) > 1:
            # Two different confirmed signals claim this anchor. Keep the
            # stop but not either identity.
            self._red_light_signal_track_id = None
            self._red_light_map_verified = False
            self._red_light_candidate_id = None
            self._red_light_map_stop_line_position = None
            return

        # No verified observation in this frame. A track-only identity is
        # still useful for the existing same-track + distance release path;
        # it is not promoted to map_verified and carries no map stop line.
        if tracked_ids:
            if current_verified and current_id is not None:
                # Never let a track-only copy erase a verified identity.
                self._red_light_map_verified = True
                self._red_light_candidate_id = None
                return
            if current_id in tracked_ids:
                self._red_light_signal_track_id = current_id
                self._red_light_map_verified = False
                self._red_light_map_stop_line_position = None
                self._red_light_candidate_id = None
                return
            if current_id is None and len(tracked_ids) == 1:
                self._red_light_signal_track_id = next(iter(tracked_ids))
                self._red_light_map_verified = False
                self._red_light_map_stop_line_position = None
                self._red_light_candidate_id = None
                return
            # Conflicting track-only identities, or a different one
            # replacing the current one at the same anchor: fail closed.
            self._red_light_signal_track_id = None
            self._red_light_map_verified = False
            self._red_light_map_stop_line_position = None
            self._red_light_candidate_id = None
            return

        if current_id is not None:
            # Ambiguous or untracked copies must not erase an already
            # confirmed identity for the same stopped-at anchor.
            self._red_light_signal_track_id = current_id
            self._red_light_map_verified = current_verified
            self._red_light_candidate_id = None
            return

        self._red_light_signal_track_id = None
        self._red_light_map_verified = False
        self._red_light_map_stop_line_position = None
        self._red_light_candidate_id = (
            next(iter(candidate_ids)) if len(candidate_ids) == 1 else None
        )

    def _speed_from_traffic_conditions(
        self,
        perception: PerceptionResult,
        vehicle_state: VehicleState,
    ) -> float:
        """Apply deterministic speed-limit, STOP-sign, and no-entry behaviour.

        Speed-limit signs are interpreted in km/h and converted to m/s. When

        multiple supported speed limits are present in one frame, the most

        restrictive limit is selected.

        A valid nearby STOP sign can latch a persistent stop. Missing, negative,

        or non-finite STOP distances are handled conservatively as stop requests.

        Once latched, the STOP remains active across perception dropouts until

        ``release_stop_sign_stop()`` is called explicitly.

        Traffic conditions reaching this method are assumed to have already

        passed upstream perception confidence filtering. This planner deliberately

        does not apply a second confidence threshold.

        """

        # Traffic-sign states are road speeds in km/h. Planner outputs use m/s.

        speed_limit_map = {
            "30": 30.0 / 3.6,
            "50": 50.0 / 3.6,
            "60": 60.0 / 3.6,
            "80": 80.0 / 3.6,
        }

        current_timestamp = float(perception.timestamp)

        if self._last_traffic_timestamp is not None:
            elapsed_s = current_timestamp - self._last_traffic_timestamp

            if (
                math.isfinite(elapsed_s)
                and elapsed_s > 0.0
                and self._tracked_stop_sign_distance_m is not None
            ):
                travelled_m = max(0.0, float(vehicle_state.speed_mps)) * elapsed_s

                self._tracked_stop_sign_distance_m = max(
                    0.0,
                    self._tracked_stop_sign_distance_m - travelled_m,
                )

        if math.isfinite(current_timestamp):
            self._last_traffic_timestamp = current_timestamp

        detected_speed_limits: list[float] = []

        speed_limit_evidence: list[dict] = []

        self._speed_limit_observations = []

        stop_sign_distances: list[float] = []

        stop_without_valid_distance = False

        no_entry_active = False

        signal_limits: list[float] = []
        red_distances: list[float] = []
        green_distances: list[float] = []
        # Distance is already a front-bumper gap here, just like the cached
        # world anchor. IDs are emitted only by the confirmed light tracker.
        red_signal_observations: list[
            tuple[float, int | None, bool, int | None, tuple[float, float] | None]
        ] = []
        green_signal_observations: list[tuple[float, int | None, bool]] = []
        self.last_red_light_release = None
        self.last_red_light_hold = None
        self.last_red_light_ignored = None
        self.last_yellow_dilemma_go_distance_m = None

        crossing_limits: list[float] = []

        for condition in perception.traffic_conditions:
            # Every traffic stop distance is a forward distance from the
            # vehicle origin. The rules below compare bumper gaps, so the
            # front overhang is removed exactly once, here, instead of in each
            # branch (red / yellow / STOP / crossing / red-light cache).
            # front_overhang_m defaults to 0, which leaves legacy callers
            # bit-identical.
            distance_m = condition.distance_m
            if distance_m is not None and math.isfinite(float(distance_m)):
                distance_m = max(0.0, float(distance_m) - self.front_overhang_m)

            # Collect supported speed limits first so multiple signs in one

            # frame are resolved independently of tuple ordering.

            if condition.condition_type == "speed_limit":
                speed_limit = speed_limit_map.get(condition.state)

                if speed_limit is not None:
                    # Only a current-frame observation may change the confirmed road
                    # limit.  A reused camera result keeps its original timestamp and
                    # is_fresh=False, so it can never start or advance the raise timer
                    # (and therefore can never manufacture a speed increase).
                    observation = {
                        "state": condition.state,
                        "limit_mps": speed_limit,
                        "confidence": float(condition.confidence),
                        "distance_m": distance_m,
                        "observed_at": condition.observed_at,
                        "is_fresh": bool(condition.is_fresh),
                        "track_id": getattr(condition, "sign_track_id", None),
                        "margin": getattr(condition, "sign_margin", None),
                    }
                    self._speed_limit_observations.append(observation)
                    if condition.is_fresh:
                        detected_speed_limits.append(speed_limit)
                        speed_limit_evidence.append(observation)
                        track_id = observation["track_id"]
                        if track_id is not None:
                            self._record_speed_limit_track(
                                track_id, observation, current_timestamp)

            elif condition.condition_type in {"traffic_light", "traffic_signal"}:
                state = condition.state.lower()
                distance = distance_m
                if (
                    distance is not None
                    and math.isfinite(float(distance))
                    and float(distance) >= 0.0
                ):
                    distance = float(distance)
                    if state in {"red", "yellow", "amber", "orange"}:
                        # A newly seen AMBER too close for a controlled stop
                        # is treated as permissive in the Webots city demo.
                        # This is a *first-observation* dilemma-zone decision,
                        # not a late release of an already latched red/amber.
                        # The normal physical red remains mandatory.
                        yellow = state != "red"
                        # A verified observation still reports the signal
                        # after the ego has crossed its painted stop line
                        # (typically while traversing the junction).  Such a
                        # line is behind the front bumper: it cannot govern a
                        # new approach and must not re-latch a vehicle that is
                        # already clearing the junction.  Unverified geometry
                        # is deliberately not used for this decision.
                        stop_line = condition.signal_stop_line_position_m
                        if condition.signal_map_verified and stop_line is not None:
                            hx = math.cos(vehicle_state.heading_rad)
                            hy = math.sin(vehicle_state.heading_rad)
                            map_gap = (
                                (stop_line[0] - vehicle_state.position[0]) * hx
                                + (stop_line[1] - vehicle_state.position[1]) * hy
                                - self.front_overhang_m
                            )
                            observed_front_gap = float(
                                condition.distance_m
                            ) - self.front_overhang_m
                            # Only suppress the observation when the producer's
                            # own distance and the supplied line describe the
                            # same point.  A mismatched tuple is not trusted to
                            # discard a red.
                            if (
                                map_gap < -self.RED_LIGHT_PAST_STOP_MARGIN_M
                                and abs(observed_front_gap - map_gap)
                                <= self.RED_LIGHT_REOBSERVATION_TOLERANCE_M
                            ):
                                self.last_red_light_ignored = {
                                    "reason": "map_stop_line_already_passed",
                                    "signal_id": condition.signal_track_id,
                                    "state": state,
                                    "map_stop_line_remaining_m": round(map_gap, 2),
                                    "observed_distance_m": round(distance, 2),
                                    "consistent": True,
                                }
                                continue
                        if (yellow and self.yellow_dilemma_zone_enabled
                                and self._red_light_world_position is None):
                            speed = max(0.0, float(vehicle_state.speed_mps))
                            # A fixed response delay plus a firm but finite
                            # 3.0 m/s² deceleration and the front-bumper
                            # stand-off. Do not demand an impossible stop a
                            # few metres from the line at road speed.
                            required_gap = (
                                speed * 0.35 + speed**2 / 6.0
                                + self.traffic_stop_buffer_m
                            )
                            # Stopping distance by itself made yellow far too
                            # permissive: at 10 m/s it allowed a first amber
                            # as far as ~23 m from the painted stop line,
                            # even with only a 2 s yellow interval. The ego
                            # could still enter the junction on RED.
                            #
                            # "Proceed on amber" is reserved for the last few
                            # metres *and* a short time-to-line. A slow or
                            # already stopped vehicle must never accelerate
                            # through an amber merely because its bumper is
                            # close to the stripe. An existing red/amber latch
                            # also always takes precedence.
                            time_to_line_s = distance / max(speed, 1e-6)
                            if (
                                speed >= 3.0
                                and distance <= self.yellow_go_max_bumper_gap_m
                                and time_to_line_s <= self.yellow_go_max_time_to_line_s
                                and distance < required_gap
                            ):
                                self.last_yellow_dilemma_go_distance_m = distance
                                continue
                        red_distances.append(distance)
                        red_signal_observations.append((
                            distance, condition.signal_track_id,
                            condition.signal_map_verified, condition.signal_candidate_id,
                            condition.signal_stop_line_position_m,
                        ))
                    elif state == "green":
                        green_distances.append(distance)
                        if condition.is_fresh and perception.is_fresh:
                            green_signal_observations.append((
                                distance, condition.signal_track_id,
                                condition.signal_map_verified,
                            ))
            elif condition.condition_type in {"pedestrian_crossing", "crosswalk"}:
                if condition.state.lower() in {"active", "detected", "present"}:
                    if distance_m is None:
                        crossing_limits.append(self.pedestrian_crossing_speed_mps)

                    elif distance_m <= self.slow_distance_m * 2:
                        crossing_limits.append(
                            max(
                                self.pedestrian_crossing_speed_mps,
                                self._approach_speed(
                                    distance_m, self.pedestrian_crossing_speed_mps
                                ),
                            )
                        )

            # A STOP-sign stop remains latched until explicitly released by the

            # mission or supervisory layer.

            elif condition.condition_type == "stop_sign" and condition.state == "active":
                if distance_m is None:
                    # Missing distance must not fail open. Continue processing

                    # the frame so other traffic conditions are order-independent.

                    stop_without_valid_distance = True

                    continue

                distance = float(distance_m)

                if not math.isfinite(distance) or distance < 0.0:
                    # Invalid STOP distances are handled conservatively rather

                    # than being ignored and allowing the vehicle to proceed.

                    stop_without_valid_distance = True

                    continue

                stop_sign_distances.append(distance)

            # The current local planner cannot select an alternative route.

            # Therefore, do not enter a road marked as no-entry.

            elif condition.condition_type == "no_entry" and condition.state == "active":
                no_entry_active = True

            # Mandatory-direction signs require intersection or route-candidate

            # information. The current local planner has only one local path,

            # so no path modification is applied here.

            elif condition.condition_type in (
                "mandatory_direction",
                "unknown_sign",
            ):
                continue

        # Resolve multiple same-frame speed limits deterministically. A more

        # restrictive limit takes effect immediately. A less restrictive limit

        # may optionally require temporal confirmation so a single edge-of-view

        # misclassification cannot cancel a valid lower limit.

        if detected_speed_limits:
            observed_speed_limit_mps = min(detected_speed_limits)

            active_speed_limit_mps = self._active_speed_limit_mps

            if (active_speed_limit_mps is None
                    or observed_speed_limit_mps <= active_speed_limit_mps + 1e-9):
                # A lower (or first) limit is a safety improvement: apply it now.

                self._update_active_speed_limit(
                    observed_speed_limit_mps,
                    current_timestamp,
                )

            else:
                # A higher limit is not applied from the live frame: the sign must
                # finish its pass first, so its complete label history is known.
                # Untracked producers (synthetic/legacy) keep the previous timer rule.

                untracked = [observation for observation in speed_limit_evidence
                             if observation.get("track_id") is None]

                if untracked:
                    untracked_candidate = min(
                        float(observation["limit_mps"])
                        for observation in untracked)

                    if untracked_candidate > active_speed_limit_mps + 1e-9:
                        self._update_active_speed_limit(
                            untracked_candidate,
                            current_timestamp,
                        )

                    else:
                        self._clear_pending_speed_limit()

                else:
                    self._clear_pending_speed_limit()

            self._prune_speed_limit_tracks(current_timestamp)

        elif getattr(perception, "is_fresh", True):
            # Only a *new* frame that does not show the sign cancels an unconfirmed
            # raise.  The control loop runs faster than the camera (reused results keep
            # their original timestamp and is_fresh=False); clearing on those cycles
            # would reset the confirmation timer between every camera frame and no
            # raise could ever be confirmed.
            self._clear_pending_speed_limit()

        # A raise is decided only from closed evidence: a track that has not been
        # observed for the settle interval. This runs on every cycle, including the
        # frames where no sign is visible.

        self._settle_speed_limit_tracks(current_timestamp)

        # Webots-only automatic release: the *same continuously tracked*
        # light must now be confirmed GREEN, with no contradictory red and
        # with a world-consistent stop-reference distance. Equal distance
        # without a track ID is expressly NOT a trusted signal identity.
        if (
            not red_distances
            and self._red_light_world_position is not None
            and self._red_light_heading is not None
            and self._red_light_signal_track_id is not None
        ):
            anchor = self._red_light_world_position
            heading = self._red_light_heading
            remaining = (
                (anchor[0] - vehicle_state.position[0]) * math.cos(heading)
                + (anchor[1] - vehicle_state.position[1]) * math.sin(heading)
            )
            matching_green = [
                (distance, verified)
                for distance, track_id, verified in green_signal_observations
                if (
                    # An identityless, ambiguity-constrained RED can only be
                    # cleared by a newly map-verified current-approach GREEN
                    # at the same world stop line. An unverified green or a
                    # cross-approach projection cannot satisfy this gate.
                    track_id == self._red_light_signal_track_id
                    and (
                        (self._red_light_map_verified and verified)
                        or abs(distance - remaining) <= 1.5
                    )
                )
            ]
            if matching_green:
                verified_release = (
                    self._red_light_map_verified
                    and any(verified for _, verified in matching_green)
                )
                self.last_red_light_release = {
                    "reason": (
                        "map_verified_same_signal_green" if verified_release
                        else "track_and_distance_verified_green"
                    ),
                    "signal_id": self._red_light_signal_track_id,
                    "cached_remaining_m": round(remaining, 2),
                    "observed_green_distance_m": round(matching_green[0][0], 2),
                }
                self.release_red_light_stop(same_signal_confirmed=True)

        # An ambiguity-constrained RED has no authenticated signal identity.
        # A single later GREEN can be an aliased cross-road detection, so do
        # not infer identity from equal stop-line distance alone. Require a
        # sustained sequence of fresh map-verified GREEN observations at one
        # site and an anchored stop line. Matching a retained map candidate
        # allows a shorter bounded confirmation while rolling; identityless
        # stops without a candidate still require the original 0.8 s
        # confirmation near stationary.
        identityless_anchor = (
            self._red_light_world_position is not None
            and self._red_light_heading is not None
            and self._red_light_signal_track_id is None
        )
        if identityless_anchor and not red_distances:
            # With a map candidate from the original red, a *matching*
            # independently verified green can be confirmed farther upstream.
            # Without that candidate, keep the cautious near-stop window.
            candidate_green = self._red_light_candidate_id is not None
            green_lookahead_m = 35.0 if candidate_green else 12.0
            green_distance_limit_m = 35.0 if candidate_green else 14.0
            anchor = self._red_light_world_position
            heading = self._red_light_heading
            assert anchor is not None and heading is not None
            remaining = (
                (anchor[0] - vehicle_state.position[0]) * math.cos(heading)
                + (anchor[1] - vehicle_state.position[1]) * math.sin(heading)
            )
            qualified = [
                (distance, track_id)
                for distance, track_id, verified in green_signal_observations
                if verified and track_id is not None
                and (self._red_light_candidate_id is None
                     or track_id == self._red_light_candidate_id)
                # A same-site map candidate supplies independent identity
                # evidence, so allow bounded drift between the original red
                # world anchor and the map's stop line (e.g. after lane change).
                # Without a candidate keep the old strict 0.5 m gate.
                and abs(distance - remaining) <= (
                    self.CANDIDATE_GREEN_ANCHOR_TOLERANCE_M
                    if self._red_light_candidate_id == track_id else 0.5
                )
                and 0.0 <= distance <= green_distance_limit_m
            ]
            fresh_time = float(perception.timestamp)
            if (
                len(qualified) == 1
                and len(green_signal_observations) == 1
                and len(green_distances) == 1
                and 0.0 <= remaining <= green_lookahead_m
                and math.isfinite(fresh_time)
            ):
                _, site_id = qualified[0]
                if (
                    site_id != self._identityless_green_site_id
                    or self._identityless_green_since_s is None
                    or self._identityless_green_last_seen_s is None
                    or fresh_time - self._identityless_green_last_seen_s > 0.65
                    or fresh_time < self._identityless_green_last_seen_s
                ):
                    self._identityless_green_site_id = site_id
                    self._identityless_green_since_s = fresh_time
                    self._identityless_green_observations = 1
                elif fresh_time > self._identityless_green_last_seen_s + 1e-6:
                    self._identityless_green_observations += 1
                self._identityless_green_last_seen_s = fresh_time
                if (
                    self._identityless_green_observations
                    >= (4 if self._red_light_candidate_id == site_id else 5)
                    and (
                        self._red_light_candidate_id == site_id
                        or float(vehicle_state.speed_mps) <= 0.5
                    )
                    and fresh_time - self._identityless_green_since_s
                    >= (0.25 if self._red_light_candidate_id == site_id else 0.8) - 1e-6
                ):
                    self.last_red_light_release = {
                        "reason": (
                            "sustained_same_candidate_green_rolling_release"
                            if self._red_light_candidate_id == site_id
                            and float(vehicle_state.speed_mps) > 0.5
                            else "sustained_verified_green_after_ambiguous_red"
                        ),
                        "signal_id": site_id,
                        "cached_remaining_m": round(remaining, 2),
                        "observed_green_distance_m": round(qualified[0][0], 2),
                    }
                    self.release_red_light_stop(same_signal_confirmed=True)
                    self._identityless_green_site_id = None
                    self._identityless_green_since_s = None
                    self._identityless_green_observations = 0
                    self._identityless_green_last_seen_s = None
            elif (
                not red_distances
                and not green_distances
                and self._identityless_green_last_seen_s is not None
                and math.isfinite(fresh_time)
                and 0 <= fresh_time - self._identityless_green_last_seen_s <= 0.65
            ):
                # YOLO may miss an otherwise confirmed bulb for one frame.
                # Keep evidence, but never count a missing frame as GREEN.
                pass
            else:
                self._identityless_green_site_id = None
                self._identityless_green_since_s = None
                self._identityless_green_observations = 0
                self._identityless_green_last_seen_s = None
        else:
            self._identityless_green_site_id = None
            self._identityless_green_since_s = None
            self._identityless_green_observations = 0
            self._identityless_green_last_seen_s = None

        previous_red_anchor = self._red_light_world_position
        signal_limits.append(
            self._persistent_red_light_cap(
                perception, vehicle_state, red_distances, green_distances
            )
        )
        # Bind the red-world anchor to the physical detection only when its
        # measured distance agrees with that actual anchor. A new unrelated
        # red cannot borrow the previous light's ID or release permission.
        if red_signal_observations and self._red_light_world_position is not None:
            anchor = self._red_light_world_position
            heading = self._red_light_heading
            assert heading is not None
            remaining = (
                (anchor[0] - vehicle_state.position[0]) * math.cos(heading)
                + (anchor[1] - vehicle_state.position[1]) * math.sin(heading)
            )
            anchor_changed = (
                previous_red_anchor is not None
                and math.hypot(
                    anchor[0] - previous_red_anchor[0],
                    anchor[1] - previous_red_anchor[1],
                ) > self.RED_LIGHT_REOBSERVATION_TOLERANCE_M
            )
            self._bind_red_light_identity(
                red_signal_observations,
                remaining,
                anchor_changed=anchor_changed,
                vehicle_position=vehicle_state.position,
            )
        traffic_speed_cap = min(signal_limits)

        if crossing_limits:
            traffic_speed_cap = min(traffic_speed_cap, min(crossing_limits))

        # No-entry takes priority and requests a safe stop.

        if no_entry_active:
            return 0.0

        # A STOP sign with a missing or invalid distance is treated

        # conservatively and latches the persistent STOP state.

        if stop_without_valid_distance:
            self._stop_sign_stop_active = True

            self._clear_pending_stop_sign()

        if stop_sign_distances:
            nearest_observed_stop_m = min(stop_sign_distances)

            # A genuinely close STOP remains fail-safe and latches immediately.

            # Farther observations must first be temporally confirmed before

            # they are allowed to seed persistent dropout tracking. This stops

            # a one-frame classifier mistake from making the vehicle brake to

            # zero long after the false STOP has left the perception output.

            if nearest_observed_stop_m <= self.stop_distance_m:
                self._stop_sign_stop_active = True

                self._tracked_stop_sign_distance_m = nearest_observed_stop_m

                self._clear_pending_stop_sign()

            elif nearest_observed_stop_m <= self.stop_sign_slow_distance_m:
                if self._tracked_stop_sign_distance_m is not None:
                    self._tracked_stop_sign_distance_m = min(
                        self._tracked_stop_sign_distance_m,
                        nearest_observed_stop_m,
                    )

                    self._clear_pending_stop_sign()

                elif self.stop_sign_confirmation_s <= 0.0:
                    self._tracked_stop_sign_distance_m = nearest_observed_stop_m

                    self._clear_pending_stop_sign()

                elif not math.isfinite(current_timestamp):
                    self._clear_pending_stop_sign()

                elif (
                    self._pending_stop_sign_since is None
                    or current_timestamp < self._pending_stop_sign_since
                ):
                    self._pending_stop_sign_since = current_timestamp

                    self._pending_stop_sign_distance_m = nearest_observed_stop_m

                else:
                    if self._pending_stop_sign_distance_m is None:
                        self._pending_stop_sign_distance_m = nearest_observed_stop_m

                    else:
                        self._pending_stop_sign_distance_m = min(
                            self._pending_stop_sign_distance_m,
                            nearest_observed_stop_m,
                        )

                    if (
                        current_timestamp - self._pending_stop_sign_since
                        >= self.stop_sign_confirmation_s
                    ):
                        self._tracked_stop_sign_distance_m = nearest_observed_stop_m

                        self._clear_pending_stop_sign()

            elif self._tracked_stop_sign_distance_m is None:
                self._clear_pending_stop_sign()

        elif self._tracked_stop_sign_distance_m is None:
            # Confirmation must be continuous. A dropout before acquisition

            # cancels the pending STOP, but a previously confirmed tracker is

            # deliberately retained.

            self._clear_pending_stop_sign()

        # Detection loss alone never releases a latched STOP.

        if self._stop_sign_stop_active:
            return 0.0

        # Start from the remembered speed limit if one exists.

        if self._active_speed_limit_mps is None:
            traffic_speed = self.cruise_speed_mps

        else:
            traffic_speed = min(
                self.cruise_speed_mps,
                self._active_speed_limit_mps,
            )

        traffic_speed = min(traffic_speed, traffic_speed_cap)

        # Once a STOP enters the slowing region, retain its estimated remaining

        # distance across short perception dropouts by subtracting ego travel.

        # This prevents a visible STOP at 20-40 m from disappearing before it

        # reaches the old 5 m latch threshold and failing open.

        if self._tracked_stop_sign_distance_m is not None:
            nearest_stop_sign = self._tracked_stop_sign_distance_m

        elif stop_sign_distances:
            nearest_stop_sign = min(stop_sign_distances)

        else:
            return traffic_speed

        # Stop when the STOP sign is sufficiently close and latch the stop.

        if nearest_stop_sign <= self.stop_distance_m:
            self._stop_sign_stop_active = True

            return 0.0

        # A distant STOP sign does not reduce speed yet.

        if nearest_stop_sign >= self.stop_sign_slow_distance_m:
            return traffic_speed

        # Gradually reduce speed while approaching the STOP sign.

        ratio = (nearest_stop_sign - self.stop_distance_m) / (
            self.stop_sign_slow_distance_m - self.stop_distance_m
        )

        reduced_speed = self.cruise_speed_mps * ratio

        stop_sign_speed = max(
            self.minimum_speed_mps,
            reduced_speed,
        )

        return min(
            traffic_speed,
            stop_sign_speed,
        )

    def _clear_pending_stop_sign(self) -> None:
        """Clear a STOP observation that has not yet been confirmed."""

        self._pending_stop_sign_distance_m = None

        self._pending_stop_sign_since = None

    def _clear_pending_speed_limit(self) -> None:
        """Clear an unconfirmed speed-limit increase."""

        self._pending_speed_limit_mps = None

        self._pending_speed_limit_since = None

    def _record_speed_limit_track(self, track_id: int, observation: dict,
                                  timestamp: float) -> None:
        """Accumulate the fresh, same-sign evidence used by a raise."""
        if not math.isfinite(timestamp):
            return
        entry = self._speed_limit_tracks.setdefault(track_id, {
            "labels": set(), "spans": {}, "last_seen_s": None, "blocked": False})
        entry["last_seen_s"] = float(timestamp)
        entry["labels"].add(str(observation["state"]))
        if len(entry["labels"]) > 1:
            # One physical sign that has been read as two different limits cannot
            # authorise a raise; it can still lower the limit.
            entry["blocked"] = True
        if (float(observation["confidence"]) >= self.SPEED_LIMIT_RAISE_MIN_CONFIDENCE
                and observation["distance_m"] is not None):
            distance = float(observation["distance_m"])
            span = entry["spans"].get(str(observation["state"]))
            if span is None:
                entry["spans"][str(observation["state"])] = [distance, distance]
            else:
                span[0] = min(span[0], distance)
                span[1] = max(span[1], distance)

    def _settle_speed_limit_tracks(self, timestamp: float) -> None:
        """Apply a raise only from a sign whose observation history is complete.

        A track is settled when it has not been observed for the settle interval.
        Its whole history is then known: if it ever produced a competing supported
        label it is ambiguous and cannot raise; otherwise a clean, high-confidence
        track that covered a real distance interval raises the limit.  A settled sign
        older than the last limit change is stale and is ignored.
        """
        if not math.isfinite(timestamp) or not self._speed_limit_tracks:
            return
        active = self._active_speed_limit_mps
        for track_id, entry in sorted(
                self._speed_limit_tracks.items(),
                key=lambda item: (item[1]["last_seen_s"] or 0.0, item[0])):
            if entry.get("settled"):
                continue
            last_seen = entry["last_seen_s"]
            if (last_seen is None
                    or timestamp - last_seen < self.SPEED_LIMIT_RAISE_SETTLE_S):
                continue
            entry["settled"] = True
            if entry["blocked"] or len(entry["labels"]) != 1:
                continue
            label = next(iter(entry["labels"]))
            value = self.SPEED_LIMIT_VALUES_MPS.get(label)
            if value is None:
                continue
            span = entry["spans"].get(label)
            if span is None or span[1] - span[0] < self.SPEED_LIMIT_RAISE_MIN_SPAN_M:
                continue
            if (self._active_speed_limit_since_s is not None
                    and last_seen < self._active_speed_limit_since_s):
                continue
            if active is None or value > active + 1e-9:
                self._active_speed_limit_mps = value
                self._active_speed_limit_since_s = float(timestamp)
                active = value
                self._clear_pending_speed_limit()

    def _prune_speed_limit_tracks(self, timestamp: float) -> None:
        if not math.isfinite(timestamp) or not self._speed_limit_tracks:
            return
        horizon = float(timestamp) - self.SPEED_LIMIT_TRACK_MEMORY_S
        self._speed_limit_tracks = {
            track_id: entry for track_id, entry in self._speed_limit_tracks.items()
            if entry["last_seen_s"] is None or entry["last_seen_s"] >= horizon}

    def reset_speed_limit_state(self) -> None:
        """Forget the confirmed road limit and any pending raise.

        Called at a task boundary (a new GO for this runtime, or a simulator reset) so a
        limit confirmed on the previous road cannot be inherited by the next task.  It
        deliberately does not touch a latched STOP or red light: those are safety states
        with their own explicit release.
        """
        self._active_speed_limit_mps = None
        self._active_speed_limit_since_s = None
        self._clear_pending_speed_limit()
        self._speed_limit_observations = []
        self._speed_limit_tracks = {}

    def _update_active_speed_limit(
        self,
        observed_speed_limit_mps: float,
        timestamp: float,
    ) -> None:
        """Update the persistent speed limit with asymmetric confirmation."""

        active_speed_limit_mps = self._active_speed_limit_mps

        if (
            active_speed_limit_mps is None
            or observed_speed_limit_mps <= active_speed_limit_mps
            or self.speed_limit_increase_confirmation_s <= 0.0
        ):
            if (active_speed_limit_mps is None
                    or observed_speed_limit_mps < active_speed_limit_mps - 1e-9):
                self._active_speed_limit_since_s = float(timestamp)

            self._active_speed_limit_mps = observed_speed_limit_mps

            self._clear_pending_speed_limit()

            return

        if (
            self._pending_speed_limit_mps != observed_speed_limit_mps
            or self._pending_speed_limit_since is None
            or timestamp < self._pending_speed_limit_since
        ):
            self._pending_speed_limit_mps = observed_speed_limit_mps

            self._pending_speed_limit_since = timestamp

            return

        if timestamp - self._pending_speed_limit_since >= self.speed_limit_increase_confirmation_s:
            self._active_speed_limit_since_s = float(timestamp)

            self._active_speed_limit_mps = observed_speed_limit_mps

            self._clear_pending_speed_limit()
