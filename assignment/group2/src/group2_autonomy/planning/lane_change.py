"""Conservative, simulator-independent lane-change trajectory generation.

This module requires explicit front AND rear target-lane clearance observations.
Missing rear sensing is not interpreted as an empty lane. Road marking legality
must be established upstream; the planner will not cross an unknown boundary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from group2_autonomy.core import NavigationGoal, Point2D


@dataclass(frozen=True)
class TargetLaneObservation:
    # Ego-relative signed perpendicular distance from the CURRENT pose to the
    # target lane centre (not a fixed manoeuvre-start offset), measured along
    # the target lane's left normal. Positive means the target centre is to
    # the left. This is a lane-normal value, not the vehicle-frame transverse
    # intercept: the intercept is d / cos(delta_lane), so the two differ by
    # d * (1 / cos(delta_lane) - 1), at most 5.8 cm in the recorded traces and
    # 7.7 cm at the 12 deg start limit. It decreases as the vehicle changes
    # lanes. Front and rear closing speeds/TTC are checked when actors occupy
    # the target lane; the upstream map layer must establish boundary permission.
    lateral_offset_m: float
    boundary_crossing_allowed: bool
    nearest_front_gap_m: float | None
    nearest_rear_gap_m: float | None
    lane_geometry_valid: bool = False
    observation_timestamp_s: float | None = None
    from_lane_id: str | None = None
    to_lane_id: str | None = None
    change_side: str | None = None
    front_coverage_valid: bool = False
    rear_coverage_valid: bool = False
    front_clear: bool = False
    rear_clear: bool = False
    front_closing_speed_mps: float | None = None
    rear_closing_speed_mps: float | None = None
    # Navigation request identity. Standalone planner clients may leave these
    # unset; NavigationPlannerBridge requires all of them for route changes.
    route_epoch: int | None = None
    edge_key: str | None = None
    from_waypoint_id: str | None = None
    to_waypoint_id: str | None = None
    boundary_permission_key: str | None = None
    observed_source_road_s_m: float | None = None
    observed_direction: str | None = None
    # Execution-phase evidence classification used by the hold/exit policy.
    # evidence_status is the builder denial for this cycle (None when the
    # observation qualified). geometry_internally_valid is True when every
    # non-visual geometry check passed, so "the camera disagrees" is
    # distinguishable from "the map/pose/truth contract failed".
    evidence_status: str | None = None
    geometry_internally_valid: bool = False
    visual_conflict_source: bool = False
    visual_conflict_target: bool = False
    # Camera-sample identity of the visual evidence behind this observation.
    visual_is_fresh: bool = False
    visual_frame_id: int | None = None
    # Source-lane (return) clearance, projected with the same rules as the
    # target-lane clearance above. Used only by the abort branch.
    source_front_gap_m: float | None = None
    source_rear_gap_m: float | None = None
    source_front_clear: bool = False
    source_rear_clear: bool = False
    source_front_coverage_valid: bool = False
    source_rear_coverage_valid: bool = False
    source_front_closing_speed_mps: float | None = None
    source_rear_closing_speed_mps: float | None = None


def _clearance_reason(gap, clear, coverage, minimum, closing_speed, side):
    """Classify one lane-clearance observation (shared by target and source).

    The producer has exactly two consistent shapes: no actor in the lane
    (gap=None, closing=None, clear=True) or an actor present (numeric gap,
    numeric closing, clear=False). A contradictory or loosely typed sample is
    rejected with the side's clearance_inconsistent reason rather than
    interpreted as clear, so an invalid combination can never authorise a
    lane change.
    """
    if coverage is not True:
        return f"{side}_coverage_invalid"
    if not isinstance(clear, bool):
        return f"{side}_clearance_inconsistent"
    if gap is None:
        if clear is not True:
            return f"{side}_clearance_unproven"
        if closing_speed is not None:
            return f"{side}_clearance_inconsistent"
        return None
    if clear is True:
        return f"{side}_clearance_inconsistent"
    if not _finite_number(gap) or float(gap) < 0:
        return f"{side}_gap_invalid"
    if float(gap) < minimum:
        return f"{side}_gap_below_minimum"
    if not _finite_number(closing_speed) or float(closing_speed) < 0:
        return f"{side}_closing_speed_invalid"
    if float(closing_speed) > 1e-9 and float(gap) / float(closing_speed) < 3.0:
        return f"{side}_ttc_below_3s"
    return None


def _finite_number(value: object) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (OverflowError, TypeError, ValueError):
        return False


def _timestamp_reason(stamp, current_time_s, max_age_s) -> str | None:
    """Validate one observation timestamp against an age limit (fail closed).

    Shared by the forward (target-lane) and the abort (source-lane) decision so
    neither can be authorised by an unusable age budget. A non-finite or
    negative ``max_age_s`` would make every observation look fresh, so it is
    rejected as an invalid contract value instead of meaning "no limit".
    """
    if not _finite_number(stamp) or not _finite_number(max_age_s) or float(max_age_s) < 0:
        return "observation_timestamp_invalid"
    if current_time_s is not None:
        if not _finite_number(current_time_s):
            return "planning_timestamp_invalid"
        if float(stamp) > float(current_time_s) + 0.02:
            return "observation_from_future"
        if float(current_time_s) - float(stamp) > float(max_age_s):
            return "observation_stale"
    return None


class LaneChangePlanner:
    def __init__(
        self,
        minimum_front_gap_m: float = 15.0,
        minimum_rear_gap_m: float = 15.0,
        lane_change_length_m: float = 25.0,
        minimum_return_gap_m: float = 8.0,
        arrival_lateral_tolerance_m: float = 1.5,
        arrival_sign_tolerance_m: float = 0.35,
    ) -> None:
        if not all(
            math.isfinite(value) and value > 0.0
            for value in (
                minimum_front_gap_m,
                minimum_rear_gap_m,
                lane_change_length_m,
                minimum_return_gap_m,
                arrival_lateral_tolerance_m,
                arrival_sign_tolerance_m,
            )
        ):
            raise ValueError("gap and trajectory length must be positive")

        self.minimum_front_gap_m = minimum_front_gap_m
        self.minimum_rear_gap_m = minimum_rear_gap_m
        self.lane_change_length_m = lane_change_length_m
        # An abort return is short (at most about 11 m) and slow, so it needs a
        # smaller free distance than a full 25 m lane change.
        self.minimum_return_gap_m = minimum_return_gap_m
        # Lateral tolerance that defines "the target lane centre has been
        # reached" for this manoeuvre. It is the same number the planner uses to
        # decide completion, and the sign rule below compares against it while a
        # frozen trajectory is executing.
        self.arrival_lateral_tolerance_m = float(arrival_lateral_tolerance_m)
        # How far past the target lane centre an execution-phase offset may go
        # before the SIGN check rejects it. The completion tolerance above says
        # "this is where the lane ends"; this one says "this reading is the
        # arrival transient, not a wrong-side observation". It must stay well
        # inside the corridor that still separates the two lanes: lane half
        # spacing 1.75 m - ego half width 0.865 m = 0.885 m, so 0.35 m keeps a
        # 0.535 m margin while covering the recorded arrival transient
        # (|offset| <= 0.0035 m in the issue #29 trace).
        self.arrival_sign_tolerance_m = float(arrival_sign_tolerance_m)

    def is_safe(
        self,
        observation: TargetLaneObservation,
        *,
        current_time_s: float | None = None,
        max_age_s: float = 0.15,
    ) -> bool:
        return self.denial_reason(
            observation, current_time_s=current_time_s, max_age_s=max_age_s
        ) is None

    def denial_reason(
        self,
        observation: TargetLaneObservation | None,
        *,
        current_time_s: float | None = None,
        max_age_s: float = 0.15,
        active_change: bool = False,
    ) -> str | None:
        """Return the same final safety decision used by ``is_safe`` for traces.

        ``active_change`` marks the execution phase of a manoeuvre whose
        trajectory is already frozen. It only relaxes the lateral SIGN check, and
        only while the observed offset is inside
        ``arrival_sign_tolerance_m``: see the comment on that check.
        """
        if observation is None:
            return "observation_missing"

        finite = _finite_number

        timestamp_reason = _timestamp_reason(
            observation.observation_timestamp_s, current_time_s, max_age_s
        )
        if timestamp_reason is not None:
            return timestamp_reason
        if (not isinstance(observation.from_lane_id, str) or not observation.from_lane_id
                or not isinstance(observation.to_lane_id, str) or not observation.to_lane_id
                or observation.from_lane_id == observation.to_lane_id
                or observation.change_side not in ("left", "right")):
            return "observation_lane_pair_invalid"
        if not observation.lane_geometry_valid:
            return "lane_geometry_invalid"
        if not finite(observation.lateral_offset_m):
            return "observation_lateral_offset_invalid"
        sign_wrong = (
            observation.change_side == "left" and observation.lateral_offset_m <= 1e-6
        ) or (
            observation.change_side == "right" and observation.lateral_offset_m >= -1e-6
        )
        # When a change is STARTED the sign proves the target lane lies in the
        # direction of the requested manoeuvre. During execution the frozen
        # trajectory already carries the car, and the offset shrinking through
        # zero means the target lane centre has been reached. Denying that
        # reading would brake a car that has arrived, so it is accepted while the
        # offset is inside the manoeuvre's lateral completion tolerance; every
        # other check (geometry, permission, gaps, TTC, fresh timestamp, lane
        # pair) still applies below.
        arrival_confirmed = (
            active_change
            and abs(observation.lateral_offset_m) <= self.arrival_sign_tolerance_m
        )
        if sign_wrong and not arrival_confirmed:
            return "observation_lateral_sign_invalid"
        if not observation.boundary_crossing_allowed:
            return "boundary_crossing_not_allowed"

        return (
            _clearance_reason(
                observation.nearest_front_gap_m, observation.front_clear,
                observation.front_coverage_valid, self.minimum_front_gap_m,
                observation.front_closing_speed_mps, "front",
            )
            or _clearance_reason(
                observation.nearest_rear_gap_m, observation.rear_clear,
                observation.rear_coverage_valid, self.minimum_rear_gap_m,
                observation.rear_closing_speed_mps, "rear",
            )
        )

    def return_is_safe(
        self,
        observation: TargetLaneObservation | None,
        *,
        current_time_s: float | None = None,
        max_age_s: float = 0.15,
    ) -> bool:
        """Return whether the source lane allows the abort return manoeuvre.

        The source-lane clearance is captured by the same observation cycle
        that decided the hold, so the return never starts on stale or
        incomplete coverage. Only the source gaps matter here: the return
        target is the source lane centre, not the target lane.
        """
        if observation is None:
            return False
        # Same timestamp contract as the forward decision: an unusable age
        # budget must deny the return, not authorise every old observation.
        if _timestamp_reason(observation.observation_timestamp_s, current_time_s, max_age_s):
            return False
        return not (
            _clearance_reason(
                observation.source_front_gap_m, observation.source_front_clear,
                observation.source_front_coverage_valid,
                self.minimum_return_gap_m,
                observation.source_front_closing_speed_mps, "source_front",
            )
            or _clearance_reason(
                observation.source_rear_gap_m, observation.source_rear_clear,
                observation.source_rear_coverage_valid,
                self.minimum_return_gap_m,
                observation.source_rear_closing_speed_mps, "source_rear",
            )
        )

    def plan(
        self,
        observation: TargetLaneObservation,
        *,
        spacing_m: float = 1.0,
        current_time_s: float | None = None,
    ) -> NavigationGoal | None:
        """Return a smooth ego-frame trajectory, or None if not demonstrably safe.

        Intended for a straight/locally aligned three-lane demonstration.
        Curved roads require a lane-centreline-based Frenet implementation.
        """
        if not math.isfinite(spacing_m) or spacing_m <= 0:
            raise ValueError("spacing_m must be positive")

        if not self.is_safe(observation, current_time_s=current_time_s):
            return None

        count = max(
            2,
            math.ceil(self.lane_change_length_m / spacing_m),
        )

        points: list[Point2D] = []

        for index in range(count + 1):
            t = index / count
            x = self.lane_change_length_m * t

            smooth = 10 * t**3 - 15 * t**4 + 6 * t**5

            points.append((x, observation.lateral_offset_m * smooth))

        return NavigationGoal(waypoints=tuple(points))
