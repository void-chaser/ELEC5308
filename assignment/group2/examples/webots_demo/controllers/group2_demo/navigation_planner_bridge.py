"""Gate typed navigation lane-change edges before handing geometry to control.

Navigation remains a planner input. A route edge is only a candidate: this
bridge requires an exact current observation and verifies BasicPlanner actually
started that exact request before it considers the navigation edge handed over.
"""

from __future__ import annotations

import math
import sys
from itertools import pairwise
from pathlib import Path
from typing import TYPE_CHECKING

from group2_autonomy.core import NavigationGoal, PlannedPath

if TYPE_CHECKING:
    from group2_autonomy.planning.lane_change import TargetLaneObservation

TOOLS_DIR = Path(__file__).resolve().parents[2] / 'tools'
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
from lane_change_map import directed_permission_ranges

if __package__:
    from .navigation_guidance import NavigationInstruction, RouteEdgeInstruction
else:
    from navigation_guidance import NavigationInstruction, RouteEdgeInstruction


ACTIVE = frozenset({'NAVIGATING', 'ARRIVAL_APPROACH'})

# Ordinary navigation may use the full validated local horizon (80 m by
# default), while an executing lane change retains its separate 8 m/s bound.
# Any explicitly configured navigation_max_speed_mps remains effective in
# BOTH regimes. A verified 80 m straight path permits ~14.76 m/s under the
# declared 1.5 m/s^2 design deceleration floor and 0.20 s delay.
# The geometric margin includes the conservative X extent of the Webots R2025a
# BmwX5 body collision boxes, localization error, and residual clearance.
# These are model assumptions, not proof of high-speed Webots brake performance.
NAVIGATION_MAX_SPEED_MPS = 25.0
LANE_CHANGE_EXECUTION_MAX_SPEED_MPS = 8.0
# Only typed junction left/right turns use this policy. change_left/right
# are independent manoeuvres with their own evidence and speed limits.
# 6 m/s (21.6 km/h) is the junction-turn target ceiling;
# Webots closed-loop driving must still verify stability and stopping distance.
JUNCTION_TURN_SPEED_MPS = 6.0
JUNCTION_TURN_APPROACH_MARGIN_M = 12.0
# City parking connectors are authored for a 1.6 m/s pull-in.
PARKING_SPEED_MPS = 1.6
PARKING_ENTRY_MARGIN_M = 2.0
JUNCTION_TURN_HEADING_RELEASE_RAD = math.radians(12.0)
BRAKING_DECELERATION_FLOOR_MPS2 = 1.5
CONTROL_DELAY_S = 0.20
FRONT_SWEEP_M = 3.6775
REAR_SWEEP_M = 0.8775
VEHICLE_BODY_WIDTH_M = 1.73
# Reserve an additional 0.25 m for the delayed BasicController response.
# The command-driven model showed only 0.66-0.74 m body clearance at
# blocked lane changes (required >=0.75 m). Move the actual braking
# envelope and waiting path upstream; do not relax the safety assertion.
# This is a conservative preliminary correction, pending model/Webots tests.
LOCALIZATION_ERROR_M = 0.60
WAIT_CLEARANCE_M = 0.45
GEOMETRIC_STOP_MARGIN_M = FRONT_SWEEP_M + LOCALIZATION_ERROR_M + WAIT_CLEARANCE_M
# Early takeover is allowed only with live safety evidence AND a map-approved
# 25 m execution sweep. This is not a relaxation of the stopping envelope.
MAX_NEW_CHANGE_EDGE_DISTANCE_M = 25.0
ACTIVE_CHANGE_END_TOLERANCE_M = 1.5


class NavigationPlannerBridge:
    """Adapt read-only navigation guidance to a planner without actuating."""

    def __init__(self, planner, *, navigation_max_speed_mps=NAVIGATION_MAX_SPEED_MPS):
        if (not isinstance(navigation_max_speed_mps, (int, float))
                or isinstance(navigation_max_speed_mps, bool)
                or not math.isfinite(float(navigation_max_speed_mps))
                or not 0.0 < float(navigation_max_speed_mps) <= NAVIGATION_MAX_SPEED_MPS):
            raise ValueError(f'navigation_max_speed_mps must be in (0, {NAVIGATION_MAX_SPEED_MPS:g}] m/s')
        self.planner = planner
        self.navigation_max_speed_mps = float(navigation_max_speed_mps)
        self.navigation_instruction = NavigationInstruction(status='WAITING_FOR_DESTINATION')
        self._authorized_change_edge: RouteEdgeInstruction | None = None
        self._authorized_instruction: NavigationInstruction | None = None
        self._authorized_start_source_s_m: float | None = None
        self._revoked_change_identity: tuple[int, str] | None = None
        self._revocation_reason: str | None = None
        self._completed_change_feedback: dict | None = None
        self.last_stopping_envelope_infeasible = False
        self.last_lane_change_gate_reason: str | None = None
        self.last_lane_change_gate: dict = {}
        self.last_junction_turn_speed_cap_mps: float | None = None
        self._junction_turn_hold_key: str | None = None
        self._junction_turn_hold_epoch: int | None = None

    def _execution_speed_cap(self) -> float:
        """Retain the lane-change cap without discarding a lower explicit limit."""
        return min(self.navigation_max_speed_mps, LANE_CHANGE_EXECUTION_MAX_SPEED_MPS)

    def set_instruction(self, instruction: NavigationInstruction) -> None:
        """Provide one immutable route snapshot for the next planning cycle."""
        if (instruction.status not in ACTIVE
                or instruction.route_epoch != self.navigation_instruction.route_epoch):
            self._junction_turn_hold_key = None
            self._junction_turn_hold_epoch = None
            self.last_junction_turn_speed_cap_mps = None
        self.navigation_instruction = instruction

    def pop_completed_change_edge(self) -> dict | None:
        """Consume one planner completion for NavigationAdvisor progress."""
        completed = self._completed_change_feedback
        self._completed_change_feedback = None
        return completed

    @property
    def active_change_request(self) -> dict | None:
        """Return the original request while its frozen world path is active."""
        edge = self._authorized_change_edge
        identity = getattr(self.planner, '_active_lane_change_identity', None)
        if (getattr(self.planner, 'lane_change_state', None) != 'EXECUTING'
                or edge is None
                or identity != (edge.route_epoch, edge.edge_key)):
            return None
        request = self._edge_request(edge, distance_to_m=0.0)
        request['execution_start_source_road_s_m'] = self._authorized_start_source_s_m
        return request

    @staticmethod
    def _edge_request(edge: RouteEdgeInstruction, *, distance_to_m: float) -> dict:
        return {
            'route_epoch': edge.route_epoch,
            'edge_key': edge.edge_key,
            'from_waypoint_id': edge.from_waypoint_id,
            'to_waypoint_id': edge.to_waypoint_id,
            'from_lane_id': edge.from_lane_id,
            'to_lane_id': edge.to_lane_id,
            'crossing_side': edge.crossing_side,
            'type': edge.edge_type,
            'distance_to_m': distance_to_m,
            'boundary_permission_key': edge.boundary_permission_key,
            'permission_range_m': edge.permission_range_m,
            'crossing_range_m': edge.crossing_range_m,
            'source_road_s_m': edge.source_road_s_m,
            'direction': edge.direction,
        }

    @staticmethod
    def _valid_route_edge(edge: RouteEdgeInstruction, instruction: NavigationInstruction,
                          *, require_current_epoch: bool = True) -> bool:
        expected_side = {'change_left': 'left', 'change_right': 'right'}.get(edge.edge_type)
        interval = edge.permission_range_m
        identity_valid = bool(
            edge.edge_type in ('change_left', 'change_right')
            and isinstance(edge.source_path_index, int)
            and not isinstance(edge.source_path_index, bool)
            and 1 <= edge.source_path_index < len(instruction.local_path_m) - 1
            and isinstance(edge.route_epoch, int)
            and not isinstance(edge.route_epoch, bool)
            and (not require_current_epoch or edge.route_epoch == instruction.route_epoch)
            and isinstance(edge.edge_key, str) and edge.edge_key
            and isinstance(edge.from_waypoint_id, str) and edge.from_waypoint_id
            and isinstance(edge.to_waypoint_id, str) and edge.to_waypoint_id
            and isinstance(edge.from_lane_id, str) and edge.from_lane_id
            and isinstance(edge.to_lane_id, str) and edge.to_lane_id
            and edge.from_lane_id != edge.to_lane_id
            and edge.crossing_side == expected_side
            and isinstance(edge.distance_to_m, (int, float))
            and math.isfinite(float(edge.distance_to_m)) and edge.distance_to_m >= 0.0
        )
        if not identity_valid or edge.boundary_permission_key is None:
            return identity_valid
        ranges = directed_permission_ranges(
            {'longitudinal_range_m': interval}, edge.direction
        )
        if ranges is None:
            return False
        start_range, crossing_range = ranges
        if edge.crossing_range_m is not None:
            try:
                if tuple(float(value) for value in edge.crossing_range_m) != crossing_range:
                    return False
            except (TypeError, ValueError, OverflowError):
                return False
        return bool(
            isinstance(edge.boundary_permission_key, str) and edge.boundary_permission_key
            and isinstance(interval, (tuple, list)) and len(interval) == 2
            and all(isinstance(value, (int, float)) and math.isfinite(float(value)) for value in interval)
            and float(interval[0]) < float(interval[1])
            and edge.direction in ('F', 'B')
            and isinstance(edge.source_road_s_m, (int, float))
            and math.isfinite(float(edge.source_road_s_m))
            and start_range[0] <= float(edge.source_road_s_m) <= start_range[1]
        )

    def _observation_matches_edge(self, observation, edge, current_time_s: float,
                                  *, active_change: bool = False) -> bool:
        if observation is None:
            self.last_lane_change_gate_reason = 'observation_missing'
            return False
        validation_instruction = (self._authorized_instruction
                                  if active_change and self._authorized_instruction is not None
                                  else self.navigation_instruction)
        if edge is None or not self._valid_route_edge(
            edge, validation_instruction, require_current_epoch=not active_change
        ):
            self.last_lane_change_gate_reason = 'route_edge_identity_or_permission_invalid'
            return False
        if (not edge.boundary_permission_key or edge.permission_range_m is None
                or edge.direction not in ('F', 'B') or edge.source_road_s_m is None):
            self.last_lane_change_gate_reason = 'directed_boundary_permission_missing'
            return False
        exact_fields = (
            ('route_epoch', edge.route_epoch),
            ('edge_key', edge.edge_key),
            ('from_waypoint_id', edge.from_waypoint_id),
            ('to_waypoint_id', edge.to_waypoint_id),
            ('from_lane_id', edge.from_lane_id),
            ('to_lane_id', edge.to_lane_id),
            ('change_side', edge.crossing_side),
            ('boundary_permission_key', edge.boundary_permission_key),
        )
        if any(getattr(observation, field, None) != expected for field, expected in exact_fields):
            self.last_lane_change_gate_reason = 'observation_request_identity_mismatch'
            return False
        observed_s = getattr(observation, 'observed_source_road_s_m', None)
        interval = edge.permission_range_m
        ranges = directed_permission_ranges(
            {'longitudinal_range_m': interval}, edge.direction
        )
        if ranges is None:
            self.last_lane_change_gate_reason = 'route_edge_identity_or_permission_invalid'
            return False
        source_start_range, crossing_range = ranges
        if edge.crossing_range_m is not None:
            try:
                crossing_range = tuple(float(value) for value in edge.crossing_range_m)
            except (TypeError, ValueError, OverflowError):
                self.last_lane_change_gate_reason = 'route_edge_identity_or_permission_invalid'
                return False
        observed_in_range = False
        directed_progress = None
        if isinstance(observed_s, (int, float)) and math.isfinite(float(observed_s)):
            travel_sign = 1.0 if edge.direction == 'F' else -1.0
            progress_origin = (
                self._authorized_start_source_s_m
                if active_change and self._authorized_start_source_s_m is not None
                else edge.source_road_s_m
            )
            directed_progress = travel_sign * (
                float(observed_s) - float(progress_origin)
            )
            if active_change:
                observed_in_range = crossing_range[0] <= float(observed_s) <= crossing_range[1]
            else:
                # The candidate waypoint must fit the full trajectory in the
                # map interval. The ego may still be up to 5.5 m upstream at
                # the waiting pose, so its observed station is checked against
                # the larger, evidence-backed full crossing interval.
                # A 25 m manoeuvre begins at the *current* car station, not
                # at the A* waypoint. An early start must therefore satisfy
                # the narrower trajectory-safe start range as well as the
                # full boundary interval.
                observed_in_range = (
                    crossing_range[0] <= float(observed_s) <= crossing_range[1]
                    and (abs(directed_progress) <= 5.5
                         or source_start_range[0] <= float(observed_s) <= source_start_range[1])
                )
        if (getattr(observation, 'observed_direction', None) != edge.direction
                or not isinstance(observed_s, (int, float))
                or not math.isfinite(float(observed_s))
                or not observed_in_range
                or (active_change and (directed_progress is None
                                       or directed_progress < -0.5
                                       or directed_progress > 25.0 + ACTIVE_CHANGE_END_TOLERANCE_M))
                or (not active_change
                    and not -MAX_NEW_CHANGE_EDGE_DISTANCE_M - 0.5
                    <= directed_progress <= 0.5)):
            self.last_lane_change_gate_reason = 'observation_outside_permission_interval'
            return False
        if edge.edge_type not in ('change_left', 'change_right'):
            self.last_lane_change_gate_reason = 'route_edge_not_a_lane_change'
            return False
        safety_planner = getattr(self.planner, 'lane_change_planner', None)
        denial_method = getattr(safety_planner, 'denial_reason', None)
        if denial_method is None:
            self.last_lane_change_gate_reason = 'planner_safety_gate_unavailable'
            return False
        try:
            # active_change=True: this edge is already executing, so the lateral
            # sign check no longer proves the manoeuvre direction (see
            # LaneChangePlanner.denial_reason). Starting a change still calls
            # the planner below with the default start semantics.
            reason = denial_method(
                observation, current_time_s=current_time_s,
                active_change=bool(active_change),
            )
        except (TypeError, ValueError, OverflowError):
            reason = 'observation_safety_gate_input_invalid'
        self.last_lane_change_gate_reason = reason
        return reason is None

    @staticmethod
    def _empty_path(timestamp: float) -> PlannedPath:
        # The controller applies full braking while keeping its existing
        # straight-ahead steering behaviour for a missing path.
        return PlannedPath(waypoints=(), target_speed_mps=0.0, timestamp=timestamp,
                           emergency_stop=True)

    @staticmethod
    def _admissible_speed(distance_to_edge_m: float) -> float:
        """Solve v*t + v^2/(2a) + margin <= distance to the route edge."""
        distance = float(distance_to_edge_m)
        usable = distance - GEOMETRIC_STOP_MARGIN_M
        if not math.isfinite(distance) or usable <= 0.0:
            return 0.0
        decel = BRAKING_DECELERATION_FLOOR_MPS2
        delay = CONTROL_DELAY_S
        return max(0.0, -decel * delay + math.sqrt(
            (decel * delay) ** 2 + 2.0 * decel * usable
        ))

    @staticmethod
    def _route_horizon_speed_cap(instruction: NavigationInstruction) -> float:
        """Bound speed by verified local route geometry and the design stop envelope.

        This does not validate stopping performance or extend the navigation
        horizon. Faster operation requires a longer valid horizon and testing.
        """
        points = instruction.local_path_m
        if len(points) < 2:
            return 0.0
        try:
            horizon = sum(
                math.hypot(float(end[0]) - float(start[0]),
                           float(end[1]) - float(start[1]))
                for start, end in pairwise(points)
            )
        except (TypeError, ValueError, OverflowError, IndexError):
            return 0.0
        if not math.isfinite(horizon):
            return 0.0
        return min(25.0, NavigationPlannerBridge._admissible_speed(horizon))

    def _junction_turn_speed_cap(self, instruction: NavigationInstruction) -> float:
        """Brake ahead of typed junction turns; never classify a lane change as a turn.

        Use a delayed braking envelope to reach at most 6 m/s before the
        junction. Hold the ceiling past the turn's source waypoint until the
        next route heading is aligned: local edges can disappear during a turn.
        """
        cap = math.inf
        # A later junction in the 80 m horizon must never keep the previous
        # junction's 6 m/s hold alive. Identify the held turn by its edge.
        held_turn_visible = False
        for edge in instruction.local_edges:
            # The route after a pending change has not been authorised yet.
            if edge.edge_type in ('change_left', 'change_right'):
                break
            if edge.edge_type not in ('left', 'right'):
                continue
            edge_identity = edge.edge_key or f'{edge.from_waypoint_id}->{edge.to_waypoint_id}'
            if (self._junction_turn_hold_key == edge_identity
                    and self._junction_turn_hold_epoch == instruction.route_epoch):
                held_turn_visible = True
            try:
                distance = float(edge.distance_to_m)
            except (TypeError, ValueError, OverflowError):
                cap = 0.0
                break
            if not math.isfinite(distance) or distance < 0.0:
                cap = 0.0
                break
            usable = max(0.0, distance - JUNCTION_TURN_APPROACH_MARGIN_M)
            decel = BRAKING_DECELERATION_FLOOR_MPS2
            delay = CONTROL_DELAY_S
            cap = min(cap, max(
                JUNCTION_TURN_SPEED_MPS,
                -decel * delay + math.sqrt(
                    (decel * delay) ** 2 + JUNCTION_TURN_SPEED_MPS ** 2
                    + 2.0 * decel * usable
                ),
            ))
            if (distance <= JUNCTION_TURN_APPROACH_MARGIN_M
                    and self._junction_turn_hold_key is None):
                # Latch one junction's identity. A later near junction must
                # not overwrite the still-pending turn's hold.
                self._junction_turn_hold_key = edge_identity
                self._junction_turn_hold_epoch = instruction.route_epoch
                held_turn_visible = True

        if self._junction_turn_hold_key is not None:
            if not held_turn_visible:
                heading_error = instruction.next_heading_error_rad
                if (heading_error is not None
                        and math.isfinite(float(heading_error))
                        and abs(float(heading_error)) <= JUNCTION_TURN_HEADING_RELEASE_RAD):
                    self._junction_turn_hold_key = None
                    self._junction_turn_hold_epoch = None
                else:
                    cap = min(cap, JUNCTION_TURN_SPEED_MPS)
            else:
                cap = min(cap, JUNCTION_TURN_SPEED_MPS)

        self.last_junction_turn_speed_cap_mps = None if math.isinf(cap) else cap
        return cap

    @staticmethod
    def _stopping_distance(speed_mps: float) -> float:
        speed = max(0.0, float(speed_mps))
        return (GEOMETRIC_STOP_MARGIN_M + speed * CONTROL_DELAY_S
                + speed * speed / (2.0 * BRAKING_DECELERATION_FLOOR_MPS2))

    @staticmethod
    def _source_hold_goal(instruction: NavigationInstruction,
                          edge: RouteEdgeInstruction) -> NavigationGoal | None:
        """Clip route geometry to a point 3 m before the candidate edge."""
        source_index = edge.source_path_index
        prefix = tuple(instruction.local_path_m[:source_index + 1])
        if len(prefix) < 2:
            return None
        source_path_distance = sum(
            math.hypot(end[0] - start[0], end[1] - start[1])
            for start, end in pairwise(prefix)
        )
        if not math.isfinite(source_path_distance):
            return None
        stop_distance = max(0.0, source_path_distance - GEOMETRIC_STOP_MARGIN_M)
        result = [prefix[0]]
        travelled = 0.0
        for start, end in pairwise(prefix):
            segment = math.hypot(end[0] - start[0], end[1] - start[1])
            if not math.isfinite(segment):
                return None
            if travelled + segment >= stop_distance:
                if segment <= 1e-9:
                    result.append(end)
                else:
                    ratio = (stop_distance - travelled) / segment
                    ratio = max(0.0, min(1.0, ratio))
                    result.append((start[0] + ratio * (end[0] - start[0]),
                                   start[1] + ratio * (end[1] - start[1])))
                break
            result.append(end)
            travelled += segment
        if len(result) == 1:
            result.append((0.0, 0.0))
        return NavigationGoal(waypoints=tuple(result))

    def _finish_active_change(self, edge: RouteEdgeInstruction, path: PlannedPath) -> PlannedPath:
        completed = getattr(self.planner, 'completed_lane_change_identity', None)
        expected = (edge.route_epoch, edge.edge_key)
        if getattr(self.planner, 'lane_change_state', None) == 'RETURNING':
            # The abort return owns its own frozen path; it never reports
            # completion for the change edge it is abandoning.
            return path
        if (getattr(self.planner, 'lane_change_state', None) == 'IDLE'
                and getattr(self.planner, 'aborted_lane_change_identity', None)
                == expected):
            self._authorized_change_edge = None
            self._authorized_instruction = None
            self._authorized_start_source_s_m = None
            self.last_lane_change_gate_reason = 'change_aborted_returned_to_source'
            return self._empty_path(path.timestamp)
        if (getattr(self.planner, 'lane_change_state', None) == 'IDLE'
                and completed == expected):
            # Do not release a following edge in the same cycle that completion
            # is first reported. NavigationAdvisor consumes this on the next tick.
            self._completed_change_feedback = {'route_epoch': edge.route_epoch,
                                               'edge_key': edge.edge_key}
            self._authorized_change_edge = None
            self._authorized_instruction = None
            self._authorized_start_source_s_m = None
            self._revoked_change_identity = None
            self._revocation_reason = None
            self.last_lane_change_gate_reason = 'change_completed_progress_feedback_pending'
            # Clearing the authorization above and reporting the completion is
            # what keeps a following edge out of this cycle. The manoeuvre itself
            # has just finished inside the target lane, so replacing the
            # planner's lane-following path with an empty one would turn every
            # normal completion into a one-cycle emergency stop; keep the path
            # and only cap its speed.
            path.target_speed_mps = min(path.target_speed_mps, self._execution_speed_cap())
            return path
        if getattr(self.planner, 'lane_change_state', None) != 'EXECUTING':
            self.last_lane_change_gate_reason = 'active_lane_change_identity_lost'
            return self._empty_path(path.timestamp)
        return path

    def _record_gate(self, edge, state, reason: str | None, speed_cap: float | None = None) -> None:
        self.last_lane_change_gate_reason = reason
        self.last_lane_change_gate = {
            'route_epoch': getattr(edge, 'route_epoch', None),
            'edge_key': getattr(edge, 'edge_key', None),
            'from_waypoint_id': getattr(edge, 'from_waypoint_id', None),
            'to_waypoint_id': getattr(edge, 'to_waypoint_id', None),
            'lane_pair': (getattr(edge, 'from_lane_id', None), getattr(edge, 'to_lane_id', None)),
            'direction': getattr(edge, 'direction', None),
            'side': getattr(edge, 'crossing_side', None),
            'boundary_permission_key': getattr(edge, 'boundary_permission_key', None),
            'permission_range_m': getattr(edge, 'permission_range_m', None),
            'crossing_range_m': getattr(edge, 'crossing_range_m', None),
            'source_road_s_m': getattr(edge, 'source_road_s_m', None),
            'distance_to_edge_m': getattr(edge, 'distance_to_m', None),
            'pose': getattr(state, 'position', None),
            'speed_mps': getattr(state, 'speed_mps', None),
            'speed_cap_mps': speed_cap,
            'reason': reason,
            'stopping_envelope_infeasible': self.last_stopping_envelope_infeasible,
            'planner_state': getattr(self.planner, 'lane_change_state', None),
            'authorization_revoked': self._revoked_change_identity,
            'revocation_reason': self._revocation_reason,
        }

    def plan(
        self,
        vehicle_state,
        perception,
        goal=None,
        lane_change_observation: TargetLaneObservation | None = None,
    ) -> PlannedPath:
        instruction = self.navigation_instruction
        timestamp = float(getattr(perception, 'timestamp', getattr(vehicle_state, 'timestamp', 0.0)))
        # Lane-change evidence freshness is judged on the planning clock, never on
        # the camera sample clock. With a gated camera period the reused frame is
        # up to one period older than the vehicle state the observation was built
        # from, so comparing the truth-packet stamp with the image stamp would
        # report observation_from_future every camera period and brake the car.
        gate_time_s = float(getattr(vehicle_state, 'timestamp', timestamp))
        if not math.isfinite(gate_time_s):
            gate_time_s = timestamp
        planner_state = getattr(self.planner, 'lane_change_state', None)
        # RETURNING is also an owned manoeuvre: the frozen return path must not
        # be treated as a fresh request for the same change edge.
        planner_active = planner_state in ('EXECUTING', 'RETURNING')
        self.last_stopping_envelope_infeasible = False
        # Gate reasons describe this planning cycle only. In particular, do
        # not carry an inactive-navigation reason into a newly active route.
        self.last_lane_change_gate_reason = None

        # An in-progress request owns a fixed world trajectory even if route
        # guidance is cancelled or replaced. Lost evidence brakes on that same
        # curve; it never invents a return-to-source trajectory.
        if planner_active:
            edge = self._authorized_change_edge
            identity = getattr(self.planner, '_active_lane_change_identity', None)
            valid_observation = False
            if planner_state == 'RETURNING':
                # The return manoeuvre runs on its own frozen path; no lane-change
                # observation is needed or accepted while it is active.
                lane_change_observation = None
            elif (edge is None or identity != (edge.route_epoch, edge.edge_key)):
                self._record_gate(edge, vehicle_state, 'active_lane_change_identity_unknown')
                path = self.planner.plan(
                    vehicle_state, perception, None,
                    observation_denial='active_lane_change_identity_unknown',
                )
                if not path.emergency_stop:
                    path.target_speed_mps = min(path.target_speed_mps, self._execution_speed_cap())
                return path
            elif instruction.status not in ACTIVE:
                self._revoked_change_identity = identity
                self._revocation_reason = 'navigation_cancelled'
                self.last_lane_change_gate_reason = 'navigation_cancelled_during_change_hold_fixed_path'
                valid_observation = False
            elif instruction.route_epoch != edge.route_epoch:
                self._revoked_change_identity = identity
                self._revocation_reason = 'route_epoch_replaced'
                self.last_lane_change_gate_reason = 'navigation_route_replaced_during_change_hold_fixed_path'
                valid_observation = False
            elif self._revoked_change_identity == identity:
                self.last_lane_change_gate_reason = 'lane_change_authorization_revoked_hold_fixed_path'
                valid_observation = False
            else:
                valid_observation = self._observation_matches_edge(
                    lane_change_observation, edge, gate_time_s, active_change=True
                )
            if not valid_observation:
                lane_change_observation = None
            if lane_change_observation is None:
                # Hand the rejection reason over so the planner's HOLD records
                # what actually failed instead of a blanket
                # 'observation_missing'.
                path = self.planner.plan(
                    vehicle_state, perception, None,
                    observation_denial=self.last_lane_change_gate_reason,
                )
            else:
                path = self.planner.plan(
                    vehicle_state, perception, None,
                    lane_change_observation=lane_change_observation,
                )
            path = self._finish_active_change(edge, path)
            if not path.emergency_stop:
                # RETURNING owns a frozen recovery path and must also respect
                # the explicit navigation limit and conservative execution cap.
                path.target_speed_mps = min(path.target_speed_mps, self._execution_speed_cap())
            self._record_gate(edge, vehicle_state, self.last_lane_change_gate_reason)
            return path

        if instruction.status not in ACTIVE:
            reason = ('route_progress_barrier_passed'
                      if instruction.progress_barrier_edge_key else 'navigation_not_active')
            self._record_gate(None, vehicle_state, reason)
            if instruction.progress_barrier_edge_key:
                self.last_lane_change_gate.update(
                    route_epoch=instruction.route_epoch,
                    edge_key=instruction.progress_barrier_edge_key,
                )
            return self._empty_path(timestamp)

        route_goal = instruction.to_navigation_goal()
        if route_goal is None:
            self._record_gate(None, vehicle_state, 'navigation_geometry_invalid_or_untyped')
            return self._empty_path(timestamp)

        first_change_edge = next(
            (edge for edge in instruction.local_edges
             if edge.edge_type in ('change_left', 'change_right')),
            None,
        )
        if first_change_edge is None:
            # An orphan observation is evidence, never a standalone route
            # request. Ordinary goals keep their existing planner behaviour.
            path = self.planner.plan(vehicle_state, perception, route_goal)
            # Ordinary route following: use an evidence-based cap derived from
            # the actual available local geometry. Lane-change branches retain
            # the conservative 8 m/s limit until their envelopes are validated.
            if instruction.status == 'ARRIVAL_APPROACH':
                path.target_speed_mps = min(
                    path.target_speed_mps, self.navigation_max_speed_mps,
                )
            else:
                path.target_speed_mps = min(
                    path.target_speed_mps, self.navigation_max_speed_mps,
                    self._route_horizon_speed_cap(instruction),
                )
            path.target_speed_mps = min(
                path.target_speed_mps, self._junction_turn_speed_cap(instruction),
            )
            self.last_lane_change_gate_reason = None
            self.last_lane_change_gate = {'reason': 'no_lane_change_edge_in_local_horizon'}
            return self._arrival_speed_limit(instruction, path)

        if not self._valid_route_edge(first_change_edge, instruction):
            self._record_gate(first_change_edge, vehicle_state, 'route_edge_identity_or_permission_invalid')
            return self._empty_path(timestamp)

        # The compatibility helper has already stripped points at and after
        # the change target. Clip again to the physical waiting position.
        safe_goal = self._source_hold_goal(instruction, first_change_edge)
        if safe_goal is None:
            self._record_gate(first_change_edge, vehicle_state, 'source_lane_wait_path_unavailable')
            return self._empty_path(timestamp)

        source_prefix = instruction.local_path_m[:first_change_edge.source_path_index + 1]
        geometry_distance = sum(
            math.hypot(end[0] - start[0], end[1] - start[1])
            for start, end in pairwise(source_prefix)
        )
        if not math.isfinite(geometry_distance):
            self._record_gate(first_change_edge, vehicle_state, 'source_path_distance_invalid')
            return self._empty_path(timestamp)
        # Use the smaller of the continuous route projection and the actual
        # geometry delivered to the planner. A route/index disagreement can
        # make the stopping envelope more conservative, never less.
        distance = min(float(first_change_edge.distance_to_m), geometry_distance)
        speed = float(getattr(vehicle_state, 'speed_mps', math.nan))
        if not math.isfinite(speed) or speed < 0.0:
            self._record_gate(first_change_edge, vehicle_state, 'vehicle_speed_invalid')
            return self._empty_path(timestamp)

        stopping_infeasible = self._stopping_distance(speed) > distance + 1e-6
        immediate = distance <= MAX_NEW_CHANGE_EDGE_DISTANCE_M
        # The source-lane STOP envelope applies while waiting for a change,
        # NOT after a fresh, exact, map-authorised change is able to take over.
        # Otherwise, a car at 6-8 m/s typically violates the STOP envelope
        # all the way from 20 m down to 5 m, defeating the verified 25 m
        # early-start corridor (seen in Webots logs at 19.95, 13.89, 9.31 m).
        # An early start still requires speed <= the validated execution cap,
        # a fresh matching observation, directed boundary permission, and the
        # planner's own collision/target-lane safety gate.
        early_takeover = distance > 5.0
        observation_ok = (
            immediate
            and (not early_takeover or speed <= self._execution_speed_cap())
            and self._observation_matches_edge(
                lane_change_observation, first_change_edge, gate_time_s,
            )
        )
        if not observation_ok:
            lane_change_observation = None
            if immediate and self.last_lane_change_gate_reason is None:
                self.last_lane_change_gate_reason = 'observation_not_qualified'

        # BasicPlanner may decline because a previous request is still latched.
        # It only sees the source-lane prefix here, so refusal cannot leak the
        # target-lane route through a plain NavigationGoal.
        if lane_change_observation is None:
            path = self.planner.plan(vehicle_state, perception, safe_goal)
        else:
            path = self.planner.plan(
                vehicle_state, perception, safe_goal,
                lane_change_observation=lane_change_observation,
            )

        expected_identity = (first_change_edge.route_epoch, first_change_edge.edge_key)
        planner_identity = getattr(self.planner, '_active_lane_change_identity', None)
        took_over = (getattr(self.planner, 'lane_change_state', None) == 'EXECUTING'
                     and planner_identity == expected_identity)
        if took_over:
            self._authorized_change_edge = first_change_edge
            self._authorized_instruction = instruction
            self._authorized_start_source_s_m = float(
                lane_change_observation.observed_source_road_s_m
            )
            self.last_lane_change_gate_reason = 'planner_accepted_exact_edge'
            path.target_speed_mps = min(path.target_speed_mps, self._execution_speed_cap())
            self._record_gate(first_change_edge, vehicle_state, self.last_lane_change_gate_reason)
            return path

        if getattr(self.planner, 'lane_change_state', None) == 'EXECUTING':
            # A different or unidentifiable request is already in control.
            self._record_gate(first_change_edge, vehicle_state, 'planner_active_request_mismatch')
            return PlannedPath(path.waypoints, 0.0, path.timestamp, emergency_stop=True)

        # PREPARING (not EXECUTING): seeing a lane-change edge in the long
        # guidance horizon must not immediately impose the 8 m/s execution cap.
        # Keep the stricter stop-before-edge envelope: until exact live safety
        # evidence authorises the manoeuvre the vehicle must be able to stop
        # before the candidate boundary. The route-horizon cap also remains.
        # The final 5 m still use the established execution-speed limit.
        # Verified changes can now start earlier (within 25 m); unverified
        # approaches keep the original stop-before-edge bound.
        speed_limit = min(
            self.navigation_max_speed_mps,
            self._route_horizon_speed_cap(instruction),
            self._admissible_speed(distance),
            self._junction_turn_speed_cap(instruction),
        )
        if distance <= 5.0:
            speed_limit = min(speed_limit, LANE_CHANGE_EXECUTION_MAX_SPEED_MPS)
        # Preserve emergency braking for a genuinely unsafe approach and
        # for a denied change at the final handoff. Moderate overspeed well
        # upstream is recoverable with the bounded source-lane speed cap;
        # treating it as an emergency deadlocks before the 25 m evidence gate.
        # A speed *cap* cannot guarantee a stop once the current vehicle
        # exceeds the delayed-braking envelope. The previous severe-only
        # threshold allowed ordinary proportional braking all the way through
        # the waiting clearance (13 command-driven regressions). The planner
        # has already had the chance to accept a fresh, authorised lane
        # change above; all remaining requests must stop before the edge.
        # Being stationary at the authorised source-lane waiting point is
        # a normal, recoverable hold, not an ongoing emergency. Keep the
        # emergency intervention only while the vehicle is actually moving.
        # This also lets fresh safety evidence restart a previously denied
        # manoeuvre without carrying a latched emergency flag.
        moving = speed > 0.08
        # Before the 25 m handoff, brake through the bounded speed cap
        # instead of deadlocking an otherwise recoverable approach.
        # At the final 3.5 m, invalid evidence must remain an emergency
        # even from rest; a normal waiting stop is further upstream.
        denied_at_handoff = (
            distance <= 3.5 and self.last_lane_change_gate_reason is not None
        )
        # Well upstream of the evidence gate, ordinary overspeed can recover
        # through bounded deceleration. A dramatically infeasible stop cannot:
        # preserve full emergency braking for the 25 m/s at 35 m design case.
        severe_overshoot = (
            moving and stopping_infeasible
            and self._stopping_distance(speed) > distance + max(20.0, distance)
        )
        if (moving and stopping_infeasible and immediate) or severe_overshoot or denied_at_handoff:
            self.last_stopping_envelope_infeasible = stopping_infeasible
            if stopping_infeasible and self.last_lane_change_gate_reason in (
                    None, 'observation_missing', 'observation_not_qualified'):
                self.last_lane_change_gate_reason = 'approach_stop_infeasible_emergency_brake'
            # At handoff, preserve the exact denial reason (missing, stale,
            # future, invalid timestamp, etc.) for diagnostics and regression
            # tests. The emergency stop is independent of the reason label.
            path = PlannedPath(path.waypoints, 0.0, path.timestamp, emergency_stop=True)
        else:
            if stopping_infeasible:
                self.last_stopping_envelope_infeasible = True
                if self.last_lane_change_gate_reason in (None, 'observation_missing',
                                                          'observation_not_qualified'):
                    self.last_lane_change_gate_reason = 'approach_decelerate_to_safe_speed'
            elif self.last_lane_change_gate_reason is None:
                self.last_lane_change_gate_reason = 'planner_did_not_take_over'
            path.target_speed_mps = min(path.target_speed_mps, speed_limit)
        self._record_gate(first_change_edge, vehicle_state,
                          self.last_lane_change_gate_reason, speed_limit)
        return self._arrival_speed_limit(instruction, path)

    @staticmethod
    def _arrival_speed_limit(instruction: NavigationInstruction, path: PlannedPath) -> PlannedPath:
        # Brake BEFORE the first typed parking edge, then retain the authored
        # bay-entry speed through the entire final turn.
        parking_edge = next((edge for edge in instruction.local_edges
                             if edge.edge_type == 'park'), None)
        if parking_edge is not None:
            distance = parking_edge.distance_to_m
            if (not isinstance(distance, (int, float))
                    or not math.isfinite(distance) or distance < 0):
                return NavigationPlannerBridge._empty_path(path.timestamp)
            decel = BRAKING_DECELERATION_FLOOR_MPS2
            delay = CONTROL_DELAY_S
            usable = max(0.0, distance - PARKING_ENTRY_MARGIN_M)
            parking_limit = max(
                PARKING_SPEED_MPS,
                -decel * delay + math.sqrt(
                    (decel * delay) ** 2 + PARKING_SPEED_MPS ** 2
                    + 2.0 * decel * usable),
            )
            path.target_speed_mps = min(path.target_speed_mps, parking_limit)
        if instruction.status != 'ARRIVAL_APPROACH':
            return path
        remaining = instruction.distance_to_destination_m
        if remaining is None or not math.isfinite(float(remaining)):
            return path
        speed_limit = math.sqrt(2.0 * BRAKING_DECELERATION_FLOOR_MPS2
                                * max(0.0, float(remaining) - 0.4))
        if speed_limit <= 0.01:
            return NavigationPlannerBridge._empty_path(path.timestamp)
        path.target_speed_mps = min(path.target_speed_mps, speed_limit)
        return path
