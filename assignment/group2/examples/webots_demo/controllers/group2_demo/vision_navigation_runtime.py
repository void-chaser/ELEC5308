"""Runtime for the normal vision-navigation demo entry.

One object owns the user request state (GO / STOP / status), the destination
plan, the accepted junction phase policy and the bounded parking phase.  The
planner sees it as its junction_path_policy: before GO it returns an explicit
hold, after GO it delegates to the accepted JunctionDrivePolicy on ordinary
roads and junctions, and to the separate ParkingPolicy only inside the declared
parking takeover region.

Safety semantics:

* before GO the executed path is empty and the target is zero;
* GO is accepted only while the vehicle is stationary, from the lane it really
  occupies, for a supported and executable destination;
* STOP latches. A later GO (including a stale one) is refused with
  restart_requires_reset, because this delivery only restarts after a simulator
  reset; STOP is effective in every parking phase;
* a road goal latches ARRIVED only when all junctions are complete, the lane,
  heading and front-distance contract hold, and the vehicle has been stationary
  for the hold; a parking goal latches PARKED only when the whole body is inside
  the declared bay at the declared heading with the declared clearances.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import replace
from pathlib import Path
from typing import Any

try:
    from . import (
        destination_coverage,
        destination_routes,
        junction_config,
        junction_plan,
        junction_policy,
        parking_destinations,
        parking_observation,
        parking_policy,
        road_only_calibration,
        sign_association,
        start_profiles,
        vision_navigation_config,
    )
except ImportError:  # pragma: no cover - direct-import test path
    import destination_coverage
    import destination_routes
    import junction_config
    import junction_plan
    import junction_policy
    import parking_destinations
    import parking_observation
    import parking_policy
    import road_only_calibration
    import sign_association
    import start_profiles
    import vision_navigation_config

STATE_WAITING = "WAITING_FOR_DESTINATION"
STATE_PREPARING = "PREPARING"
STATE_DRIVING = "DRIVING"
STATE_TRAFFIC_WAIT = "TRAFFIC_WAIT"
STATE_ARRIVED = "ARRIVED"
STATE_STOPPED = "STOPPED"
STATE_ERROR = "ERROR"
STATE_PARKING_APPROACH = "PARKING_APPROACH"
STATE_PARKING_CONFIRM = "PARKING_CONFIRM"
STATE_PARKING_EXECUTE = "PARKING_EXECUTE"
STATE_PARKED = "PARKED"
STATE_PARKING_FAILED = "PARKING_FAILED"

STOP_WAITING = "waiting_for_destination"
STOP_OPERATOR = "operator_stop"
STOP_ARRIVED = "arrived"
STOP_PARKED = "parked"
STOP_RESTART = "restart_requires_reset"

POLL_INTERVAL_S = 0.2
ARRIVAL_HOLD_S = 1.0
#: A road goal is complete when ALL junctions are handed back, the vehicle is on
#: the declared goal lane and the reference point rests at the front-margin
#: contract.  The tolerance is the declared route-end front tolerance plus a
#: 0.4 m sampling allowance; it is NOT a lane-width allowance.
ARRIVAL_STATION_TOL_M = 0.90
ARRIVAL_LATERAL_TOL_M = 1.00
ARRIVAL_HEADING_TOL_DEG = 12.0
PARKING_COMPLETE_HOLD_S = parking_destinations.PARKING_COMPLETE_HOLD_S
OCCUPANCY_MAX_AGE_S = 0.60
PARKING_TAKEOVER_LATERAL_M = parking_destinations.PARKING_APPROACH_MAX_LATERAL_M
PARKING_TAKEOVER_HEADING_DEG = parking_destinations.PARKING_APPROACH_MAX_HEADING_DEG
#: The takeover is refused (bounded stop) once the vehicle is this far past the
#: parking-lane entry; the authored manoeuvre is forward-only.
PARKING_TAKEOVER_DEADLINE_M = parking_destinations.PARKING_TAKEOVER_LATEST_M


class VisionNavigationRuntime:
    """GO/STOP/status plus destination planning for the normal demo entry."""

    def __init__(
        self,
        graph: dict[str, Any],
        *,
        graph_source: str = "",
        graph_sha256: str = "",
        bridge: Any = None,
        request_path: str | Path | None = None,
        environ: Any = None,
        arrival_hold_s: float = ARRIVAL_HOLD_S,
        occupancy_probe: Any = None,
        speed_profile: vision_navigation_config.SpeedProfile | None = None,
    ) -> None:
        environ = os.environ if environ is None else environ
        self.graph = graph
        self.bridge = bridge
        self.request_path = Path(request_path) if request_path else None
        self.router = destination_routes.DestinationRouter(
            graph, graph_source=graph_source, graph_sha256=graph_sha256)
        self.arrival_hold_s = float(arrival_hold_s)
        self.occupancy_probe_override = occupancy_probe
        self.state = STATE_WAITING
        self.stop_latched = False
        self.stop_reason: str | None = None
        self.plan = None
        self.policy = None
        self.parking = None
        self.parking_bay = None
        self.parking_active = False
        self.parking_failed = False
        self.parked = False
        self.route = None
        self.epoch = 0
        self.destination_id: str | None = None
        self.destination_kind: str | None = None
        self.classification: str | None = None
        self.error: dict[str, Any] | None = None
        self.arrived = False
        self.occurrences: tuple[dict[str, Any], ...] = ()
        self.requests: list[dict[str, Any]] = []
        self.last_request_id: str | None = None
        self._ui_request_counter = 0
        self._file_request_id: str | None = None
        self._last_poll_s: float | None = None
        self._last_cycle_s: float | None = None
        self._arrival_since_s: float | None = None
        self._parking_complete_since_s: float | None = None
        self._published: tuple | None = None
        self._last_status_s: float | None = None
        self.legal_wait_total_s = 0.0
        self.last_hold: dict[str, Any] = {}
        self.last_path_source: str | None = None
        self.last_station_m: float | None = None
        self.obstacle_snapshot: dict[str, Any] | None = None
        self.takeover: dict[str, Any] | None = None
        self._now_s: float | None = None
        self._parking_obstacle_since_s: float | None = None
        # Fault injection is opt-in, explicit and recorded.  The normal
        # launcher strips both variables; a controller started with the fault
        # variable but without the test switch records it as ignored.
        raw_fault = str(environ.get(
            vision_navigation_config.OCCUPANCY_FAULT_ENV) or "none")
        test_faults = (str(environ.get(
            vision_navigation_config.TEST_FAULTS_ENV) or "").strip() == "1")
        self.occupancy_test_faults = bool(test_faults)
        self.occupancy_fault = (
            raw_fault if test_faults
            and raw_fault in vision_navigation_config.OCCUPANCY_FAULTS else "none")
        self.occupancy_fault_requested = raw_fault
        self.start_profile = start_profiles.resolve_profile(environ)
        self.start_profile_requested = start_profiles.requested_profile_id(environ)
        #: Road-limit policy.  The launcher sets the variable; a direct Webots start falls back
        #: to the start profile's declaration.  An unknown value raises instead of guessing.
        self.speed_profile = (speed_profile if speed_profile is not None
                              else vision_navigation_config.resolve_speed_profile(
                                  environ,
                                  default=start_profiles.profile_speed_profile(
                                      self.start_profile)))
        #: Per-lane polyline cache for speed-sign road association.
        self._lane_points: dict[str, tuple[tuple[float, float], ...]] = {}
        #: Diagnostic record of the last speed-limit association pass.
        self.last_sign_association: dict[str, Any] = {
            "considered": 0, "accepted": 0, "rejected": 0, "records": []}
        self.coverage = destination_coverage.load_profile_coverage(
            graph_sha256, self.start_profile.id,
            path=destination_coverage.matrix_path_for_graph(graph))
        self.coverage_state = "loaded" if self.coverage else "missing_or_stale"
        self.allow_plan_only = bool(
            test_faults and str(environ.get(
                vision_navigation_config.ALLOW_PLAN_ONLY_ENV) or "").strip() == "1")
        self.plan_only_overrides: list[dict[str, Any]] = []

    # -- construction --------------------------------------------------------------

    @classmethod
    def from_environment(cls, *, bridge=None, graph=None, environ=None,
                         request_path: str | Path | None = None):
        environ = os.environ if environ is None else environ
        if graph is None:
            use_exit_selection = str(
                environ.get("GROUP2_VISION_NAV_BASE_GRAPH") or "").strip() != "1"
            graph, graph_source, graph_sha256 = junction_plan.load_graph(
                exit_selection=use_exit_selection)
        else:
            graph_source, graph_sha256 = "", ""
        path = request_path or environ.get(vision_navigation_config.REQUEST_ENV) or None
        return cls(graph, graph_source=graph_source, graph_sha256=graph_sha256,
                   bridge=bridge, request_path=path, environ=environ)

    # -- planner interface ---------------------------------------------------------

    def _hold_decision(self, reason: str, *, phase: str | None = None,
                       emergency: bool = False) -> Any:
        return junction_policy.JunctionPathDecision(
            path=(),
            path_source="none",
            speed_cap_mps=0.0,
            stop=True,
            emergency=emergency,
            stop_reason=reason,
            phase=phase or self.state,
            diagnostics={"vision_navigation": self.status_record()},
        )

    def set_drive_context(self, **context: Any) -> None:
        """Forward one perception cycle to the inner junction phase machine.

        The planner owns the runtime object, not the phase policy, so the
        context must cross this boundary explicitly.  Without it the inner
        policy would see an empty detection tuple and no observation stamp.
        """
        policy = self.policy
        setter = getattr(policy, "set_drive_context", None)
        if callable(setter):
            setter(**context)

    def set_detections(self, detections) -> None:
        policy = self.policy
        setter = getattr(policy, "set_detections", None)
        if callable(setter):
            setter(detections)

    def update(self, *, vehicle_state: Any, lane: Any, vision_path: Any,
               vision_valid: bool, vision_reason: str,
               observation_stamp: float) -> Any:
        """Called by BasicPlanner once per cycle before path selection."""
        try:
            stamp = float(vehicle_state.timestamp)
            if math.isfinite(stamp):
                self._now_s = stamp
        except (TypeError, ValueError, AttributeError):
            pass
        if self.parked or self.arrived:
            return self._hold_decision(
                STOP_PARKED if self.parked else STOP_ARRIVED)
        if self.stop_latched:
            return self._hold_decision(self.stop_reason or STOP_OPERATOR,
                                       emergency=self.stop_reason is not STOP_WAITING)
        if self.error is not None:
            return self._hold_decision(str(self.error.get("reason") or "error"))
        if self.policy is None:
            return self._hold_decision(STOP_WAITING)
        if self.parking_active:
            return self.parking.update(
                vehicle_state=vehicle_state, lane=lane, vision_path=vision_path,
                vision_valid=vision_valid, vision_reason=vision_reason,
                observation_stamp=observation_stamp)
        decision = self.policy.update(
            vehicle_state=vehicle_state,
            lane=lane,
            vision_path=vision_path,
            vision_valid=vision_valid,
            vision_reason=vision_reason,
            observation_stamp=observation_stamp,
        )
        if self.parking is not None and not self.parking_failed:
            takeover = self._maybe_take_over_parking(vehicle_state)
            if takeover is not None:
                return takeover
        return decision

    def _maybe_take_over_parking(self, state: Any) -> Any:
        """Enter the bounded parking phase only at the declared region.

        Requires: every junction handed back, the lane-continuous route's last
        exit lane is the bay approach lane, the ego inside the takeover window,
        and lateral/heading/speed inside the declared limits.  A later entry is
        refused: the authored manoeuvre is forward-only.
        """
        if self.plan is None or self.policy is None or self.parking is None:
            return None
        if self.policy.next_index < len(self.plan.segments):
            return None
        if self.policy.phase != junction_policy.PHASE_ROAD_LANE_KEEP:
            return None
        if self.policy.latched is not None:
            return None
        bay = self.parking_bay
        projection = self.parking.project_state(state)
        station = float(projection["station_m"])
        speed = float(getattr(state, "speed_mps", 0.0))
        lateral = float(projection["lateral_m"])
        heading_error = math.atan2(
            math.sin(float(state.heading_rad) - float(projection["path_heading_rad"])),
            math.cos(float(state.heading_rad) - float(projection["path_heading_rad"])))
        if station < self.parking.takeover_station:
            return None
        if station > self.parking.entry_station + PARKING_TAKEOVER_DEADLINE_M:
            return self._fail_parking(
                "parking_entry_passed",
                {"station_m": station, "entry_station_m": self.parking.entry_station})
        if (abs(lateral) <= PARKING_TAKEOVER_LATERAL_M
                and abs(heading_error) <= math.radians(PARKING_TAKEOVER_HEADING_DEG)
                and not self.stop_latched and bay.grid_status == "available"):
            self.parking_active = True
            self.takeover = {
                "at_station_m": station,
                "entry_station_m": self.parking.entry_station,
                "takeover_station_m": self.parking.takeover_station,
                "lateral_m": lateral,
                "heading_deg": math.degrees(heading_error),
                "speed_mps": speed,
                "approach_lane_id": bay.approach_lane_id,
                "bay_id": bay.destination_id,
                "source": parking_policy.SOURCE_PARKING_APPROACH,
            }
            self._publish(message=(
                f"Parking takeover at {station:.1f} m: bay {bay.destination_id} on "
                f"{bay.road_id}, approach {bay.approach_lane_id}."))
            return self.parking.update(
                vehicle_state=state, lane=None, vision_path=(), vision_valid=False,
                vision_reason="parking_takeover",
                observation_stamp=float(state.timestamp))
        if station > self.parking.entry_station - 4.0:
            return self._fail_parking(
                "parking_handover_failed",
                {"station_m": station, "lateral_m": lateral,
                 "heading_deg": math.degrees(heading_error), "speed_mps": speed})
        return None

    def _fail_parking(self, reason: str, detail: dict[str, Any]) -> Any:
        self.parking_failed = True
        self.stop_latched = True
        self.stop_reason = reason
        self.state = STATE_PARKING_FAILED
        if self.parking is not None:
            self.parking.request_stop(reason, emergency=False)
            if getattr(self.parking, "failure", None) is None:
                self.parking.failure = {
                    "reason": str(reason),
                    "phase": self.parking.phase,
                    "detail": dict(detail),
                    "source": "runtime_obstacle_monitor",
                }
        self._publish(message=f"Parking failed: {reason}. Bounded stop held.")
        return self._hold_decision(reason, emergency=False)

    def boundary_cap(self, state: Any, planner_target_mps: float) -> dict[str, Any]:
        """Route-end cap; a hold before GO or after a latch."""
        if self.parking_active and self.parking is not None:
            return self.parking.boundary_cap(state, planner_target_mps)
        if self.policy is not None and not self.arrived and not self.stop_latched:
            return self.policy.boundary_cap(state, planner_target_mps)
        return {
            "cap_mps": 0.0,
            "reason": self.state.lower(),
            "destination_id": self.destination_id,
        }

    def perception_adapter(self, state: Any, result: Any) -> Any:
        """Per-lane calibration plus the bounded-parking occupancy snapshot."""
        try:
            stamp = float(state.timestamp)
            if math.isfinite(stamp):
                self._now_s = stamp
        except (TypeError, ValueError, AttributeError):
            pass
        self._record_obstacle_snapshot(state, result)
        if self.policy is None:
            return self._filter_speed_limits(state, result)
        profile = self.policy.calibration_profile_for_state()
        if profile is not None:
            result = road_only_calibration.apply_bias(result, profile.bias_m)
        return self._filter_speed_limits(state, result)

    def _lane_polyline(self, lane_id: str):
        """Cached world polyline of one map lane; None when the map has no geometry."""
        if lane_id in self._lane_points:
            return self._lane_points[lane_id]
        try:
            points = junction_plan.lane_world_points(self.graph, lane_id)
        except (KeyError, ValueError, TypeError):
            points = None
        self._lane_points[lane_id] = points
        return points

    def _filter_speed_limits(self, state: Any, result: Any) -> Any:
        """Keep only speed-limit observations that belong to the current road.

        The recognition (class, confidence, range, frame timestamp) comes from the real
        camera and model.  The map contributes only the lane the route expects and therefore
        the lateral band the sign must fall in; no speed value is read from the map or the
        scene configuration.  A sign for the opposite carriageway, a parallel road or a sign
        behind the ego is dropped here, before Planning, and the reason is recorded.
        """
        conditions = tuple(getattr(result, "traffic_conditions", ()) or ())
        limits = [condition for condition in conditions
                  if condition.condition_type == "speed_limit"]
        if not limits:
            self.last_sign_association = {
                "considered": 0, "accepted": 0, "rejected": 0, "records": []}
            return result
        lane_id = None
        region = None
        if self.policy is not None:
            try:
                lane_id, region = self.policy.expected_lane_for_state()
            except (AttributeError, TypeError, ValueError, IndexError):
                lane_id = None
        if lane_id is None and self.plan is not None and self.plan.segments:
            lane_id = self.plan.segments[0].entry_lane_id
            region = "entry"
        lane_points = self._lane_polyline(lane_id) if lane_id else None
        camera_info = getattr(result, "camera_info", None)
        kept = []
        records = []
        for condition in conditions:
            if condition.condition_type != "speed_limit":
                kept.append(condition)
                continue
            accepted, record = sign_association.associate_speed_limit(
                condition,
                ego_xy=getattr(state, "position", (0.0, 0.0)),
                heading_rad=float(getattr(state, "heading_rad", 0.0)),
                camera_info=camera_info,
                lane_points=lane_points,
            )
            record["lane_id"] = lane_id
            record["region"] = region
            records.append(record)
            if accepted:
                kept.append(condition)
        accepted_count = sum(1 for record in records if record["reason"] == "on_current_lane")
        self.last_sign_association = {
            "considered": len(records),
            "accepted": accepted_count,
            "rejected": len(records) - accepted_count,
            "records": records,
        }
        if accepted_count == len(records):
            return result
        return replace(result, traffic_conditions=tuple(kept))

    def parking_obstacle_admission(self, detections: Any, path: Any) -> Any:
        """Planner hook: bounded-parking admission, unchanged outside parking."""
        if not self.parking_active or self.parking is None:
            return detections
        return self.parking.admit_obstacles(detections, path)

    # -- occupancy -------------------------------------------------------------

    def _record_obstacle_snapshot(self, state: Any, result: Any) -> None:
        """Build the explicit parking observation; never defaults to clear."""
        if self.parking_bay is None:
            self.obstacle_snapshot = None
            return
        now = self._now_s
        if now is None:
            now = getattr(state, "timestamp", None)
        fault = None
        if self.occupancy_test_faults:
            fault = self.occupancy_fault
            if fault == "lost_after_confirm":
                # The observation is valid through confirmation; the scan is
                # dropped only after execution starts and before the ego is
                # committed into the bay.
                fault = None
                if (self.parking_active and self.parking is not None
                        and self.parking.phase == parking_policy.PHASE_EXECUTE):
                    try:
                        station = float(self.parking.project_state(state)["station_m"])
                    except (parking_policy.ParkingPolicyError, TypeError, ValueError):
                        station = 0.0
                    if station < self.parking.entry_station + 9.0:
                        fault = "no_scan"
        self.obstacle_snapshot = parking_observation.build_snapshot(
            state, result, self.parking_bay, now=now, fault=fault)

    def _occupancy_probe(self, now_s: float | None = None) -> dict[str, Any]:
        if self.parking_bay is None:
            return {"clear": False, "status": parking_observation.STATUS_NO_OBSERVATION,
                    "reason": "no_bay", "stamp": None, "age_s": None,
                    "source": "none", "coverage": None,
                    "fault": self.occupancy_fault}
        now = self._now_s if now_s is None else now_s
        if now is None:
            now = self._last_cycle_s
        if now is None:
            return {"clear": False, "status": parking_observation.STATUS_INVALID,
                    "reason": "control_clock_missing", "stamp": None,
                    "age_s": None, "source": "none", "coverage": None,
                    "fault": self.occupancy_fault}
        probe = parking_observation.probe(
            self.obstacle_snapshot, self.parking_bay, now=float(now))
        probe["fault"] = self.occupancy_fault
        probe["test_faults"] = self.occupancy_test_faults
        return probe

    # -- requests ------------------------------------------------------------------

    def _publish(self, **details: Any) -> None:
        if self.bridge is None:
            return
        self.bridge.publish_status(self.state, destination_id=self.destination_id,
                                   phase=self._phase(),
                                   path_source=self.last_path_source, **details)

    def _phase(self) -> str | None:
        if self.parking_active and self.parking is not None:
            return self.parking.phase
        if self.policy is not None:
            return self.policy.phase
        return None

    def _policy_diagnostic(self, name: str) -> Any:
        policy = self.parking if self.parking_active else self.policy
        if policy is None:
            return None
        diagnostics = getattr(policy, "last_diagnostics", None) or {}
        return diagnostics.get(name)

    def status_record(self) -> dict[str, Any]:
        occupancy = self._occupancy_probe() if self.parking is not None else None
        coverage_record = (destination_coverage.destination_record(
            self.coverage, self.destination_id)
            if self.destination_id else None)
        return {
            "state": self.state,
            "start_profile": self.start_profile.id,
            "start_profile_label": self.start_profile.label,
            "start_profile_requested": self.start_profile_requested,
            "speed_profile": self.speed_profile.id,
            "speed_profile_label": self.speed_profile.label,
            "road_speed_cap_mps": self.speed_profile.road_speed_cap_mps,
            "sign_association": dict(self.last_sign_association),
            "coverage_state": self.coverage_state,
            "coverage_status": (None if coverage_record is None
                                else coverage_record.get("status")),
            "coverage_reason": (None if coverage_record is None
                                else coverage_record.get("reason")),
            "plan_only_overrides": list(self.plan_only_overrides[-3:]),
            "destination_id": self.destination_id,
            "kind": self.destination_kind,
            "phase": self._phase(),
            "junction_id": self._policy_diagnostic("latched_junction_id"),
            "connector_id": self._policy_diagnostic("latched_connector_id"),
            "exit_lane_id": self._policy_diagnostic("latched_exit_lane_id"),
            "path_source": self.last_path_source,
            "station_m": (self._policy_diagnostic("station_m")
                          if self.parking_active else self.last_station_m),
            "goal_station_m": (self.parking.final_station if self.parking_active
                               and self.parking is not None
                               else (None if self.plan is None else self.plan.goal_station_m)),
            "classification": self.classification,
            "route_epoch": self.epoch or None,
            "reason": self._reason(),
            "arrived": self.arrived,
            "parked": self.parked,
            "stop_latched": self.stop_latched,
            "policy_stop_reason": (getattr(self.parking if self.parking_active
                                           else self.policy, "stop_reason", None)
                                   if (self.parking is not None or self.policy is not None)
                                   else None),
            "decision_stop_reason": getattr(
                getattr(self.policy if not self.parking_active else self.parking,
                        "last_decision", None), "stop_reason", None),
            "merge_state": self._policy_diagnostic("merge_state"),
            "merge_conflict_wait_s": self._policy_diagnostic("merge_conflict_wait_s"),
            "merge_unknown_wait_s": self._policy_diagnostic("merge_unknown_wait_s"),
            "failure": (getattr(self.parking if self.parking_active else self.policy,
                                "failure", None)
                        if (self.parking is not None or self.policy is not None) else None),
            "parking_bay_id": (None if self.parking_bay is None
                               else self.parking_bay.destination_id),
            "parking_phase": (None if self.parking is None
                              or not (self.parking_active or self.parking_failed)
                              else self.parking.phase),
            "parking_lateral_m": self._policy_diagnostic("lateral_m"),
            "parking_remaining_m": self._policy_diagnostic("remaining_m"),
            "parking_heading_deg": self._policy_diagnostic("heading_deg"),
            "parking_speed_cap_mps": self._policy_diagnostic("speed_cap_mps"),
            "parking_admitted_obstacles": len(
                getattr(self.parking, "last_admitted_obstacles", []) or [])
            if self.parking is not None else 0,
            "parking_events": (list(self.parking.events[-5:])
                               if self.parking is not None
                               and (self.parking_active or self.parking_failed) else []),
            "parking_takeover": self.takeover,
            "parking_failed": self.parking_failed,
            "occupancy": occupancy,
            "occupancy_status": (occupancy or {}).get("status"),
            "occupancy_source": (occupancy or {}).get("source"),
            "occupancy_age_s": (occupancy or {}).get("age_s"),
            "occupancy_coverage": (occupancy or {}).get("coverage"),
            "occupancy_fault": self.occupancy_fault,
            "occupancy_test_faults": self.occupancy_test_faults,
            "occupancy_fault_requested": self.occupancy_fault_requested,
        }

    def _reason(self) -> str | None:
        if self.error is not None:
            return str(self.error.get("detail") or self.error.get("reason"))
        if self.parking_failed:
            failure = getattr(self.parking, "failure", None) or {}
            return str(failure.get("reason") or "parking failed")
        if self.policy is not None and self.policy.stop_latched and not self.arrived:
            failure = getattr(self.policy, "failure", None) or {}
            return str(failure.get("reason")
                       or getattr(self.policy, "stop_reason", None)
                       or "junction_failure")
        if self.stop_reason == STOP_PARKED:
            return "parked in the declared bay; restart requires a simulator reset"
        if self.stop_reason == STOP_ARRIVED:
            return "arrived; restart requires a simulator reset"
        if self.stop_latched:
            return "operator STOP latched; restart requires a simulator reset"
        return None

    def _validate_start_profile(self, pose) -> dict[str, Any] | None:
        """Refuse a world/profile mismatch; never teleport the vehicle."""
        profile = self.start_profile
        distance = math.hypot(float(pose[0]) - profile.pose[0],
                              float(pose[1]) - profile.pose[1])
        heading_error = math.atan2(
            math.sin(float(pose[2]) - profile.pose[2]),
            math.cos(float(pose[2]) - profile.pose[2]))
        if distance > start_profiles.START_POSE_TOLERANCE_M:
            return {"reason": "start_profile_mismatch",
                    "detail": (f"pose is {distance:.2f} m from {profile.id}; "
                               f"expected {profile.label}")}
        if abs(math.degrees(heading_error)) > start_profiles.START_HEADING_TOLERANCE_DEG:
            return {"reason": "start_profile_mismatch",
                    "detail": (f"heading differs by {math.degrees(heading_error):.1f} deg "
                               f"from {profile.id}")}
        try:
            lane = destination_routes.lane_identity(self.graph, pose)
        except destination_routes.DestinationError as error:
            return {"reason": error.reason, "detail": error.detail or str(error)}
        if lane["lane_id"] != profile.lane_id:
            return {"reason": "start_profile_mismatch",
                    "detail": (f"actual lane {lane['lane_id']} is not the declared "
                               f"{profile.lane_id} for {profile.id}")}
        return None

    def _coverage_refusal(self, destination_id: str) -> dict[str, Any] | None:
        """Do not plan a combination the matrix does not mark drive-verified."""
        record = destination_coverage.destination_record(
            self.coverage, destination_id)
        if record is None:
            if destination_id.startswith("EXIT_"):
                return {"reason": "coverage_matrix_missing",
                        "detail": "the EXIT alias is not in the loaded coverage matrix"}
            return None
        status = str(record.get("status") or "unknown")
        if status == "drive_verified":
            return None
        if status == "plan_executable" and self.allow_plan_only:
            self.plan_only_overrides.append({
                "at_s": self._now_s,
                "destination_id": destination_id,
                "status": status,
                "reason": record.get("reason"),
                "evidence": record.get("evidence"),
            })
            return None
        reason = ("not_drive_verified" if status == "plan_executable"
                  else str(record.get("reason") or status))
        return {"reason": reason,
                "detail": (f"{destination_id} is {status}: "
                           f"{record.get('reason') or status}")}

    def _plan_for(self, state: Any, destination_id: str) -> bool:
        pose = (float(state.position[0]), float(state.position[1]),
                float(state.heading_rad))
        epoch = self.epoch + 1
        self.state = STATE_PREPARING
        self._publish(message=f"Planning {destination_id} from the current lane...")
        profile_error = self._validate_start_profile(pose)
        if profile_error is not None:
            self.error = {**profile_error, "destination_id": destination_id}
            self.state = STATE_ERROR
            self._publish(message=f"Request refused: {profile_error['detail']}")
            return False
        coverage_error = self._coverage_refusal(destination_id)
        if coverage_error is not None:
            self.error = {**coverage_error, "destination_id": destination_id}
            self.state = STATE_ERROR
            self._publish(message=f"Request refused: {coverage_error['detail']}")
            return False
        try:
            planned = self.router.plan(pose, destination_id, route_epoch=epoch)
        except destination_routes.DestinationError as error:
            self.error = {"reason": error.reason, "detail": error.detail or str(error),
                          "destination_id": destination_id}
            self.state = STATE_ERROR
            self._publish(message=f"Request refused: {error.detail or error.reason}")
            return False
        lane_ids = set()
        for segment in planned.plan.segments:
            lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
            conditions = segment.conditions or {}
            lane_ids.update(conditions.get("crossed_lanes") or ())
            lane_ids.update(conditions.get("same_approach_merge_entry_lanes") or ())
            lane_ids.update("merge:" + identity for identity in
                            (conditions.get("yield_connectors")
                             or conditions.get("same_approach_merge_connectors") or ()))
        lane_world = {}
        for lane_id in sorted(lane_ids):
            if lane_id.startswith("merge:"):
                lane_world[lane_id] = junction_plan.merge_path_points(
                    self.graph, lane_id.split(":", 1)[1])
            else:
                lane_world[lane_id] = junction_plan.lane_world_points(self.graph, lane_id)
        self.plan = planned.plan
        self.route = planned.route
        self.occurrences = planned.occurrences
        self.classification = planned.classification
        self.destination_id = destination_id
        self.destination_kind = planned.kind
        self.epoch = epoch
        self.error = None
        self.arrived = False
        self.parked = False
        self.parking_failed = False
        self.parking_active = False
        self._arrival_since_s = None
        self._parking_complete_since_s = None
        self.policy = junction_policy.JunctionDrivePolicy(
            planned.plan, lane_world,
            road_speed_cap_mps=self.speed_profile.road_speed_cap_mps)
        self.parking = None
        self.parking_bay = None
        if planned.kind == "parking":
            self.parking_bay = planned.parking
            self.parking = parking_policy.ParkingPolicy(
                planned.plan, planned.parking, lane_world,
                occupancy_probe=(self.occupancy_probe_override
                                 if callable(self.occupancy_probe_override)
                                 else self._occupancy_probe))
        self.state = STATE_DRIVING
        if self.bridge is not None:
            route = planned.route
            route["kind"] = planned.kind
            if planned.parking is not None:
                route["parking_space_id"] = planned.parking.destination_id
            self.bridge.publish_route(route)
        self._publish(
            message=(
                f"Route ready: {len(planned.plan.segments)} junction(s), "
                f"{planned.classification}, epoch {epoch}"))
        return True

    def handle_request(self, request: dict[str, Any], state: Any) -> dict[str, Any]:
        """Handle one validated navigate/stop request. Never bypasses planning."""
        request = vision_navigation_config.validate_request(request)
        if request["request_id"] == self.last_request_id:
            return {"accepted": False, "reason": "duplicate_request"}
        self.last_request_id = request["request_id"]
        result = {"request_id": request["request_id"], "action": request["action"],
                  "accepted": False, "reason": None}
        if request["action"] == vision_navigation_config.ACTION_STOP:
            if not self.stop_latched:
                self.stop_latched = True
                self.stop_reason = STOP_OPERATOR
                if self.policy is not None:
                    self.policy.request_stop(junction_policy.STOP_OPERATOR,
                                             now_s=float(state.timestamp))
                if self.parking is not None:
                    self.parking.request_stop(parking_policy.STOP_OPERATOR,
                                              now_s=float(state.timestamp))
                self.state = STATE_STOPPED
            result["accepted"] = True
            result["reason"] = STOP_OPERATOR
            self.requests.append({**result, "at_s": float(state.timestamp)})
            self._publish(message="STOP latched. Restart requires a simulator reset.")
            return result
        if self.stop_latched:
            result["reason"] = STOP_RESTART
        elif self.parked:
            result["reason"] = "already_parked_restart_requires_reset"
        elif self.arrived:
            result["reason"] = "already_arrived_restart_requires_reset"
        elif float(getattr(state, "speed_mps", 0.0)) > 0.05:
            result["reason"] = "not_stationary"
        elif not self._plan_for(state, request["destination_id"]):
            result["reason"] = str((self.error or {}).get("reason") or "planning_failed")
        else:
            result["accepted"] = True
            result["route_epoch"] = self.epoch
            result["kind"] = self.destination_kind
        self.requests.append({**result, "at_s": float(state.timestamp)})
        if not result["accepted"]:
            self._publish(message=f"Request refused: {result['reason']}")
        return result

    def poll(self, state: Any) -> list[dict[str, Any]]:
        """Read Robot Window actions and the equivalent headless request file."""
        now = float(state.timestamp)
        if self._last_poll_s is not None and now - self._last_poll_s < POLL_INTERVAL_S:
            return []
        self._last_poll_s = now
        results = []
        if self.bridge is not None:
            for action in self.bridge.poll():
                self._ui_request_counter += 1
                payload = {
                    "request_id": f"ui-{self._ui_request_counter}",
                    "action": action.get("action"),
                    "destination_id": action.get("destination_id"),
                }
                try:
                    results.append(self.handle_request(payload, state))
                except vision_navigation_config.VisionNavigationConfigError as error:
                    results.append({"accepted": False, "reason": str(error)})
        if self.request_path is not None and self.request_path.is_file():
            try:
                payload = json.loads(self.request_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                payload = None
            if isinstance(payload, dict) and payload.get("request_id") != self._file_request_id:
                self._file_request_id = payload.get("request_id")
                try:
                    results.append(self.handle_request(payload, state))
                except vision_navigation_config.VisionNavigationConfigError as error:
                    results.append({"accepted": False, "reason": str(error)})
        return results

    # -- per-cycle bookkeeping -----------------------------------------------------

    def note_cycle(self, *, state: Any, path: Any, planner: Any) -> None:
        now = float(state.timestamp)
        previous = self._last_cycle_s
        self._last_cycle_s = now
        self._now_s = now
        hold = dict(getattr(planner, "last_hold", None) or {})
        self.last_hold = hold
        self.last_path_source = getattr(planner, "last_path_source", None)
        # A live in-path obstacle during bay confirmation or entry is not
        # overwritten by the parking target.  Give it one second to clear (the
        # planner's own hold), then latch a bounded parking failure.
        if (self.parking_active and self.parking is not None
                and not self.parking_failed
                and self.parking.phase in (parking_policy.PHASE_CONFIRM,
                                           parking_policy.PHASE_EXECUTE)):
            station = self._policy_diagnostic("station_m")
            remaining = (None if station is None
                         else self.parking.final_station - float(station))
            # At the authored stop point the completion hold, not an
            # obstacle-hold timer, decides PARKED.  The planner may hold on the
            # authored front/rear cars right at the terminal pose.
            at_terminal = (self.parking.phase == parking_policy.PHASE_EXECUTE
                           and remaining is not None and remaining <= 0.30)
            reasons = tuple(hold.get("reasons") or ())
            if at_terminal:
                self._parking_obstacle_since_s = None
            elif "obstacle" in reasons:
                if self._parking_obstacle_since_s is None:
                    self._parking_obstacle_since_s = now
                elif now - self._parking_obstacle_since_s >= 1.0:
                    self._fail_parking("parking_path_obstructed",
                                       {"hold": hold, "at_s": now,
                                        "remaining_m": remaining})
            else:
                self._parking_obstacle_since_s = None
        else:
            self._parking_obstacle_since_s = None
        if self.parking_active and self.parking is not None:
            self.last_station_m = round(
                float(self.parking.project_state(state).get("station_m", 0.0)), 3)
        elif self.policy is not None:
            self.last_station_m = round(
                float(self.policy.project_state(state).get("station_m", 0.0)), 3)
        if previous is not None:
            dt = now - previous
            held = bool(hold.get("legal_wait")
                        and float(getattr(path, "target_speed_mps", 1.0)) <= 1e-6)
            for policy in (self.policy, self.parking):
                if policy is None:
                    continue
                try:
                    policy.note_legal_wait(held=held, dt_s=dt,
                                           reasons=tuple(hold.get("reasons", ())),
                                           now_s=now)
                except TypeError:
                    continue
            if held:
                self.legal_wait_total_s += dt
        self._update_state(state, hold)
        self._publish_if_changed(now)
        if self.bridge is not None:
            self.bridge.publish_pose(state, self.state)

    def _update_state(self, state: Any, hold: dict[str, Any]) -> None:
        if self.stop_latched:
            if self.parking_failed:
                self.state = STATE_PARKING_FAILED
            elif self.stop_reason == STOP_OPERATOR:
                self.state = STATE_STOPPED
            elif self.stop_reason == STOP_PARKED or self.parked:
                self.state = STATE_PARKED
            else:
                self.state = STATE_ARRIVED
            return
        if self.error is not None:
            self.state = STATE_ERROR
            return
        if self.policy is None:
            self.state = STATE_WAITING
            return
        if self.parking_active and self.parking is not None:
            if self.parking_failed or self.parking.phase == parking_policy.PHASE_FAILED:
                self.parking_failed = True
                self.stop_latched = True
                self.stop_reason = (self.parking.failure or {}).get("reason") \
                    or self.parking.stop_reason or "parking_failed"
                self.state = STATE_PARKING_FAILED
                return
            if self._check_parking_complete(state):
                return
            if (self.parking.completed
                    or self.parking.phase == parking_policy.PHASE_EXECUTE):
                self.state = STATE_PARKING_EXECUTE
            elif self.parking.phase == parking_policy.PHASE_CONFIRM:
                self.state = STATE_PARKING_CONFIRM
            else:
                self.state = STATE_PARKING_APPROACH
            return
        if self.policy.stop_latched:
            self.state = STATE_ERROR
            return
        if self._check_arrival(state):
            return
        if hold.get("legal_wait") and float(getattr(state, "speed_mps", 1.0)) <= 0.05:
            self.state = STATE_TRAFFIC_WAIT
        else:
            self.state = STATE_DRIVING

    # -- completion checks -----------------------------------------------------

    def _check_arrival(self, state: Any) -> bool:
        """A road goal: all junctions done, correct lane/heading/front contract."""
        if self.plan is None or self.policy is None or self.parking is not None:
            return False
        if (self.policy.phase != junction_policy.PHASE_ROAD_LANE_KEEP
                or self.policy.next_index < len(self.plan.segments)
                or self.policy.latched is not None):
            self._arrival_since_s = None
            return False
        if float(getattr(state, "speed_mps", 1.0)) > 0.05:
            self._arrival_since_s = None
            return False
        projection = self.policy.project_state(state)
        station = float(projection.get("station_m", 0.0))
        expected = self.plan.goal_station_m - (
            junction_config.FRONT_EXTENT_M + junction_config.STOP_MARGIN_M)
        if abs(station - expected) > ARRIVAL_STATION_TOL_M:
            self._arrival_since_s = None
            return False
        if abs(float(projection.get("lateral_m", 0.0))) > ARRIVAL_LATERAL_TOL_M:
            self._arrival_since_s = None
            return False
        if self.plan.goal_lane_id not in self.graph.get("lanes", {}):
            self._arrival_since_s = None
            return False
        lane = junction_plan.lane_world_points(self.graph, self.plan.goal_lane_id)
        lane_projection = parking_destinations.project_on_polyline(
            lane, float(state.position[0]), float(state.position[1]))
        if lane_projection is None or lane_projection[0] > ARRIVAL_LATERAL_TOL_M:
            self._arrival_since_s = None
            return False
        heading_error = math.atan2(
            math.sin(float(state.heading_rad) - lane_projection[3]),
            math.cos(float(state.heading_rad) - lane_projection[3]))
        if abs(heading_error) > math.radians(ARRIVAL_HEADING_TOL_DEG):
            self._arrival_since_s = None
            return False
        now = float(state.timestamp)
        if self._arrival_since_s is None:
            self._arrival_since_s = now
        if now - self._arrival_since_s >= self.arrival_hold_s:
            self.arrived = True
            self.stop_latched = True
            self.stop_reason = STOP_ARRIVED
            self.state = STATE_ARRIVED
            self._publish(message=f"Arrived at {self.destination_id}. Restart requires a simulator reset.")
            return True
        return False

    def _check_parking_complete(self, state: Any) -> bool:
        """A parking goal: whole body inside the declared bay, heading, clearances."""
        if self.parking is None or self.parking_bay is None:
            return False
        if not self.parking.completed:
            self._parking_complete_since_s = None
            return False
        bay = self.parking_bay
        x, y = float(state.position[0]), float(state.position[1])
        heading = float(state.heading_rad)
        body = parking_destinations.body_corners(x, y, heading)
        if not parking_destinations.polygon_inside(body, bay.bay_polygon):
            return self._parking_geometry_failure("body_outside_bay", state)
        heading_error = math.atan2(math.sin(heading - bay.bay_heading_rad),
                                   math.cos(heading - bay.bay_heading_rad))
        if abs(heading_error) > math.radians(
                parking_destinations.PARKING_FINAL_HEADING_TOL_DEG):
            return self._parking_geometry_failure("heading_error", state)
        if math.hypot(x - bay.bay_center[0], y - bay.bay_center[1]) > \
                parking_destinations.PARKING_FINAL_POSITION_TOL_M:
            return self._parking_geometry_failure("position_error", state)
        for vehicle in bay.parked_vehicles:
            clearance = parking_destinations.polygon_distance(
                body, vehicle.corners())
            if clearance < parking_destinations.PARKING_BODY_CLEARANCE_M:
                return self._parking_geometry_failure("vehicle_clearance", state)
        if float(getattr(state, "speed_mps", 1.0)) > 0.05:
            self._parking_complete_since_s = None
            return False
        now = float(state.timestamp)
        if self._parking_complete_since_s is None:
            self._parking_complete_since_s = now
        if now - self._parking_complete_since_s < PARKING_COMPLETE_HOLD_S:
            return False
        self.parked = True
        self.stop_latched = True
        self.stop_reason = STOP_PARKED
        self.state = STATE_PARKED
        self._publish(message=(
            f"Parked in {bay.destination_id}. Restart requires a simulator reset."))
        return True

    def _parking_geometry_failure(self, reason: str, state: Any) -> bool:
        self.parking_failed = True
        self.stop_latched = True
        self.stop_reason = f"parking_complete_{reason}"
        self.state = STATE_PARKING_FAILED
        self._publish(message=(
            f"Parking not accepted: {reason}. Held at a bounded stop."))
        return False

    def _publish_if_changed(self, now: float) -> None:
        signature = (self.state, self.destination_id, self._phase(),
                     self._reason())
        if (signature == self._published and self._last_status_s is not None
                and now - self._last_status_s < 1.0):
            return
        self._published = signature
        self._last_status_s = now
        details: dict[str, Any] = {}
        if self._reason():
            details["message"] = self._reason()
        if self.parking_bay is not None:
            details["parking_bay_id"] = self.parking_bay.destination_id
        self._publish(**details)
