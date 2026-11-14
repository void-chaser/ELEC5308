"""Bounded parking phase: approach, confirm, execute, complete, fail.

This is a *separate*, restricted map takeover that begins only after every
declared junction has been handed back to vision and the vehicle has reached the
declared parking takeover region on the left-hand approach lane.  It is not a
re-activation of map-following on the ordinary road.

Phases
------
PARK_APPROACH
    Follow the declared approach lane plus the authored parking-lane geometry at
    parking speed.  Lateral/heading bounds and the takeover deadline apply.  A
    passed bay entry is a refusal, never a reverse manoeuvre.
PARK_CONFIRM
    Inside a short window before the bay entry: require the authored bay to be
    available, a *fresh* occupancy observation of the bay to be clear, speed,
    lateral and heading inside the declared bounds, held for a short dwell.
PARK_EXECUTE
    Follow the same authored trajectory into the bay.  Deviation, heading,
    time and progress bounds apply; the reference point reaches the authored
    bay stop (no road stop margin).
PARK_COMPLETE
    Reached the bay stop at standstill for the completion hold.
PARK_FAILED
    A bounded stop on the last executed geometry; the runtime latches it.

The policy is a decision function only.  It never calls the controller, never
writes actuator values, and never overrides the planner's obstacle stop.
"""
from __future__ import annotations

import itertools
import math
from typing import Any

try:
    from . import junction_policy, parking_destinations
except ImportError:  # pragma: no cover - direct-import test path
    import junction_policy
    import parking_destinations

PHASE_APPROACH = "PARK_APPROACH"
PHASE_CONFIRM = "PARK_CONFIRM"
PHASE_EXECUTE = "PARK_EXECUTE"
PHASE_COMPLETE = "PARK_COMPLETE"
PHASE_FAILED = "PARK_FAILED"

SOURCE_PARKING_APPROACH = "parking_approach"
SOURCE_PARKING_TRAJECTORY = "parking_trajectory"
SOURCE_NONE = "none"

STOP_OPERATOR = "operator_stop"
STOP_COMPLETE = "parking_complete"
STOP_ENTRY_PASSED = "parking_entry_passed"
STOP_APPROACH_DEVIATION = "parking_approach_deviation"
STOP_APPROACH_HEADING = "parking_approach_heading"
STOP_CONFIRM_SPEED = "parking_confirm_speed"
STOP_CONFIRM_DEVIATION = "parking_confirm_deviation"
STOP_CONFIRM_HEADING = "parking_confirm_heading"
STOP_BAY_OCCUPIED = "parking_bay_occupied"
STOP_OCCUPANCY_STALE = "parking_occupancy_stale"
STOP_OCCUPANCY_UNAVAILABLE = "parking_occupancy_unavailable"
STOP_OCCUPANCY_UNCOVERED = "parking_occupancy_uncovered"
STOP_OCCUPANCY_INVALID = "parking_occupancy_invalid"
STOP_OBSERVATION_LOST = "parking_observation_lost"
STOP_PATH_OBSTRUCTED = "parking_path_obstructed"
STOP_BAY_UNAVAILABLE = "parking_bay_unavailable"
STOP_EXECUTE_DEVIATION = "parking_execute_deviation"
STOP_EXECUTE_HEADING = "parking_execute_heading"
STOP_EXECUTE_TIMEOUT = "parking_execute_timeout"
STOP_EXECUTE_STALLED = "parking_execute_stalled"
STOP_OVERSHOOT = "parking_overshoot"
STOP_GEOMETRY = "parking_geometry_invalid"

#: Window used by the monotonic projection, same spirit as the junction policy.
PROJECTION_BACK_M = 15.0
PROJECTION_AHEAD_M = 80.0
#: Longest occupancy observation accepted at the bay confirmation.
OCCUPANCY_MAX_AGE_S = 0.60
#: Unknown observation at confirmation is allowed to wait this long, then stops.
OCCUPANCY_UNKNOWN_FAIL_S = 2.0
#: Observation loss during the entry approach is allowed this long before stop.
EXECUTE_OBSERVATION_BUDGET_S = 1.0
#: Once the reference point is this far into the authored trajectory, the ego is
#: committed to the bay; the bay-occupancy probe is no longer a valid external
#: obstacle signal and the live planner obstacle channel takes over.
EXECUTE_ENTRY_GUARD_M = 9.0
#: Confirmation dwell and speed.
CONFIRM_DWELL_S = 0.30
CONFIRM_MAX_SPEED_MPS = parking_destinations.PARKING_CONFIRM_SPEED_MPS
CONFIRM_MAX_LATERAL_M = 0.50
CONFIRM_MAX_HEADING_DEG = 8.0
#: Completion.
COMPLETE_HOLD_S = parking_destinations.PARKING_COMPLETE_HOLD_S
COMPLETE_REMAINING_M = 0.30
COMPLETE_SPEED_MPS = 0.05
#: Controlled deceleration used by the parking speed profile.
DECEL_MPS2 = 1.5
CONTROL_DELAY_S = 0.30


class ParkingPolicyError(ValueError):
    """Raised when the parking policy is built from inconsistent inputs."""


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _cumulative(points) -> tuple[float, ...]:
    stations = [0.0]
    for a, b in itertools.pairwise(points):
        stations.append(stations[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return tuple(stations)


def _project_window(points, stations, x, y, window_start, window_end):
    best = None
    for index, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(points)):
        start = stations[index]
        end = stations[index + 1]
        if end < window_start or start > window_end:
            continue
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + t * dx, ay + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            segment = math.sqrt(length_sq)
            station = start + t * segment
            lateral = (dx * (y - py) - dy * (x - px)) / segment
            best = (distance, station, lateral, math.atan2(dy, dx), index, t)
    return best


def _deceleration_cap(distance_m: float, final_speed: float = 0.0) -> float:
    usable = max(0.0, float(distance_m))
    return max(final_speed, -DECEL_MPS2 * CONTROL_DELAY_S + math.sqrt(
        (DECEL_MPS2 * CONTROL_DELAY_S) ** 2 + final_speed ** 2
        + 2.0 * DECEL_MPS2 * usable))


class ParkingPolicy:
    """One bounded parking manoeuvre after the junction phase has completed."""

    def __init__(self, plan: Any, bay: Any, lane_world: dict[str, Any], *,
                 occupancy_probe: Any = None) -> None:
        if bay is None:
            raise ParkingPolicyError("a validated parking bay is required")
        if bay.approach_lane_id not in lane_world:
            raise ParkingPolicyError(
                f"lane geometry missing for {bay.approach_lane_id}")
        self.plan = plan
        self.bay = bay
        self.lane_world = dict(lane_world)
        self.occupancy_probe = occupancy_probe
        self.phase = PHASE_APPROACH
        self.phase_started_s: float | None = None
        self.complete_since_s: float | None = None
        self.confirm_since_s: float | None = None
        self.unknown_since_s: float | None = None
        self.execute_observation_lost_s: float | None = None
        self.observation_after_entry_loss = False
        self.last_occupancy: dict[str, Any] | None = None
        self.last_progress_s: float | None = None
        self.last_progress_station: float | None = None
        self.last_station: dict[str, Any] | None = None
        self.last_state: Any = None
        self.stop_latched = False
        self.stop_emergency = False
        self.stop_reason: str | None = None
        self.completed = False
        self.failure: dict[str, Any] | None = None
        self.events: list[dict[str, Any]] = []
        self.last_diagnostics: dict[str, Any] = {}
        self.last_decision: Any = None
        self.legal_wait_total_s = 0.0
        self.legal_wait_last_reason: tuple[str, ...] = ()

        # The executed world path: the approach lane up to the declared entry
        # waypoint, then the authored parking-lane waypoints.  The lane beyond
        # the entry (towards the next junction) is deliberately excluded: the
        # vehicle turns off it into the bay.
        lane = tuple(self.lane_world[bay.approach_lane_id])
        entry_index = int(bay.entry_waypoint_index)
        if entry_index >= len(lane):
            raise ParkingPolicyError("entry waypoint index is beyond the approach lane")
        self.entry_index = entry_index
        self.path_world = lane[:entry_index + 1] + tuple(
            (p[0], p[1]) for p in bay.trajectory)
        self.path_stations = _cumulative(self.path_world)
        self.entry_station = self.path_stations[entry_index]
        self.final_station = self.path_stations[-1]
        self.takeover_station = (
            self.entry_station - parking_destinations.PARKING_TAKEOVER_LEAD_M)
        self.confirm_station = (
            self.entry_station - parking_destinations.PARKING_CONFIRM_LEAD_M)
        self._record("parking_policy_created",
                     entry_station_m=self.entry_station,
                     final_station_m=self.final_station,
                     takeover_station_m=self.takeover_station)

    # -- planner interface -----------------------------------------------------

    def request_stop(self, reason: str, *, now_s: float | None = None,
                     emergency: bool = True) -> None:
        if self.stop_latched:
            return
        self.stop_latched = True
        self.stop_emergency = bool(emergency)
        self.stop_reason = str(reason)
        self._record("stop_requested", now_s=now_s, reason=str(reason),
                     emergency=bool(emergency))

    def note_legal_wait(self, *, held: bool, dt_s: float,
                        reasons: list[str] | tuple[str, ...] = (),
                        now_s: float | None = None) -> None:
        self.legal_wait_last_reason = tuple(reasons)
        if held and dt_s > 0:
            self.legal_wait_total_s += float(dt_s)

    def project_state(self, state: Any) -> dict[str, Any]:
        return self._project(state)

    def _project(self, state: Any) -> dict[str, Any]:
        x, y = float(state.position[0]), float(state.position[1])
        previous = (float(self.last_station["station_m"])
                    if self.last_station is not None else None)
        start = 0.0
        end = math.inf
        if previous is not None:
            start = max(0.0, previous - PROJECTION_BACK_M)
            end = previous + PROJECTION_AHEAD_M
        best = _project_window(self.path_world, self.path_stations, x, y, start, end)
        if best is None and previous is not None:
            best = _project_window(self.path_world, self.path_stations, x, y, 0.0, math.inf)
        if best is None:
            raise ParkingPolicyError("parking path has no usable segment")
        self._projection_detail = best
        return {
            "station_m": best[1],
            "lateral_m": best[2],
            "distance_m": best[0],
            "path_heading_rad": best[3],
            "segment_index": best[4],
            "segment_t": best[5],
            "remaining_m": self.final_station - best[1],
        }

    def boundary_cap(self, state: Any, planner_target_mps: float) -> dict[str, Any]:
        try:
            projection = self._project(state)
        except ParkingPolicyError:
            return {"cap_mps": 0.0, "reason": "parking_projection_unavailable"}
        remaining = float(projection["remaining_m"])
        if self.completed or self.stop_latched:
            cap = 0.0
            reason = "parking_finished"
        else:
            cap = _deceleration_cap(remaining - parking_destinations.PARKING_TERMINAL_MARGIN_M)
            if cap <= 0.0:
                reason = "parking_reference_at_stop"
            elif cap < parking_destinations.PARKING_SPEED_MPS:
                reason = "parking_end_stop"
            else:
                reason = "parking_clear"
        return {
            "cap_mps": cap,
            "reason": reason,
            "remaining_m": remaining,
            "final_station_m": self.final_station,
            "station_m": projection["station_m"],
            "terminal_margin_m": parking_destinations.PARKING_TERMINAL_MARGIN_M,
            "planner_target_mps": float(planner_target_mps),
            "phase": self.phase,
        }

    def update(self, *, vehicle_state: Any, lane: Any, vision_path: Any,
               vision_valid: bool, vision_reason: str,
               observation_stamp: float) -> Any:
        now = float(vehicle_state.timestamp)
        self.last_state = vehicle_state
        if self.phase_started_s is None:
            self.phase_started_s = now
        projection = self._project(vehicle_state)
        self.last_station = projection
        station = float(projection["station_m"])
        lateral = float(projection["lateral_m"])
        heading_error = _wrap(float(vehicle_state.heading_rad)
                              - float(projection["path_heading_rad"]))
        speed = float(getattr(vehicle_state, "speed_mps", 0.0))

        if self.stop_latched:
            return self._stop_decision(now, projection, speed)

        if self.phase == PHASE_APPROACH:
            return self._approach(now, station, lateral, heading_error, speed,
                                  projection, now)
        if self.phase == PHASE_CONFIRM:
            return self._confirm(now, station, lateral, heading_error, speed,
                                 projection, now)
        if self.phase == PHASE_EXECUTE:
            return self._execute(now, station, lateral, heading_error, speed,
                                 projection, now)
        return self._stop_decision(now, projection, speed)

    # -- phases ---------------------------------------------------------------

    def _approach(self, now, station, lateral, heading_error, speed, projection, stamp):
        if station > self.entry_station + parking_destinations.PARKING_TAKEOVER_LATEST_M:
            return self._fail(now, station, projection, STOP_ENTRY_PASSED,
                              detail={"entry_station_m": self.entry_station})
        if abs(lateral) > parking_destinations.PARKING_APPROACH_MAX_LATERAL_M:
            return self._fail(now, station, projection, STOP_APPROACH_DEVIATION,
                              detail={"lateral_m": lateral})
        if abs(heading_error) > math.radians(
                parking_destinations.PARKING_APPROACH_MAX_HEADING_DEG):
            return self._fail(now, station, projection, STOP_APPROACH_HEADING,
                              detail={"heading_deg": math.degrees(heading_error)})
        if station >= self.confirm_station:
            self._enter(PHASE_CONFIRM, now)
            return self._confirm(now, station, lateral, heading_error, speed,
                                 projection, stamp)
        # Distance to the confirmation point decides the profile; the vehicle
        # must reach ~parking speed there, not at the bay.
        cap = _deceleration_cap(self.confirm_station - station,
                                parking_destinations.PARKING_SPEED_MPS)
        path = self._path(projection)
        return self._finish(now, projection, path=path, source=SOURCE_PARKING_APPROACH,
                            speed_cap=cap, stop=False, stop_reason=None,
                            extra={"lateral_m": lateral,
                                   "heading_deg": math.degrees(heading_error)})

    def _confirm(self, now, station, lateral, heading_error, speed, projection, stamp):
        if station > self.entry_station + parking_destinations.PARKING_TAKEOVER_LATEST_M:
            return self._fail(now, station, projection, STOP_ENTRY_PASSED,
                              detail={"entry_station_m": self.entry_station})
        if speed > CONFIRM_MAX_SPEED_MPS:
            return self._fail(now, station, projection, STOP_CONFIRM_SPEED,
                              detail={"speed_mps": speed})
        if abs(lateral) > CONFIRM_MAX_LATERAL_M:
            return self._fail(now, station, projection, STOP_CONFIRM_DEVIATION,
                              detail={"lateral_m": lateral})
        if abs(heading_error) > math.radians(CONFIRM_MAX_HEADING_DEG):
            return self._fail(now, station, projection, STOP_CONFIRM_HEADING,
                              detail={"heading_deg": math.degrees(heading_error)})

        probe = (self.occupancy_probe() if callable(self.occupancy_probe) else None)
        probe = probe or {"clear": False, "status": "no_observation",
                          "reason": "probe_unavailable", "stamp": None}
        self.last_occupancy = dict(probe)
        status = str(probe.get("status")
                     or ("clear" if probe.get("clear") else "unknown"))
        if status == "unknown" and not probe.get("clear"):
            # Backward-compatible probes that only supplied a reason.
            legacy = str(probe.get("reason") or "")
            if legacy in ("occupied", "stale", "invalid", "uncovered",
                          "no_observation"):
                status = legacy
        probe_stamp = probe.get("stamp")
        age = (now - float(probe_stamp)) if probe_stamp is not None else math.inf
        fresh = (status == "clear" and probe_stamp is not None
                 and -0.05 <= age <= OCCUPANCY_MAX_AGE_S)
        if status == "occupied":
            # The bay is observed occupied / blocked: never enter, stop now.
            return self._fail(now, station, projection, STOP_BAY_OCCUPIED,
                              detail={"status": status, "age_s": (round(age, 4) if math.isfinite(age) else None)})
        if not fresh:
            # Never turn missing, invalid, stale or uncovered data into "clear".
            if self.unknown_since_s is None:
                self.unknown_since_s = now
            self.confirm_since_s = None
            reason = {
                "no_observation": STOP_OCCUPANCY_UNAVAILABLE,
                "uncovered": STOP_OCCUPANCY_UNCOVERED,
                "invalid": STOP_OCCUPANCY_INVALID,
                "stale": STOP_OCCUPANCY_STALE,
            }.get(status, STOP_OCCUPANCY_STALE)
            if now - self.unknown_since_s > OCCUPANCY_UNKNOWN_FAIL_S:
                return self._fail(now, station, projection, reason,
                                  detail={"status": status, "age_s": (round(age, 4) if math.isfinite(age) else None),
                                          "probe_reason": probe.get("reason")})
            # Wait at a controlled stop; never enter on an unconfirmed bay.
            return self._finish(now, projection, path=self._path(projection),
                                source=SOURCE_PARKING_APPROACH,
                                speed_cap=0.0, stop=True,
                                stop_reason="parking_confirm_wait",
                                extra={"occupancy": probe})
        self.unknown_since_s = None
        if self.confirm_since_s is None:
            self.confirm_since_s = now
        if now - self.confirm_since_s >= CONFIRM_DWELL_S:
            self.confirm_since_s = None
            self._enter(PHASE_EXECUTE, now)
            self.last_progress_s = now
            self.last_progress_station = station
            return self._execute(now, station, lateral, heading_error, speed,
                                 projection, now)
        return self._finish(now, projection, path=self._path(projection),
                            source=SOURCE_PARKING_APPROACH,
                            speed_cap=parking_destinations.PARKING_SPEED_MPS,
                            stop=False, stop_reason=None,
                            extra={"occupancy": probe})

    def _execute(self, now, station, lateral, heading_error, speed, projection, stamp):
        remaining = self.final_station - station
        elapsed = now - (self.phase_started_s if self.phase_started_s is not None else now)
        if elapsed > parking_destinations.PARKING_MAX_TIME_S:
            return self._fail(now, station, projection, STOP_EXECUTE_TIMEOUT,
                              detail={"elapsed_s": elapsed})
        if remaining < -0.60:
            return self._fail(now, station, projection, STOP_OVERSHOOT,
                              detail={"remaining_m": remaining})
        if abs(lateral) > parking_destinations.PARKING_MAX_DEVIATION_M:
            return self._fail(now, station, projection, STOP_EXECUTE_DEVIATION,
                              detail={"lateral_m": lateral})
        if abs(heading_error) > math.radians(
                parking_destinations.PARKING_MAX_HEADING_ERROR_DEG):
            return self._fail(now, station, projection, STOP_EXECUTE_HEADING,
                              detail={"heading_deg": math.degrees(heading_error)})
        # The bay-occupancy probe is only an external-obstacle signal while the
        # ego is still outside the bay.  Once the reference point is committed
        # into the authored trajectory, the live planner obstacle channel and
        # the bounded manoeuvre take over; the ego itself is now inside the bay.
        occupancy = None
        if callable(self.occupancy_probe):
            occupancy = self.occupancy_probe() or {}
            self.last_occupancy = dict(occupancy)
            status = str(occupancy.get("status")
                         or ("clear" if occupancy.get("clear") else "unknown"))
            stamp = occupancy.get("stamp")
            age = (now - float(stamp)) if stamp is not None else math.inf
            fresh = (status == "clear" and stamp is not None
                     and -0.05 <= age <= OCCUPANCY_MAX_AGE_S)
            if station < self.entry_station + EXECUTE_ENTRY_GUARD_M:
                if status == "occupied":
                    return self._fail(now, station, projection, STOP_BAY_OCCUPIED,
                                      detail={"status": status, "age_s": (round(age, 4) if math.isfinite(age) else None),
                                              "station_m": station})
                if not fresh:
                    if self.execute_observation_lost_s is None:
                        self.execute_observation_lost_s = now
                    elif now - self.execute_observation_lost_s > EXECUTE_OBSERVATION_BUDGET_S:
                        return self._fail(now, station, projection,
                                          STOP_OBSERVATION_LOST,
                                          detail={"status": status, "age_s": (round(age, 4) if math.isfinite(age) else None),
                                                  "station_m": station})
                else:
                    self.execute_observation_lost_s = None
            else:
                self.observation_after_entry_loss = not fresh
                self.execute_observation_lost_s = None
        if self.last_progress_s is None or station > (self.last_progress_station or 0.0) + \
                parking_destinations.PARKING_STALL_DISTANCE_M:
            self.last_progress_s = now
            self.last_progress_station = station
        if (remaining > 0.60 and now - self.last_progress_s
                > parking_destinations.PARKING_STALL_TIME_S):
            return self._fail(now, station, projection, STOP_EXECUTE_STALLED,
                              detail={"stalled_s": now - self.last_progress_s})
        if remaining <= COMPLETE_REMAINING_M and speed <= COMPLETE_SPEED_MPS:
            if self.complete_since_s is None:
                self.complete_since_s = now
            if now - self.complete_since_s >= COMPLETE_HOLD_S:
                self.completed = True
                self.stop_latched = True
                self.stop_emergency = False
                self.stop_reason = STOP_COMPLETE
                self._enter(PHASE_COMPLETE, now)
                self._record("parking_complete", now_s=now,
                             station_m=station, final_station_m=self.final_station,
                             speed_mps=speed)
                return self._stop_decision(now, projection, speed)
        else:
            self.complete_since_s = None
        path = self._path(projection)
        return self._finish(now, projection, path=path, source=SOURCE_PARKING_TRAJECTORY,
                            speed_cap=parking_destinations.PARKING_SPEED_MPS,
                            stop=False, stop_reason=None,
                            extra={"remaining_m": remaining,
                                   "lateral_m": lateral,
                                   "heading_deg": math.degrees(heading_error),
                                   "execute_elapsed_s": elapsed,
                                   "occupancy": occupancy,
                                   "observation_after_entry_loss":
                                       self.observation_after_entry_loss})

    # -- outputs --------------------------------------------------------------

    def _path(self, projection) -> tuple[tuple[float, float], ...]:
        """Executed remaining authored geometry in the current vehicle frame."""
        index = int(projection.get("segment_index", 0))
        t = float(projection.get("segment_t", 0.0))
        a = self.path_world[index]
        b = self.path_world[min(index + 1, len(self.path_world) - 1)]
        points = [(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))]
        for point in self.path_world[index + 1:]:
            if points and math.hypot(point[0] - points[-1][0],
                                     point[1] - points[-1][1]) < 1e-6:
                continue
            points.append(point)
        local = junction_policy.world_to_vehicle(self.last_state, tuple(points))
        if not local:
            return ()
        if local[0][0] > 0.25:
            local = ((0.0, 0.0),) + local
        return local

    def _stop_decision(self, now, projection, speed) -> Any:
        return self._finish(now, projection, path=(), source=SOURCE_NONE,
                            speed_cap=0.0, stop=True,
                            stop_reason=self.stop_reason,
                            extra={"failure": self.failure, "speed_mps": speed})

    def _enter(self, phase: str, now: float) -> None:
        self.phase = phase
        self.phase_started_s = now
        self._record("phase_entered", now_s=now, to_phase=phase)

    def _fail(self, now, station, projection, reason, detail=None) -> Any:
        previous = self.phase
        self.phase = PHASE_FAILED
        self.phase_started_s = now
        self.stop_latched = True
        self.stop_emergency = False
        self.stop_reason = str(reason)
        self.failure = {
            "at_s": now,
            "reason": str(reason),
            "phase_before": previous,
            "station_m": station,
            "remaining_m": self.final_station - station,
            "lateral_m": projection.get("lateral_m"),
            "detail": detail or {},
        }
        self._record("parking_failed", **self.failure)
        return self._finish(now, projection, path=self._path(projection),
                            source=SOURCE_PARKING_TRAJECTORY, speed_cap=0.0,
                            stop=True, stop_reason=str(reason),
                            extra={"failure": self.failure})

    def _finish(self, now, projection, *, path, source, speed_cap, stop,
                stop_reason, extra=None) -> Any:
        diagnostics = {
            "phase": self.phase,
            "phase_started_s": self.phase_started_s,
            "station_m": projection.get("station_m"),
            "lateral_m": projection.get("lateral_m"),
            "remaining_m": projection.get("remaining_m"),
            "entry_station_m": self.entry_station,
            "confirm_station_m": self.confirm_station,
            "takeover_station_m": self.takeover_station,
            "final_station_m": self.final_station,
            "bay_id": self.bay.destination_id,
            "bay_center": list(self.bay.bay_center),
            "speed_cap_mps": speed_cap,
            "stop_latched": self.stop_latched,
            "stop_reason": self.stop_reason,
            "completed": self.completed,
            "executed_path_length_m": junction_policy.forward_length(tuple(path)),
        }
        diagnostics.update(extra or {})
        self.last_diagnostics = diagnostics
        decision = junction_policy.JunctionPathDecision(
            path=tuple(path),
            path_source=source,
            speed_cap_mps=speed_cap,
            stop=bool(stop),
            emergency=bool(self.stop_emergency and stop),
            stop_reason=stop_reason,
            phase=self.phase,
            diagnostics=diagnostics,
            terminal_stop_margin_m=parking_destinations.PARKING_TERMINAL_MARGIN_M,
        )
        self.last_decision = decision
        return decision

    # -- obstacle admission ----------------------------------------------------

    def admit_obstacles(self, detections, path):
        """Admit only the authored cars beside the bay, and only if the swept
        body of this cycle's executed path keeps the declared clearance.

        Everything else (unmatched objects, newly appeared obstacles, anything
        without usable geometry) stays an obstacle.  This is not a class-based
        exemption: the decision uses the actual swept body and the authored
        static box, and the planner's Stop/obstacle envelope still applies.
        """
        if self.phase not in (PHASE_APPROACH, PHASE_CONFIRM, PHASE_EXECUTE):
            return detections
        state = self.last_state
        if state is None or len(path) < 2:
            return detections
        envelope = self._path_envelope(path)
        if not envelope:
            return detections
        expected = []
        for vehicle in self.bay.parked_vehicles:
            poly = self._world_box_in_vehicle(state, vehicle.corners())
            forward = [p[0] for p in poly]
            lateral = [p[1] for p in poly]
            expected.append((vehicle, poly, (min(forward), max(forward)),
                             (min(lateral), max(lateral))))
        kept = []
        admitted = []
        for detection in detections:
            distance = getattr(detection, "distance_m", None)
            bounds = getattr(detection, "lateral_bounds_m", None)
            if distance is None or bounds is None:
                kept.append(detection)
                continue
            distance = float(distance)
            left, right = float(bounds[0]), float(bounds[1])
            match = None
            for record in expected:
                vehicle, poly, (f0, f1), (l0, l1) = record
                if distance < f0 - 1.5 or distance > f1 + 1.5:
                    continue
                if right < l0 - 0.5 or left > l1 + 0.5:
                    continue
                match = record
                break
            if match is None:
                kept.append(detection)
                continue
            vehicle, poly, _f, _l = match
            clearance = min(parking_destinations.polygon_distance(poly, body)
                            for body in envelope)
            if clearance >= parking_destinations.PARKING_ENVELOPE_CLEARANCE_M:
                admitted.append({
                    "class_name": getattr(detection, "class_name", None),
                    "distance_m": distance,
                    "lateral_bounds_m": [left, right],
                    "matched_slot": vehicle.slot_index,
                    "swept_clearance_m": round(clearance, 4),
                })
                continue
            kept.append(detection)
        if admitted:
            self._record("obstacles_admitted", count=len(admitted),
                         details=admitted[:8])
        self.last_admitted_obstacles = admitted
        return tuple(kept)

    def _path_envelope(self, path):
        points = []
        previous = (0.0, 0.0)
        for point in path:
            if math.hypot(point[0] - previous[0], point[1] - previous[1]) < 1e-9:
                continue
            points.append(point)
            previous = point
        if len(points) < 1:
            return []
        # Include the ego origin body as well.
        world = [(0.0, 0.0)] + points
        heading = 0.0
        result = [tuple(parking_destinations.body_corners(0.0, 0.0, 0.0))]
        for a, b in itertools.pairwise(world):
            dx, dy = b[0] - a[0], b[1] - a[1]
            distance = math.hypot(dx, dy)
            if distance <= 1e-9:
                continue
            heading = math.atan2(dy, dx)
            count = max(1, math.ceil(distance / 0.20))
            for index in range(count):
                fraction = index / count
                result.append(tuple(parking_destinations.body_corners(
                    a[0] + fraction * dx, a[1] + fraction * dy, heading)))
        return result

    @staticmethod
    def _world_box_in_vehicle(state, corners):
        x0, y0 = float(state.position[0]), float(state.position[1])
        c, s = math.cos(float(state.heading_rad)), math.sin(float(state.heading_rad))
        result = []
        for x, y in corners:
            dx, dy = x - x0, y - y0
            result.append((c * dx + s * dy, -s * dx + c * dy))
        return result

    @staticmethod
    def body_corners_in_vehicle(state):
        return parking_destinations.body_corners(
            float(state.position[0]), float(state.position[1]),
            float(state.heading_rad))

    def _record(self, event: str, **fields: Any) -> None:
        if len(self.events) < 512:
            self.events.append({"event": event, "phase": self.phase, **fields})
