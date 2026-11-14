"""Runtime glue for the Issue #49 junction mode (kept out of group2_demo.py).

The demo owns exactly two things: it constructs this object once, and it calls
poll before the cycle and frame_record after it. Everything else -- the frozen route plan,
the phase policy, the operator request channel, the perception calibration and the per-cycle
audit record -- lives here.

Isolation: this module reads the navigation graph JSON only to build the declared route. It
does not build a NavigationAdvisor, lane-change observer, overtaking chain, traffic-light
matcher, sign model, LiDAR consumer or obstacle decision. The only perception channel it can
change is the lane result: an expected lane with a validated calibration profile is corrected,
and a default-off fault test can mark the lane unavailable.
"""
from __future__ import annotations

import json
import os
from dataclasses import replace
from pathlib import Path
from typing import Any

try:
    from . import (
        junction_config,
        junction_plan,
        junction_policy,
        road_only_calibration,
        road_only_faults,
    )
except ImportError:  # pragma: no cover - direct-import test path
    import junction_config
    import junction_plan
    import junction_policy
    import road_only_calibration
    import road_only_faults

REQUEST_SCHEMA = "junction_request/v1"
SUPPRESS_VISION_ENV = "GROUP2_JUNCTION_SUPPRESS_VISION_ON_REACQUIRE"
ROUTE_ENV = "GROUP2_JUNCTION_ROUTE"
DEFAULT_ROUTE = "j-straight"
POLL_INTERVAL_S = 0.2


class JunctionRuntimeError(RuntimeError):
    """Raised when the junction run cannot start or a request cannot be honoured."""


def read_request(path: Path | None) -> dict[str, Any] | None:
    """Read and validate the operator request file; None when it does not exist."""
    if path is None:
        return None
    if not path.is_file():
        return None
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise JunctionRuntimeError(f"junction request is unreadable: {error}") from error
    if not isinstance(payload, dict):
        raise JunctionRuntimeError("junction request must be a JSON object")
    request_id = payload.get("request_id")
    if not isinstance(request_id, str) or not request_id:
        raise JunctionRuntimeError("junction request needs a non-empty request_id")
    action = payload.get("action")
    if action not in (junction_config.ACTION_NAVIGATE, junction_config.ACTION_STOP):
        raise JunctionRuntimeError("junction request action must be navigate or stop")
    if action == junction_config.ACTION_NAVIGATE:
        route_id = payload.get("route_id")
        if route_id not in junction_config.ROUTES:
            raise JunctionRuntimeError(f"junction request route {route_id!r} is not in the catalogue")
        epoch = payload.get("route_epoch")
        if isinstance(epoch, bool) or not isinstance(epoch, int) or epoch < 1:
            raise JunctionRuntimeError("junction request route_epoch must be an integer >= 1")
    return {
        "request_id": request_id,
        "action": action,
        "route_id": payload.get("route_id"),
        "route_epoch": payload.get("route_epoch"),
        "raw": payload,
    }


class JunctionRuntime:
    """One junction run: plan + policy + request channel + per-cycle record."""

    def __init__(
        self,
        *,
        graph: dict[str, Any],
        graph_source: str,
        graph_sha256: str,
        route_id: str,
        route_epoch: int = 1,
        request_path: str | Path | None = None,
        suppress_vision_on_reacquire: bool = False,
        integration: dict[str, Any] | None = None,
        environ: Any = None,
    ) -> None:
        environ = os.environ if environ is None else environ
        self.graph = graph
        self.graph_source = graph_source
        self.graph_sha256 = graph_sha256
        self.request_path = Path(request_path) if request_path else None
        self.request_state: dict[str, Any] = {
            "request_id": None,
            "action": None,
            "route_id": route_id,
            "route_epoch": route_epoch,
        }
        self.request_errors: list[dict[str, Any]] = []
        self._last_poll_s: float | None = None
        # Explicit item-5 channels (empty by default). Recorded, never inferred.
        self.integration = dict(integration or {})
        # Legal traffic waiting: the last cycle's planner hold state and the
        # previous control timestamp used to measure the held interval.
        self._last_cycle_s: float | None = None
        self.last_hold: dict[str, Any] = {}
        raw_suppression = str(environ.get(SUPPRESS_VISION_ENV, "0")).strip()
        if raw_suppression not in ("0", "1"):
            raise JunctionRuntimeError(f"{SUPPRESS_VISION_ENV} must be 0 or 1")
        self.suppress_vision_on_reacquire = bool(
            suppress_vision_on_reacquire or raw_suppression == "1")
        self._build(route_id, route_epoch)

    # -- construction --------------------------------------------------------------

    def _build(self, route_id: str, route_epoch: int) -> None:
        spec = junction_config.route_spec(route_id)
        plan = junction_plan.build_plan(
            self.graph, spec, route_epoch=route_epoch,
            graph_source=self.graph_source, graph_sha256=self.graph_sha256,
        )
        lane_ids = set()
        for segment in plan.segments:
            lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
        lane_world = {
            lane_id: junction_plan.lane_world_points(self.graph, lane_id)
            for lane_id in sorted(lane_ids)
        }
        self.spec = spec
        self.plan = plan
        self.lane_world = lane_world
        self.policy = junction_policy.JunctionDrivePolicy(
            plan, lane_world,
            suppress_vision_on_first_reacquire=self.suppress_vision_on_reacquire,
        )
        self.request_state.update({"route_id": route_id, "route_epoch": route_epoch})

    @classmethod
    def from_environment(cls, *, graph=None, graph_source=None, graph_sha256=None,
                         environ=None,
                         suppress_vision_on_reacquire: bool = False,
                         integration: dict[str, Any] | None = None) -> JunctionRuntime:
        environ = os.environ if environ is None else environ
        request_path = environ.get(junction_config.REQUEST_ENV) or None
        request = read_request(Path(request_path)) if request_path else None
        route_id = str(environ.get(ROUTE_ENV, DEFAULT_ROUTE))
        route_epoch = 1
        if request is not None and request["action"] == junction_config.ACTION_NAVIGATE:
            route_id = request["route_id"]
            route_epoch = request["route_epoch"]
        if graph is None:
            graph, graph_source, graph_sha256 = junction_plan.load_graph()
        runtime = cls(
            graph=graph,
            graph_source=graph_source or junction_plan.GRAPH_RELATIVE_PATH,
            graph_sha256=graph_sha256 or "",
            route_id=route_id,
            route_epoch=route_epoch,
            request_path=request_path,
            suppress_vision_on_reacquire=suppress_vision_on_reacquire,
            integration=integration,
            environ=environ,
        )
        if request is not None:
            runtime.request_state = {key: request[key] for key in
                                     ("request_id", "action", "route_id", "route_epoch")}
            if request["action"] == junction_config.ACTION_STOP:
                runtime.policy.request_stop(junction_policy.STOP_OPERATOR)
        return runtime

    # -- validation ----------------------------------------------------------------

    def validate_start(self, state: Any) -> dict[str, Any]:
        """Refuse to drive unless the vehicle is on the declared start lane at its start."""
        projection = self.policy.project_state(state)
        lane_id, region = self.policy.expected_lane_for_state()
        detail = {
            "station_m": projection["station_m"],
            "lateral_m": projection["lateral_m"],
            "expected_lane_id": lane_id,
            "region": region,
            "start_lane_id": self.spec.start_lane_id,
        }
        if abs(projection["lateral_m"]) > 1.0:
            raise JunctionRuntimeError(
                f"vehicle is {projection['lateral_m']:+.2f} m from the route start lane")
        if projection["station_m"] > 5.0:
            raise JunctionRuntimeError(
                f"vehicle is {projection['station_m']:.2f} m past the declared route start")
        if lane_id != self.spec.start_lane_id:
            raise JunctionRuntimeError(
                f"route expects {lane_id}, declared start {self.spec.start_lane_id}")
        return detail

    # -- per-cycle request channel -------------------------------------------------

    def poll(self, state: Any) -> None:
        """Poll the request file; STOP latches, a higher-epoch route replaces the plan."""
        now = float(state.timestamp)
        if (self._last_poll_s is not None and now - self._last_poll_s < POLL_INTERVAL_S):
            return
        self._last_poll_s = now
        if self.request_path is None:
            return
        try:
            request = read_request(self.request_path)
        except JunctionRuntimeError as error:
            self.request_errors.append({"at_s": now, "reason": "invalid_request",
                                        "detail": str(error)})
            self.policy.request_stop("request_invalid", now_s=now)
            return
        if request is None:
            return
        if request["request_id"] == self.request_state.get("request_id"):
            return
        if request["action"] == junction_config.ACTION_STOP:
            self.request_state.update({key: request[key] for key in
                                       ("request_id", "action", "route_id", "route_epoch")})
            self.policy.request_stop(junction_policy.STOP_OPERATOR, now_s=now)
            return
        if request["route_id"] not in junction_config.ROUTES:
            self.request_errors.append({"at_s": now, "reason": "unknown_route",
                                        "route_id": request["route_id"]})
            return
        if request["route_epoch"] <= self.plan.route_epoch:
            self.request_errors.append({"at_s": now, "reason": "stale_route_epoch",
                                        "requested": request["route_epoch"],
                                        "current": self.plan.route_epoch})
            return
        try:
            spec = junction_config.route_spec(request["route_id"])
            new_plan = junction_plan.build_plan(
                self.graph, spec, route_epoch=request["route_epoch"],
                graph_source=self.graph_source, graph_sha256=self.graph_sha256,
            )
        except (ValueError, junction_plan.JunctionPlanError) as error:
            self.request_errors.append({"at_s": now, "reason": "route_build_failed",
                                        "detail": str(error)})
            return
        accepted = self.policy.replace_plan(new_plan, now_s=now)
        if not accepted:
            self.request_errors.append({"at_s": now, "reason": "replacement_refused",
                                        "requested_route": request["route_id"],
                                        "requested_epoch": request["route_epoch"]})
            return
        lane_ids = set()
        for segment in new_plan.segments:
            lane_ids.update((segment.entry_lane_id, segment.exit_lane_id))
        self.spec = spec
        self.plan = new_plan
        self.lane_world = {
            lane_id: junction_plan.lane_world_points(self.graph, lane_id)
            for lane_id in sorted(lane_ids)
        }
        self.request_state.update({key: request[key] for key in
                                   ("request_id", "action", "route_id", "route_epoch")})

    # -- legal traffic waiting -----------------------------------------------------

    def note_cycle(self, *, state: Any, path: Any, planner: Any) -> None:
        """Feed one completed cycle's hold state to the phase clock.

        Only a *legal* hold (a fresh red/yellow signal, a fresh in-path obstacle
        or a confirmed stop sign) pauses the driving-phase clock, and only while
        the planner is actually commanding zero speed. A stale perception, a
        vision failure or a stopped-with-no-evidence cycle keeps the clock
        running, so waiting can never extend a visual-failure handover.
        """
        now = float(state.timestamp)
        previous = self._last_cycle_s
        self._last_cycle_s = now
        hold = dict(getattr(planner, "last_hold", None) or {})
        self.last_hold = hold
        if previous is None:
            return
        dt = now - previous
        held = bool(
            hold.get("legal_wait")
            and float(getattr(path, "target_speed_mps", 1.0)) <= 1e-6
        )
        self.policy.note_legal_wait(
            held=held,
            dt_s=dt,
            reasons=tuple(hold.get("reasons", ())),
            now_s=now,
        )

    # -- perception boundary -------------------------------------------------------

    def perception_adapter(self, state: Any, result: Any) -> Any:
        """Apply the declared lane calibration, or the default-off vision-suppression fault."""
        if self.policy.vision_suppressed:
            return replace(result, lane_result=road_only_faults.unavailable_lane_result())
        profile = self.policy.calibration_profile_for_state()
        if profile is None:
            return result
        return road_only_calibration.apply_bias(result, profile.bias_m)

    # -- audit record --------------------------------------------------------------

    def frame_record(self, *, state: Any, path: Any, command: Any) -> dict[str, Any]:
        diagnostics = dict(getattr(self.policy, "last_diagnostics", {}) or {})
        decision = getattr(self.policy, "last_decision", None)
        lane_id, region = self.policy.expected_lane_for_state()
        return {
            "driving_phase": diagnostics.get("phase"),
            "path_source": decision.path_source if decision is not None else None,
            "route_id": self.plan.route_id,
            "route_epoch": self.plan.route_epoch,
            "junction_id": diagnostics.get("latched_junction_id"),
            "connector_id": diagnostics.get("latched_connector_id"),
            "action": diagnostics.get("latched_action"),
            "entry_lane_id": diagnostics.get("latched_entry_lane_id"),
            "exit_lane_id": diagnostics.get("latched_exit_lane_id"),
            "entry_station_m": diagnostics.get("latched_entry_station_m"),
            "exit_station_m": diagnostics.get("latched_exit_station_m"),
            "route_station_m": diagnostics.get("station_m"),
            "route_lateral_m": diagnostics.get("route_lateral_m"),
            "map_region": self.policy.map_region,
            "phase_speed_cap_mps": diagnostics.get("speed_cap_mps"),
            "calibration_lane_id": lane_id,
            "calibration_region": region,
            "calibration_profile": diagnostics.get("calibration_profile"),
            "calibration_bias_m": diagnostics.get("calibration_bias_m"),
            "stability_count": diagnostics.get("stability_count"),
            "connector_lateral_m": diagnostics.get("connector_lateral_m"),
            "traverse_elapsed_s": diagnostics.get("traverse_elapsed_s"),
            "reacquire_elapsed_s": diagnostics.get("reacquire_elapsed_s"),
            "reacquire_distance_past_m": diagnostics.get("reacquire_distance_past_m"),
            "handover": self.policy.handover or None,
            "reacquire": diagnostics.get("reacquire"),
            "failure": self.policy.failure,
            "stop_reason": self.policy.stop_reason,
            "events": self.policy.events[-1] if self.policy.events else None,
            "request": dict(self.request_state),
            "request_errors": self.request_errors[-3:],
            "vision_suppressed": bool(self.policy.vision_suppressed),
            "integration": dict(self.integration),
            "hold": dict(self.last_hold),
            "legal_wait_total_s": round(float(self.policy.legal_wait_total_s), 4),
            "legal_wait_open": bool(self.policy.legal_wait_open),
            "legal_wait_last_reason": list(self.policy.legal_wait_last_reason),
            "legal_wait_windows": list(self.policy.legal_wait_windows[-3:]),
            "planned_target_mps": round(float(path.target_speed_mps), 4),
            "emergency_stop": bool(path.emergency_stop),
            "executed_path_length_m": diagnostics.get("executed_path_length_m"),
            "command": {
                "steering": round(float(command.steering), 4),
                "throttle": round(float(command.throttle), 4),
                "brake": round(float(command.brake), 4),
            },
        }

    def manifest(self) -> dict[str, Any]:
        return {
            "mode": junction_config.MODE_ARGUMENT,
            "route_id": self.spec.route_id,
            "scenario": self.spec.scenario,
            "route_epoch": self.plan.route_epoch,
            "start_lane_id": self.spec.start_lane_id,
            "goal_waypoint_id": self.spec.goal_waypoint_id,
            "graph_source": self.graph_source,
            "graph_sha256": self.graph_sha256,
            "plan": self.plan.as_record(),
            "map_region": self.policy.map_region,
            "integration": dict(self.integration),
            "calibration_profiles": [
                {
                    "name": profile.name,
                    "bias_m": profile.bias_m,
                    "fitted_on": profile.fitted_on,
                    "evidence": profile.evidence,
                    "applies_to_lane_ids": list(profile.applies_to_lane_ids),
                }
                for profile in junction_config.CALIBRATION_PROFILES
            ],
            "suppress_vision_on_reacquire": bool(
                self.policy.suppress_vision_on_first_reacquire),
            "limits": {
                "approach_start_m": junction_config.APPROACH_START_M,
                "handover_lead_m": junction_config.HANDOVER_LEAD_M,
                "handover_latest_m": junction_config.HANDOVER_LATEST_M,
                "exit_confirm_m": junction_config.EXIT_CONFIRM_M,
                "handover_max_lateral_m": junction_config.HANDOVER_MAX_LATERAL_M,
                "handover_max_heading_deg": junction_config.HANDOVER_MAX_HEADING_DEG,
                "traverse_max_lateral_m": junction_config.TRAVERSE_MAX_LATERAL_M,
                "traverse_max_time_s": junction_config.TRAVERSE_MAX_TIME_S,
                "reacquire_max_time_s": junction_config.REACQUIRE_MAX_TIME_S,
                "reacquire_max_distance_m": junction_config.REACQUIRE_MAX_DISTANCE_M,
                "reacquire_stable_frames_min":
                    junction_config.REACQUIRE_STABLE_FRAMES_MIN,
                "reacquire_stable_hold_s": junction_config.REACQUIRE_STABLE_HOLD_S,
                "reacquire_max_lateral_near_m":
                    junction_config.REACQUIRE_MAX_LATERAL_NEAR_M,
                "reacquire_max_lateral_far_m": junction_config.REACQUIRE_MAX_LATERAL_FAR_M,
                "reacquire_max_heading_deg": junction_config.REACQUIRE_MAX_HEADING_DEG,
                "road_speed_cap_mps": junction_config.ROAD_SPEED_CAP_MPS,
                "reacquire_speed_cap_mps": junction_config.REACQUIRE_SPEED_CAP_MPS,
            },
        }
