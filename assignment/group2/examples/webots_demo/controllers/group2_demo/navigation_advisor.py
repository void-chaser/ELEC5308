"""Destination selection and read-only waypoint guidance for the Webots Planner.

This component never calls Webots vehicle actuators. Robot Window requests take
precedence over pending file commands; a UI STOP consumes the current file
request, so a stale GO cannot restart driving on the following frame.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

if __package__:
    from ...tools.lane_change_map import (
        boundary_record,
        directed_permission_ranges,
        permission_record_key,
        validated_graph_map,
    )
    from .navigation_guidance import NavigationInstruction, make_instruction
    from .navigation_route_planner import (
        DEST_PATH,
        GRAPH_PATH,
        POLICY_PATH,
        REQUEST_PATH,
        ROUTE_PATH,
        WORLD_PATH,
        create_required_edge_route,
        create_required_edges_route,
        create_route,
        pose_from_state,
        read_goal_command,
    )
    from .overtaking_navigation_integration import (
        OvertakingNavigationHandoff,
        validate_overtaking_handoff,
    )
    from .webots_map_bridge import WebotsMapBridge
else:
    from lane_change_map import (
        boundary_record,
        directed_permission_ranges,
        permission_record_key,
        validated_graph_map,
    )
    from navigation_guidance import NavigationInstruction, make_instruction
    from navigation_route_planner import (
        DEST_PATH,
        GRAPH_PATH,
        POLICY_PATH,
        REQUEST_PATH,
        ROUTE_PATH,
        WORLD_PATH,
        create_required_edge_route,
        create_required_edges_route,
        create_route,
        pose_from_state,
        read_goal_command,
    )
    from overtaking_navigation_integration import (
        OvertakingNavigationHandoff,
        validate_overtaking_handoff,
    )
    from webots_map_bridge import WebotsMapBridge


class NavigationAdvisor:
    """Turn a selected destination into guidance for the existing Planner."""

    def __init__(self, driver):
        self.graph = json.loads(GRAPH_PATH.read_text(encoding="utf-8"))
        self.lane_change_map_valid, self.lane_change_map_error = validated_graph_map(
            self.graph, WORLD_PATH, POLICY_PATH
        )
        if not self.lane_change_map_valid:
            metadata = dict(self.graph.get("lane_change_map") or {})
            metadata.update(valid=False, reason=self.lane_change_map_error,
                            boundary_count=0, actor_defs=[])
            self.graph["lane_change_map"] = metadata
            self.graph["lane_boundaries"] = []
            print("[nav-advisor] Lane-change map disabled:", self.lane_change_map_error)
        self.catalog = json.loads(DEST_PATH.read_text(encoding="utf-8"))
        self.bridge = WebotsMapBridge(driver, self.graph, self.catalog)
        self.route = None
        self.route_index = 0
        self._pending_overtaking_handoff = None
        self._overtaking_stage = "READY"
        self.route_epoch = 0
        self.completed_edge_keys: set[str] = set()
        self.status = "WAITING_FOR_DESTINATION"
        self.request_seen = None
        self._consume_current_file_request()
        self.bridge.publish_status("IDLE")
        self.bridge.publish_route(None)
        print("[nav-advisor] Ready; Navigation advises, Planner controls the car.")

    def _cancel_overtaking(self) -> None:
        """Invalidate staged and active overtaking when navigation is superseded."""
        self._pending_overtaking_handoff = None
        self._overtaking_stage = "READY"

    def submit_overtaking_handoff(self, handoff: OvertakingNavigationHandoff) -> None:
        """Stage an in-process route; never accept a file/UI overtaking command.

        Caller must obtain handoff from a trusted Planner/Coordinator decision.
        The bridge still gates the actual lane change with live observations.
        """
        if self._pending_overtaking_handoff is not None:
            raise ValueError("another overtaking handoff is pending")
        if self._overtaking_stage == "READY" and handoff.stage != "outbound":
            raise ValueError("return requested before outbound completion")
        if self._overtaking_stage == "AWAITING_RETURN" and handoff.stage != "return":
            raise ValueError("expected return stage")
        if self._overtaking_stage not in ("READY", "AWAITING_RETURN"):
            raise ValueError("overtaking route already active")
        validate_overtaking_handoff(handoff, graph=self.graph)
        self._pending_overtaking_handoff = handoff

    def acknowledge_overtaking_stage_completed(self, *, stage: str) -> None:
        """Only trusted, completed navigation feedback may advance the stage."""
        expected = {"outbound": ("OUTBOUND_ACTIVE", "AWAITING_RETURN"),
                    "return": ("RETURN_ACTIVE", "READY")}
        if stage not in expected or self._overtaking_stage != expected[stage][0]:
            raise ValueError("overtaking completion is out of order")
        # Require the stage's route edge to have been acknowledged by Advisor.
        changes = [edge for edge in (self.route or {}).get("edges", ())
                   if edge.get("type") in ("change_left", "change_right")]
        if (len(changes) != 1
                or (changes[0].get("route_epoch") is not None
                    and changes[0].get("route_epoch") != getattr(self, "route_epoch", None))
                or changes[0].get("edge_key") not in self.completed_edge_keys):
            raise ValueError("lane change has not been completed")
        self._overtaking_stage = expected[stage][1]

    def _consume_current_file_request(self) -> None:
        """Mark a pending file request as seen without executing it.

        Called at startup and when a newer Robot Window command is received.
        This prevents a previously queued file GO from replaying after UI STOP.
        """
        try:
            req = read_goal_command(REQUEST_PATH)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print("[nav-advisor] Ignoring unreadable file request:", exc)
            return
        if req is not None:
            self.request_seen = req["request_id"]

    def _get_request(self):
        """Read one command; Robot Window STOP wins within a UI batch.

        With two input sources, UI commands take priority for the current
        update. File requests already on disk are marked consumed. Later
        file requests with a NEW request_id can still be accepted.
        """
        ui_requests = self.bridge.poll()
        if ui_requests:
            self._consume_current_file_request()
            return next(
                (req for req in reversed(ui_requests) if req.get("action") == "stop"),
                ui_requests[-1],
            )
        try:
            req = read_goal_command(REQUEST_PATH)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print("[nav-advisor] Cannot read file request:", exc)
            return None
        if req is not None and req["request_id"] != self.request_seen:
            self.request_seen = req["request_id"]
            return req
        return None

    @staticmethod
    def _save_route_for_diagnostics(route: dict, path: Path = ROUTE_PATH) -> None:
        """Best-effort route export; never fail a successfully planned route."""
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(route, indent=2), encoding="utf-8")
        except OSError as exc:
            print("[nav-advisor] WARNING: route JSON was not saved:", exc)

    def _bind_route_edge_identities(self, route: dict) -> None:
        """Bind A* edge instances to this route epoch and exact map record."""
        for edge_index, edge in enumerate(route.get("edges", ())):
            edge["route_epoch"] = self.route_epoch
            edge["edge_key"] = (
                f"{self.route_epoch}:{edge_index}:{edge.get('from')}->"
                f"{edge.get('to')}:{edge.get('type')}"
            )
            edge["boundary_permission_key"] = None
            edge["permission_range_m"] = None
            edge["crossing_range_m"] = None
            edge["source_road_s_m"] = None
            if edge.get("type") not in ("change_left", "change_right"):
                continue
            side = edge.get("crossing_side")
            source = self.graph.get("waypoints", {}).get(edge.get("from"), {})
            target = self.graph.get("waypoints", {}).get(edge.get("to"), {})
            from_lane = edge.get("from_lane_id")
            to_lane = edge.get("to_lane_id")
            record = boundary_record(self.graph, from_lane, to_lane, side)
            try:
                source_s = float(source["road_s_m"])
                start, end = map(float, record["longitudinal_range_m"])
            except (TypeError, ValueError, KeyError):
                record = None
            ranges = directed_permission_ranges(record, source.get("direction"))
            if ranges is None:
                start_range = crossing_range = None
            else:
                start_range, crossing_range = ranges
            if (record is None
                    or side not in ("left", "right")
                    or edge.get("type") != ("change_left" if side == "left" else "change_right")
                    or source.get("lane_id") != from_lane
                    or target.get("lane_id") != to_lane
                    or source.get("road_id") != target.get("road_id")
                    or source.get("direction") != target.get("direction")
                    or source.get("direction") not in ("F", "B")
                    or start_range is None
                    or not (start_range[0] <= source_s <= start_range[1])):
                continue
            edge["boundary_permission_key"] = permission_record_key(record)
            edge["permission_range_m"] = [start, end]
            edge["crossing_range_m"] = list(crossing_range)
            edge["source_road_s_m"] = source_s
            edge["direction"] = source.get("direction")

    def update(self, state, completed_change_edge: dict | None = None,
               active_change_edge: dict | None = None) -> NavigationInstruction:
        """Update route state; return data only, never an actuator command."""
        self.bridge.publish_pose(state, self.status)
        if (self.route is not None and isinstance(completed_change_edge, dict)
                and completed_change_edge.get("route_epoch") == self.route_epoch):
            key = completed_change_edge.get("edge_key")
            if any(edge.get("edge_key") == key and edge.get("type", "").startswith("change_")
                   for edge in self.route.get("edges", ())):
                self.completed_edge_keys.add(key)
        active_edge_keys = set()
        if (self.route is not None and isinstance(active_change_edge, dict)
                and active_change_edge.get("route_epoch") == self.route_epoch):
            active_key = active_change_edge.get("edge_key")
            if any(edge.get("edge_key") == active_key and edge.get("type", "").startswith("change_")
                   for edge in self.route.get("edges", ())):
                active_edge_keys.add(active_key)
        # Consume genuine bridge completion feedback, never inferred proximity.
        # The Advisor has already verified the route epoch and edge key above.
        if not active_edge_keys:
            completed_stage = {
                "OUTBOUND_ACTIVE": "outbound",
                "RETURN_ACTIVE": "return",
            }.get(getattr(self, "_overtaking_stage", "READY"))
            if completed_stage is not None:
                changes = [edge for edge in (self.route or {}).get("edges", ())
                           if edge.get("type") in ("change_left", "change_right")]
                if (len(changes) == 1
                        and changes[0].get("route_epoch") == self.route_epoch
                        and changes[0].get("edge_key") in self.completed_edge_keys):
                    self.acknowledge_overtaking_stage_completed(stage=completed_stage)
        req = self._get_request()
        if req is not None:
            # Any external command supersedes the internal overtaking lifecycle.
            # This includes navigate, stop and unknown actions.
            self._cancel_overtaking()

        elif (
            getattr(self, "_pending_overtaking_handoff", None) is not None
            and not active_edge_keys
        ):
            # Never replace an executing lane-change route.
            handoff = self._pending_overtaking_handoff
            self._pending_overtaking_handoff = None
            try:
                candidate = validate_overtaking_handoff(handoff, graph=self.graph)
            except ValueError as exc:
                self._cancel_overtaking()
                print("[nav-advisor] Overtaking proposal rejected:", exc)
            else:
                self.route_epoch += 1
                candidate["route_epoch"] = self.route_epoch
                candidate["request_mode"] = "overtaking_internal_staged"
                candidate.pop("warning", None)
                self.completed_edge_keys.clear()
                self._bind_route_edge_identities(candidate)
                self.route = candidate
                self.route_index = 0
                self.status = "NAVIGATING"
                self._overtaking_stage = (
                    "OUTBOUND_ACTIVE" if handoff.stage == "outbound"
                    else "RETURN_ACTIVE"
                )
                self._save_route_for_diagnostics(candidate)
                self.bridge.publish_route(candidate)
                self.bridge.publish_status(
                    "RUNNING", destination_id=candidate["destination_id"]
                )
        if req:
            action = req.get("action", "navigate")
            if action == "stop":
                self.route = None
                self.route_index = 0
                self.status = "STOP_REQUESTED"
                self.bridge.publish_route(None)
                self.bridge.publish_status("IDLE")
            elif action == "navigate":
                try:
                    destination = req["destination_id"]
                    required_edge = req.get("required_lane_change_edge")
                    required_edges = req.get("required_lane_change_edges")
                    if required_edge is not None and required_edges is not None:
                        raise ValueError("choose one required-edge request format")
                    if required_edges is not None:
                        if (os.environ.get("LANE_CHANGE_TEST_MODE") != "1"
                                or not isinstance(required_edges, list)
                                or len(required_edges) < 2):
                            raise ValueError("test-only ordered required-edge route is disabled")
                        candidate = create_required_edges_route(
                            self.graph,
                            pose_from_state(state),
                            required_edges,
                            req.get("goal_waypoint_id"),
                        )
                        candidate["scenario_run_id"] = req.get("scenario_run_id")
                    elif required_edge is not None:
                        if (os.environ.get("LANE_CHANGE_TEST_MODE") != "1"
                                or not isinstance(required_edge, dict)):
                            raise ValueError("test-only required-edge route is disabled")
                        candidate = create_required_edge_route(
                            self.graph,
                            pose_from_state(state),
                            required_edge.get("from_waypoint_id"),
                            required_edge.get("to_waypoint_id"),
                            req.get("goal_waypoint_id"),
                        )
                        candidate["scenario_run_id"] = req.get("scenario_run_id")
                    else:
                        candidate = create_route(
                            self.graph,
                            self.catalog,
                            pose_from_state(state),
                            destination,
                        )
                except (KeyError, ValueError) as exc:
                    self.route = None
                    self.route_index = 0
                    self.status = "ERROR"
                    self.bridge.publish_route(None)
                    self.bridge.publish_status("ERROR", message=str(exc))
                    print("[nav-advisor] Route planning failed:", exc)
                else:
                    self.route_epoch += 1
                    candidate["route_epoch"] = self.route_epoch
                    self.completed_edge_keys.clear()
                    self._bind_route_edge_identities(candidate)
                    self.route = candidate
                    self.route_index = 0
                    self.status = "NAVIGATING"
                    self._save_route_for_diagnostics(candidate)
                    self.bridge.publish_route(candidate)
                    self.bridge.publish_status("RUNNING", destination_id=destination)

        if self.route is None:
            return NavigationInstruction(status=self.status)

        try:
            result, self.route_index = make_instruction(
                self.route, state, self.route_index,
                completed_edge_keys=self.completed_edge_keys,
                active_edge_keys=active_edge_keys,
            )
        except (KeyError, ValueError, TypeError, IndexError) as exc:
            # Invalid guidance must not interrupt the Webots driving loop.
            self._cancel_overtaking()
            self.route = None
            self.route_index = 0
            self.status = "ERROR"
            self.bridge.publish_route(None)
            self.bridge.publish_status("ERROR", message=str(exc))
            print("[nav-advisor] Guidance failed:", exc)
            return NavigationInstruction(status="ERROR")

        if (
            getattr(self, "_overtaking_stage", "READY")
            in ("OUTBOUND_ACTIVE", "RETURN_ACTIVE")
            and result.status not in ("NAVIGATING", "ARRIVAL_APPROACH")
        ):
            self._cancel_overtaking()

        if result.status != self.status:
            self.status = result.status
            visible = (
                "RUNNING"
                if self.status in ("NAVIGATING", "ARRIVAL_APPROACH")
                else self.status
            )
            self.bridge.publish_status(
                visible, destination_id=result.destination_id
            )
        return result
