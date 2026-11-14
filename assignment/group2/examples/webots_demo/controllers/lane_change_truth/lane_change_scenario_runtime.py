"""Explicit Webots-only scene orchestration for Issue #22 acceptance runs.

This module is inert unless the controller receives a test-only scenario path
and ``LANE_CHANGE_TEST_MODE=1``. It places the ego once at startup, can replace
a parked PROTO with a Physics-backed Solid under the same registered DEF, then
drives that Solid with measured Supervisor velocity. All topology and publisher
faults are applied at their actual Webots layer and recorded with recovery.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import uuid
from itertools import pairwise
from pathlib import Path


class ScenarioRuntimeError(ValueError):
    pass


# Motion rows are written at most once per this period; the trigger's stability
# window must account for the resulting sample cadence.
MOTION_LOG_PERIOD_S = 0.05


def issue21_action_due(action, sim_time, planner_state, fired_actions):
    """Pure trigger evaluator for the narrow Issue #21 navigation action list."""
    condition = action.get("start_condition")
    if condition is None:
        return float(sim_time) >= float(action["start_s"])
    kind = condition.get("type")
    if kind == "planner_state":
        return planner_state == condition.get("equals")
    if kind == "after_action":
        previous = fired_actions.get(condition.get("action"))
        return (previous is not None
                and float(sim_time) >= previous + float(condition.get("delay_s", 0.0)))
    return False


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _poses_match(expected, actual, tolerance=1e-6):
    """True when a restored actor has the same translation as the original."""
    if not (isinstance(expected, (list, tuple)) and isinstance(actual, (list, tuple))):
        return False
    if len(expected) < 3 or len(actual) < 3:
        return False
    return all(abs(float(a) - float(b)) <= tolerance
               for a, b in zip(expected[:3], actual[:3]))


def _read_json(path):
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as error:
        raise ScenarioRuntimeError(f"scenario_config_unreadable:{error}") from error
    if (not isinstance(value, dict) or value.get("schema_version") != 1
            or value.get("test_only") is not True):
        raise ScenarioRuntimeError("scenario_config_schema_or_test_only_invalid")
    return value


def _axis_angle(yaw):
    return [0.0, 0.0, 1.0, float(yaw)]


def _physics_solid_export(def_name, position, yaw, *, model="Issue22DynamicVehicle"):
    x, y, z = map(float, position)
    angle = float(yaw)
    # The box has a vehicle-sized footprint and Physics, unlike parked *Simple
    # display PROTOs. Supervisor velocity therefore produces real displacement.
    return (
        f"DEF {def_name} Solid {{ translation {x:.9g} {y:.9g} {z:.9g} "
        f"rotation 0 0 1 {angle:.9g} name \"{def_name}\" model \"{model}\" "
        "children [ Shape { appearance PBRAppearance { baseColor 0.15 0.35 0.85 "
        "roughness 0.55 metalness 0 } geometry Box { size 4.2 1.8 1.25 } } ] "
        "boundingObject Box { size 4.2 1.8 1.25 } "
        "physics Physics { mass 1300 } }"
    )


class LaneChangeScenarioRuntime:
    """Supervisor-side setup, traffic actuation, fault timing, and evidence."""

    def __init__(self, supervisor, emitter, actor_ids, *, config_path, run_dir,
                 navigation_dir, trace_path, basic_timestep_ms):
        if os.environ.get("LANE_CHANGE_TEST_MODE") != "1":
            raise ScenarioRuntimeError("test_mode_not_explicitly_enabled")
        self.supervisor = supervisor
        self.emitter = emitter
        self.config = _read_json(config_path)
        self.run_dir = Path(run_dir)
        self.navigation_dir = Path(navigation_dir)
        self.trace_path = Path(trace_path)
        self.step_s = float(basic_timestep_ms) / 1000.0
        self.run_id = os.environ.get("LANE_CHANGE_RUN_ID") or uuid.uuid4().hex
        self.scenario_id = self.config["scenario_id"]
        self.actor_ids = tuple(actor_ids)
        declared_count = self.config.get("actor_registry", {}).get("expected_count")
        if (not isinstance(declared_count, int) or isinstance(declared_count, bool)
                or declared_count != len(self.actor_ids)
                or declared_count != 58 or len(set(self.actor_ids)) != declared_count):
            raise ScenarioRuntimeError("city_actor_registry_does_not_match_scenario_manifest")
        self.children = supervisor.getRoot().getField("children")
        self.events = (self.run_dir / "supervisor_runtime.jsonl").open(
            "x", encoding="utf-8", newline="\n"
        )
        self.motion = (self.run_dir / "actor_motion.jsonl").open(
            "x", encoding="utf-8", newline="\n"
        )
        self._last_motion_at = -math.inf
        self._last_position = None
        self._last_velocity_command_at = None
        self._last_trace_offset = 0
        self._last_planner_state = None
        self._last_trace_record = None
        self._branch_seen_at = None
        self._completion_stable_since = None
        self._completion_stable_last_sample_time = None
        self._completion_stable_last_sample_record = None
        self._completion_feedback_seen = None
        self._fault_recovered_stable_since = None
        self._fault_execution_identity = None
        self._fault_execution_path = None
        self._recent_motion = []
        self._request_written = False
        self._issue21_action_times = {}
        self._issue21_actions_done = set()
        self._last_issue21_observed_route_epoch = None
        self._fault_states = {}
        self.current_channel = 42
        self._replaced_exports = {}
        self._fault_actor_state = {}
        self._inserted_fault_nodes = {}
        self._closed = False
        self._init_scene()
        scene = self.config.get("scene", {})
        self._event(
            "scenario_started",
            actor_count=len(self.actor_ids),
            ego_initial_pose=dict(self.config["ego"]["initial_pose"]),
            ego_initial_speed_mps=float(self.config["ego"].get("initial_speed_mps", 0.0)),
            world_path=scene.get("world"), world_sha256=scene.get("world_sha256"),
            policy_path=scene.get("policy"), policy_sha256=scene.get("policy_sha256"),
            waypoint_graph_path=scene.get("waypoint_graph"),
            waypoint_graph_sha256=scene.get("waypoint_graph_sha256"),
        )

    def _event(self, kind, **fields):
        record = {
            "run_id": self.run_id,
            "scenario_id": self.scenario_id,
            "simulation_time_s": float(self.supervisor.getTime()),
            "event": kind,
            **fields,
        }
        self.events.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
        self.events.flush()

    def _set_pose(self, node, position, yaw):
        translation = node.getField("translation")
        rotation = node.getField("rotation")
        if translation is None or rotation is None:
            raise ScenarioRuntimeError("scenario_node_pose_fields_unavailable")
        translation.setSFVec3f([float(v) for v in position])
        rotation.setSFRotation(_axis_angle(yaw))
        node.resetPhysics()

    def _import_solid(self, def_name, position, yaw, *, model="Issue22DynamicVehicle"):
        source = _physics_solid_export(def_name, position, yaw, model=model)
        self.children.importMFNodeFromString(-1, source)
        node = self.supervisor.getFromDef(def_name)
        if node is not None:
            node.resetPhysics()
        return node

    def _init_scene(self):
        ego = self.supervisor.getFromDef("EGO_GROUP2_RED_CAR")
        ego_cfg = self.config["ego"]["initial_pose"]
        if ego is None:
            raise ScenarioRuntimeError("ego_DEF_not_found")
        self._set_pose(
            ego,
            [ego_cfg["x_m"], ego_cfg["y_m"], ego_cfg.get("z_m", 0.65)],
            ego_cfg["heading_rad"],
        )
        initial_speed = float(self.config["ego"].get("initial_speed_mps", 0.0))
        if not math.isfinite(initial_speed) or initial_speed < 0.0:
            raise ScenarioRuntimeError("ego_initial_speed_mps_invalid")
        if initial_speed > 0.0:
            tangent = self.config["lane_change"]["lane_tangent_xy"]
            ego.setVelocity([initial_speed * float(tangent[0]),
                             initial_speed * float(tangent[1]), 0.0, 0.0, 0.0, 0.0])
        self.ego = ego

        for actor in self.config.get("actors", []):
            def_name = actor["def"]
            if def_name not in self.actor_ids:
                raise ScenarioRuntimeError(f"runtime_actor_not_registered:{def_name}")
            mode = actor.get("control_mode", "parked_proto")
            position = [actor["position"]["x_m"], actor["position"]["y_m"],
                        actor["position"].get("z_m", 0.65)]
            yaw = actor["position"]["heading_rad"]
            existing = self.supervisor.getFromDef(def_name)
            if mode == "physics_solid_constant_velocity":
                if existing is None:
                    raise ScenarioRuntimeError(f"dynamic_actor_source_missing:{def_name}")
                original = existing.exportString()
                existing.remove()
                self._replaced_exports[def_name] = original
                self._import_solid(def_name, position, yaw)
            elif mode == "physics_solid_stationary":
                if existing is not None:
                    self._replaced_exports[def_name] = existing.exportString()
                    existing.remove()
                self._import_solid(def_name, position, yaw)
            elif mode == "parked_proto":
                if existing is None:
                    raise ScenarioRuntimeError(f"registered_actor_missing_at_setup:{def_name}")
                self._set_pose(existing, position, yaw)
            else:
                raise ScenarioRuntimeError(f"unsupported_actor_control_mode:{mode}")
            actor["_runtime_position"] = position
            actor["_runtime_yaw"] = float(yaw)
            actor["_runtime_node"] = self.supervisor.getFromDef(def_name)
            self._event("actor_placed" if actor["_runtime_node"] else "actor_import_pending",
                        **{"def": def_name, "mode": mode, "position": position,
                           "heading_rad": float(yaw), "registered": True,
                           "physics_backed": mode.startswith("physics_solid")})

        self._event(
            "scene_initialized",
            ego_position=self._position(self.ego),
            ego_heading_rad=float(ego_cfg["heading_rad"]),
            ego_initial_speed_mps=initial_speed,
            registered_actor_count=len(self.actor_ids),
            runtime_actor_ids=[actor["def"] for actor in self.config.get("actors", [])],
        )

    @staticmethod
    def _position(node):
        field = node.getField("translation")
        value = field.getSFVec3f()
        return [float(value[0]), float(value[1]), float(value[2])]

    @staticmethod
    def _velocity(node):
        velocity = node.getVelocity()
        return [float(v) for v in velocity]

    def _planner_state(self):
        if not self.trace_path.exists():
            return self._last_planner_state
        try:
            with self.trace_path.open("r", encoding="utf-8") as stream:
                stream.seek(self._last_trace_offset)
                for line in stream:
                    try:
                        record = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(record, dict):
                        self._last_planner_state = record.get("planner_state")
                        self._last_trace_record = record
                self._last_trace_offset = stream.tell()
        except OSError:
            pass
        return self._last_planner_state

    def _start_matches(self, condition, sim_time):
        if not isinstance(condition, dict):
            return False
        kind = condition.get("type")
        if kind == "simulation_time":
            return sim_time >= float(condition["at_s"])
        if kind == "planner_state":
            return self._planner_state() == condition.get("equals")
        if kind == "actor_gap_window":
            actor_id = condition["actor_def"]
            actor = self.supervisor.getFromDef(actor_id)
            if actor is None:
                return False
            ego_position = self._position(self.ego)
            actor_position = self._position(actor)
            tangent = condition["lane_tangent_xy"]
            signed_delta = ((actor_position[0] - ego_position[0]) * tangent[0]
                            + (actor_position[1] - ego_position[1]) * tangent[1])
            if signed_delta >= 0:
                return False
            gap = -signed_delta
            low, high = condition["gap_window_m"]
            speed = self._velocity(actor)
            projected_speed = speed[0] * tangent[0] + speed[1] * tangent[1]
            ego_velocity = self._velocity(self.ego)
            ego_speed = ego_velocity[0] * tangent[0] + ego_velocity[1] * tangent[1]
            return (low <= gap <= high
                    and condition.get("ego_speed_window_mps", [0, 100])[0]
                    <= abs(ego_speed)
                    <= condition.get("ego_speed_window_mps", [0, 100])[1]
                    and abs(projected_speed - condition["rear_speed_mps"])
                    <= condition.get("speed_tolerance_mps", 0.5)
                    and self._actor_speed_stable(actor_id, condition))
        return False

    def _actor_speed_stable(self, actor_id, condition):
        """Return True when the actor has a full stable window of motion rows.

        Motion rows are logged at ``MOTION_LOG_PERIOD_S`` cadence, so keeping
        only rows inside the nominal window can never retain a sample at the
        window start. Keep one extra period of history, require the oldest
        kept sample to cover the whole window, and bound the sample gaps.
        """
        window = float(condition.get("stable_window_s", 0.5))
        if not self._recent_motion or self._recent_motion[-1]["def"] != actor_id:
            return False
        end = self._recent_motion[-1]["simulation_time_s"]
        samples = [row for row in self._recent_motion if row["def"] == actor_id
                   and end - row["simulation_time_s"]
                   <= window + MOTION_LOG_PERIOD_S]
        if len(samples) < 3 or end - samples[0]["simulation_time_s"] < window:
            return False
        if any(current["simulation_time_s"] - previous["simulation_time_s"]
               > 2 * MOTION_LOG_PERIOD_S
               for previous, current in pairwise(samples)):
            return False
        target = float(condition["rear_speed_mps"])
        speed_tolerance = float(condition.get("speed_tolerance_mps", 0.5))
        derivative_tolerance = float(condition.get("derivative_tolerance_mps", 1.0))
        return all(
            abs(row["velocity_along_lane_mps"] - target) <= speed_tolerance
            and row["position_derivative_along_lane_mps"] is not None
            and abs(row["position_derivative_along_lane_mps"] - target)
            <= derivative_tolerance
            for row in samples
        )

    def _write_navigation_request(self):
        request = self.config["navigation_request"]
        message = {
            "request_id": uuid.uuid4().hex,
            "action": "navigate",
            "destination_id": f"ISSUE22_GOAL:{request['goal_waypoint_id']}",
            "goal_waypoint_id": request["goal_waypoint_id"],
            "scenario_run_id": self.run_id,
        }
        ordered_edges = request.get("required_lane_change_edges")
        if ordered_edges is not None:
            message["required_lane_change_edges"] = ordered_edges
        else:
            message["required_lane_change_edge"] = {
                "from_waypoint_id": request["from_waypoint_id"],
                "to_waypoint_id": request["to_waypoint_id"],
            }
        target = self.navigation_dir / "navigation_request.json"
        temporary = target.with_name(f".navigation_request.{self.run_id}.tmp")
        temporary.write_text(json.dumps(message, indent=2), encoding="utf-8")
        temporary.replace(target)
        self._request_written = True
        self._event("production_navigation_request_written", path=str(target), request=message)

    def _current_route_epoch(self):
        try:
            route = json.loads((self.navigation_dir / "current_route.json").read_text(
                encoding="utf-8"
            ))
        except (OSError, ValueError, TypeError):
            return None
        epoch = route.get("route_epoch") if isinstance(route, dict) else None
        return epoch if isinstance(epoch, int) and not isinstance(epoch, bool) else None

    def _snapshot_current_route(self):
        current = self.navigation_dir / "current_route.json"
        epoch = self._current_route_epoch()
        if epoch is None or not current.is_file():
            return None
        history = self.navigation_dir / "route_history"
        history.mkdir(exist_ok=True)
        target = history / f"route_epoch_{epoch}.json"
        if not target.exists():
            target.write_bytes(current.read_bytes())
        return str(target)

    def _submit_issue21_action(self, index, action, sim_time):
        kind = action["action"]
        previous_route_epoch = self._current_route_epoch()
        previous_route_snapshot = self._snapshot_current_route()
        try:
            previous_route = json.loads((self.navigation_dir / "current_route.json").read_text(
                encoding="utf-8"
            ))
        except (OSError, ValueError, TypeError):
            previous_route = {}
        previous_change_edges = [
            {"route_epoch": edge.get("route_epoch", previous_route_epoch),
             "edge_key": edge.get("edge_key"), "from": edge.get("from"), "to": edge.get("to"),
             "type": edge.get("type")}
            for edge in previous_route.get("edges", []) if isinstance(edge, dict)
            and str(edge.get("type", "")).startswith("change_")
        ] if isinstance(previous_route, dict) else []
        message = {
            "request_id": uuid.uuid4().hex,
            "action": "stop" if kind == "cancel_navigation" else "navigate",
            "scenario_run_id": self.run_id,
        }
        if kind == "request_new_destination":
            message["destination_id"] = action["destination_id"]
        target = self.navigation_dir / "navigation_request.json"
        temporary = target.with_name(f".issue21-action-{index}-{self.run_id}.tmp")
        temporary.write_text(json.dumps(message, indent=2), encoding="utf-8")
        temporary.replace(target)
        self._issue21_actions_done.add(index)
        self._issue21_action_times[kind] = float(sim_time)
        self._event("issue21_action_submitted", action=kind, action_index=index,
                    request=message, previous_route_epoch=previous_route_epoch,
                    previous_route_snapshot=previous_route_snapshot,
                    previous_route_change_edges=previous_change_edges,
                    observed_route_epoch=self._current_route_epoch())

    def _record_issue21_route_epoch(self):
        try:
            route = json.loads((self.navigation_dir / "current_route.json").read_text(
                encoding="utf-8"
            ))
        except (OSError, ValueError, TypeError):
            return
        if not isinstance(route, dict):
            return
        epoch = route.get("route_epoch")
        if isinstance(epoch, bool) or not isinstance(epoch, int):
            return
        if epoch == self._last_issue21_observed_route_epoch:
            return
        self._last_issue21_observed_route_epoch = epoch
        change_edges = [{"route_epoch": edge.get("route_epoch", epoch),
                         "edge_key": edge.get("edge_key"), "from": edge.get("from"),
                         "to": edge.get("to"), "type": edge.get("type")}
                        for edge in route.get("edges", []) if isinstance(edge, dict)
                        and str(edge.get("type", "")).startswith("change_")]
        self._event("issue21_route_observed", route_epoch=epoch,
                    destination_id=route.get("destination_id"),
                    route_change_edges=change_edges, route_json_sha256=hashlib.sha256(
                        json.dumps(route, sort_keys=True, separators=(",", ":")).encode("utf-8")
                    ).hexdigest())

    def _process_issue21_actions(self, sim_time):
        actions = self.config.get("issue21_actions", [])
        state = self._planner_state()
        for index, action in enumerate(actions):
            if index in self._issue21_actions_done:
                continue
            if issue21_action_due(action, sim_time, state, self._issue21_action_times):
                self._submit_issue21_action(index, action, sim_time)

    def _drive_actors_and_log(self, sim_time):
        """Measure physics-backed actors and record the measured state.

        No velocity command is issued here. The truth packet is built later in
        the same controller step and must publish exactly the state recorded in
        this row; ``after_publish`` applies the command once the packet has
        been emitted.
        """
        for actor_cfg in self.config.get("actors", []):
            if actor_cfg.get("control_mode") != "physics_solid_constant_velocity":
                continue
            node = self.supervisor.getFromDef(actor_cfg["def"])
            if node is None:
                continue
            tangent = actor_cfg["velocity"]["lane_tangent_xy"]
            target_speed = float(actor_cfg["velocity"]["speed_mps"])
            current_position = self._position(node)
            current_velocity = self._velocity(node)
            if self._last_position is None or self._last_position[0] != actor_cfg["def"]:
                derivative = None
            else:
                prior_time, prior_position = self._last_position[1], self._last_position[2]
                delta_t = float(sim_time) - prior_time
                derivative = None if delta_t <= 0 else (
                    (current_position[0] - prior_position[0]) * tangent[0]
                    + (current_position[1] - prior_position[1]) * tangent[1]
                ) / delta_t
            get_velocity_along = current_velocity[0] * tangent[0] + current_velocity[1] * tangent[1]
            derivative_along = derivative
            if float(sim_time) - self._last_motion_at >= MOTION_LOG_PERIOD_S:
                row = {
                    "run_id": self.run_id,
                    "scenario_id": self.scenario_id,
                    "simulation_time_s": float(sim_time),
                    "def": actor_cfg["def"],
                    "position_xy_m": current_position[:2],
                    "supervisor_velocity_xy_mps": current_velocity[:2],
                    "velocity_along_lane_mps": get_velocity_along,
                    "position_derivative_along_lane_mps": derivative_along,
                    "target_velocity_along_lane_mps": target_speed,
                    "motion_source": "Webots Supervisor Solid Physics getVelocity plus position difference",
                }
                self.motion.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
                self.motion.flush()
                self._recent_motion.append(row)
                self._recent_motion = self._recent_motion[-256:]
                self._last_motion_at = float(sim_time)
                self._last_position = (actor_cfg["def"], float(sim_time), current_position)

    def after_publish(self, sim_time):
        """Command the constant target velocity after the truth packet is out.

        A Supervisor ``setVelocity`` is visible to a later ``getVelocity`` in
        the same controller step without changing the physics that step already
        integrated. Commanding before ``make_snapshot`` therefore published the
        instruction instead of the measured speed and the independent motion
        oracle rejected every sample after the first. Measuring, publishing,
        then commanding keeps the packet and the motion row on one physical
        sample.
        """
        if sim_time == self._last_velocity_command_at:
            return
        self._last_velocity_command_at = sim_time
        for actor_cfg in self.config.get("actors", []):
            if actor_cfg.get("control_mode") != "physics_solid_constant_velocity":
                continue
            node = self.supervisor.getFromDef(actor_cfg["def"])
            if node is None:
                continue
            tangent = actor_cfg["velocity"]["lane_tangent_xy"]
            target_speed = float(actor_cfg["velocity"]["speed_mps"])
            node.setVelocity([
                target_speed * float(tangent[0]),
                target_speed * float(tangent[1]),
                0.0, 0.0, 0.0, 0.0,
            ])

    def _import_fault_vehicle(self, def_name):
        center = self.config["lane_change"]["target_lane_reference_xy_m"]
        self._import_solid(
            def_name,
            [center[0], center[1], 0.65],
            self.config["ego"]["initial_pose"]["heading_rad"],
            model="Issue22DynamicVehicle",
        )
        self._event("unregistered_vehicle_inserted",
                    **{"def": def_name, "model": "Issue22DynamicVehicle",
                       "position_xy_m": center, "expected_registry_member": False})

    def _fault_active_now(self, fault, sim_time):
        key = fault["id"]
        state = self._fault_states.setdefault(key, {"active": False, "complete": False})
        if state["complete"]:
            return state["active"]
        start = fault.get("start_condition")
        if not state["active"] and self._start_matches(start, sim_time):
            state["active"] = True
            state["started_at_s"] = float(sim_time)
            state["end_at_s"] = float(sim_time) + float(fault.get("duration_s", 0.0))
            self._event("fault_started", fault_id=key, injection_layer=fault["layer"],
                        fault=fault["fault"], recovery=fault.get("recovery"),
                        configured_condition=start)
            if start.get("type") == "planner_state":
                self._fault_execution_identity = self._last_trace_record.get(
                    "active_lane_change_identity")
                self._fault_execution_path = self._last_trace_record.get(
                    "frozen_world_path_m")
            if fault["fault"] == "remove_registered_actor":
                def_name = fault["actor_def"]
                node = self.supervisor.getFromDef(def_name)
                if node is not None:
                    self._fault_actor_state[def_name] = {
                        "export": node.exportString(),
                        "position": self._position(node),
                        "type": node.getTypeName(),
                    }
                    node.remove()
            elif fault["fault"] == "insert_unregistered_vehicle":
                self._import_fault_vehicle(fault["actor_def"])
        if state["active"] and sim_time >= state["end_at_s"]:
            state["active"] = False
            state["complete"] = True
            if fault["fault"] == "remove_registered_actor":
                def_name = fault["actor_def"]
                saved = self._fault_actor_state.get(def_name) or {}
                export = saved.get("export")
                restored = False
                if export:
                    self.children.importMFNodeFromString(-1, export)
                    node = self.supervisor.getFromDef(def_name)
                    restored = (
                        node is not None
                        and node.getTypeName() == saved.get("type")
                        and _poses_match(self._position(node), saved.get("position"))
                    )
                if not restored:
                    self._event("fault_recovery_failed", fault_id=key,
                                injection_layer=fault["layer"], fault=fault["fault"],
                                actor_def=def_name,
                                reason="restored_actor_missing_or_changed",
                                expected_type=saved.get("type"),
                                expected_position=saved.get("position"))
                    self.supervisor.simulationQuit(2)
                    return False
            elif fault["fault"] == "insert_unregistered_vehicle":
                node = self.supervisor.getFromDef(fault["actor_def"])
                if node is not None:
                    node.remove()
                if self.supervisor.getFromDef(fault["actor_def"]) is not None:
                    self._event("fault_recovery_failed", fault_id=key,
                                injection_layer=fault["layer"], fault=fault["fault"],
                                actor_def=fault["actor_def"],
                                reason="unregistered_actor_still_present")
                    self.supervisor.simulationQuit(2)
                    return False
            self._event("fault_recovered", fault_id=key, injection_layer=fault["layer"],
                        fault=fault["fault"], recovery=fault.get("recovery"))
        return state["active"]

    def publisher_action(self, snapshot, sequence, sim_time):
        """Return packets to send; ``None`` means a real publisher-layer drop."""
        active_faults = []
        for fault in self.config.get("faults", []):
            active = self._fault_active_now(fault, sim_time)
            if active and fault["layer"] == "publisher":
                active_faults.append(fault)
        if any(fault["fault"] == "pause_publisher" for fault in active_faults):
            return []
        channel_fault = next((fault for fault in active_faults
                              if fault["fault"] == "change_emitter_channel"), None)
        if channel_fault:
            self.current_channel = int(channel_fault.get("channel", 43))
            self.emitter.setChannel(self.current_channel)
        else:
            self.current_channel = 42
            self.emitter.setChannel(42)
        payload = dict(snapshot)
        sequence_fault = next((fault for fault in active_faults
                               if fault["fault"] == "out_of_order_sequence"), None)
        if sequence_fault:
            payload["sequence"] = max(0, int(sequence) - int(sequence_fault.get("offset", 10)))
        conflict = next((fault for fault in active_faults
                         if fault["fault"] == "conflicting_duplicate_sequence"), None)
        packets = [payload]
        if conflict:
            duplicate = json.loads(json.dumps(payload))
            duplicate["sequence"] = int(sequence)
            if duplicate.get("actors"):
                duplicate["actors"][0]["x_m"] = float(duplicate["actors"][0]["x_m"]) + 1.0
            packets.append(duplicate)
        return packets

    def tick(self, sim_time):
        for actor in self.config.get("actors", []):
            if actor.get("control_mode", "").startswith("physics_solid"):
                node = self.supervisor.getFromDef(actor["def"])
                if node is None and float(sim_time) > 3.0 * self.step_s:
                    raise ScenarioRuntimeError(f"runtime_node_import_not_visible:{actor['def']}")
                actor["_runtime_node"] = node
        self._drive_actors_and_log(sim_time)
        for fault in self.config.get("faults", []):
            self._fault_active_now(fault, sim_time)
        if (not self._request_written
                and self._start_matches(self.config["request_trigger"], float(sim_time))):
            self._write_navigation_request()
        self._process_issue21_actions(float(sim_time))
        self._record_issue21_route_epoch()
        if self._should_stop(float(sim_time)):
            self._event("scenario_stop_condition_reached",
                        condition=self.config.get("stop_condition"))
            self.supervisor.simulationQuit(0)
        if float(sim_time) >= float(self.config["limits"]["simulation_time_s"]):
            self._event("simulation_time_limit_reached", limit_s=self.config["limits"]["simulation_time_s"])
            self.supervisor.simulationQuit(0)

    def _should_stop(self, sim_time):
        condition = self.config.get("stop_condition")
        if not isinstance(condition, dict):
            return False
        kind = condition.get("type")
        record = self._last_trace_record or {}
        if kind == "gate_branch_duration":
            expected = condition.get("equals")
            observed = (record.get("final_gate_reason") == expected
                       or record.get("builder_denial_reason") == expected)
            if observed:
                if self._branch_seen_at is None:
                    self._branch_seen_at = sim_time
                return sim_time - self._branch_seen_at >= float(condition.get("duration_s", 0.5))
            self._branch_seen_at = None
        elif kind == "completion_feedback_and_lane_stable":
            feedback = record.get("completion_feedback")
            if isinstance(feedback, dict):
                try:
                    route = json.loads((self.navigation_dir / "current_route.json").read_text(
                        encoding="utf-8"
                    ))
                    edge = next((item for item in route.get("edges", [])
                                 if item.get("from") == self.config["navigation_request"]["from_waypoint_id"]
                                 and item.get("to") == self.config["navigation_request"]["to_waypoint_id"]), None)
                except (OSError, ValueError, TypeError):
                    edge = None
                if (edge is not None and feedback.get("edge_key") == edge.get("edge_key")
                        and feedback.get("route_epoch") == route.get("route_epoch")
                        and record.get("edge_key") in (None, edge.get("edge_key"))
                        and record.get("route_epoch") == route.get("route_epoch")):
                    self._completion_feedback_seen = dict(feedback)
            identity_matches = bool(
                self._completion_feedback_seen is not None
                and isinstance(record, dict)
                and record.get("edge_key") in (None, self._completion_feedback_seen.get("edge_key"))
                and record.get("route_epoch") == self._completion_feedback_seen.get("route_epoch")
            )
            sample_time = record.get("simulation_time_s")
            configured_gap = condition.get("stable_sample_gap_s")
            if configured_gap is None:
                configured_gap = self.config.get("tolerances", {}).get(
                    "stable_sample_gap_s", max(0.12, getattr(self, "step_s", 0.06) * 2))
            max_sample_gap_s = float(configured_gap)
            if not _finite(sample_time) or float(sample_time) < 0:
                self._completion_stable_since = None
                self._completion_stable_last_sample_time = None
                self._completion_stable_last_sample_record = None
                return False
            sample_time = float(sample_time)
            previous_sample_time = self._completion_stable_last_sample_time
            if previous_sample_time is not None and sample_time == previous_sample_time:
                if record is self._completion_stable_last_sample_record:
                    return False
                self._completion_stable_since = None
                self._completion_stable_last_sample_record = record
                return False
            sample_time_valid = (previous_sample_time is None
                                 or 0 < sample_time - previous_sample_time <= max_sample_gap_s)
            ego_position = self._position(self.ego)
            target = self.config["lane_change"]["target_lane_reference_xy_m"]
            tangent = self.config["lane_change"]["lane_tangent_xy"]
            lateral_error = abs(
                (ego_position[0] - target[0]) * -float(tangent[1])
                + (ego_position[1] - target[1]) * float(tangent[0])
            )
            stable = (sample_time_valid and identity_matches
                      and self._last_planner_state == "IDLE"
                      and lateral_error <= float(condition.get("lateral_tolerance_m", 0.75)))
            if stable:
                if self._completion_stable_since is None:
                    self._completion_stable_since = sample_time
                self._completion_stable_last_sample_time = sample_time
                self._completion_stable_last_sample_record = record
                return sample_time - self._completion_stable_since >= float(
                    condition.get("stable_window_s", 0.75)
                )
            self._completion_stable_since = None
            self._completion_stable_last_sample_time = sample_time
            self._completion_stable_last_sample_record = record
        elif kind == "simulation_time":
            return sim_time >= float(condition["at_s"])
        elif kind == "faults_recovered_fresh_packets":
            states = [self._fault_states.get(item["id"], {}) for item in self.config.get("faults", [])]
            all_recovered = bool(states) and all(state.get("complete") for state in states)
            fresh = (record.get("coverage_valid") is True
                     and isinstance(record.get("packet_age_s"), (int, float))
                     and 0 <= float(record["packet_age_s"]) <= 0.15
                     and record.get("packet_sequence") is not None)
            requires_resume = any(
                item.get("start_condition", {}).get("type") == "planner_state"
                for item in self.config.get("faults", [])
            )
            resumed = (not requires_resume
                       or (record.get("planner_state") == "EXECUTING"
                           and record.get("active_lane_change_identity")
                           == self._fault_execution_identity
                           and record.get("frozen_world_path_m")
                           == self._fault_execution_path))
            if all_recovered and fresh and resumed:
                if self._fault_recovered_stable_since is None:
                    self._fault_recovered_stable_since = sim_time
                return sim_time - self._fault_recovered_stable_since >= float(
                    condition.get("stable_window_s", 0.75)
                )
            self._fault_recovered_stable_since = None
        return False

    def close(self, exit_reason="controller_exit"):
        if self._closed:
            return
        self._event("scenario_controller_exit", reason=exit_reason)
        self.events.close()
        self.motion.close()
        self._closed = True
