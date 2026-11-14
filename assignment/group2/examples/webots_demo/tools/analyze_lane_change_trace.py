"""Summarize an Issue #21 JSONL trace and draw a footprint-aware SVG."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from collections import defaultdict
from itertools import pairwise
from pathlib import Path

from lane_change_map import directed_permission_ranges, permission_record_key

# Conservative root-pose bounds from the BmwX5 collision-box union:
# front 3.6775 m, rear 0.8775 m, total width 1.73 m.
FRONT_M = 3.6775
REAR_M = 0.8775
WIDTH_M = 1.73


def _finite(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def _read_jsonl(path: Path) -> dict:
    rows = []
    issues = []
    try:
        with path.open("r", encoding="utf-8") as stream:
            lines = stream.readlines()
    except OSError as error:
        return {"rows": [], "issues": [{"line": None, "kind": "input_unreadable",
                                          "error": f"{type(error).__name__}: {error}"}]}
    if not lines:
        issues.append({"line": None, "kind": "no_samples"})
    else:
        for line_number, line in enumerate(lines, 1):
            if not line.endswith(("\n", "\r")):
                issues.append({"line": line_number, "kind": "truncated_final_line"})
            try:
                value = json.loads(line)
            except ValueError:
                issues.append({"line": line_number, "kind": "invalid_json"})
                continue
            if isinstance(value, dict):
                value["_line_number"] = line_number
                rows.append(value)
            else:
                issues.append({"line": line_number, "kind": "row_is_not_object"})
    if not rows and not any(item.get("kind") == "no_samples" for item in issues):
        issues.append({"line": None, "kind": "no_samples"})
    return {"rows": rows, "issues": issues}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _sha256_if_file(path: Path | None) -> str | None:
    return _sha256(path) if path is not None and path.is_file() else None


def _nonfinite_fields(value, prefix="") -> list[str]:
    fields = []
    if isinstance(value, float) and not math.isfinite(value):
        fields.append(prefix or "<value>")
    elif isinstance(value, dict):
        for key, item in value.items():
            fields.extend(_nonfinite_fields(item, f"{prefix}.{key}" if prefix else str(key)))
    elif isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            fields.extend(_nonfinite_fields(item, f"{prefix}[{index}]"))
    return fields


def _validate_rows(rows: list[dict]) -> list[dict]:
    issues = []
    previous_time = None
    required = ("run_id", "simulation_time_s", "ego_position_xy_m", "ego_heading_rad",
                "ego_state_timestamp_s", "ego_speed_mps", "planner_state", "scenario_id",
                "final_gate_result", "emergency_stop", "target_speed_mps", "throttle", "brake",
                "completion_feedback", "frozen_world_path_m", "active_lane_change_identity")
    nonnullable = ("run_id", "simulation_time_s", "ego_position_xy_m", "ego_heading_rad",
                   "ego_state_timestamp_s", "ego_speed_mps", "planner_state", "scenario_id",
                   "final_gate_result", "emergency_stop", "target_speed_mps", "throttle", "brake")
    for row in rows:
        line = row.get("_line_number")
        for field in _nonfinite_fields(row):
            if field != "_line_number":
                issues.append({"line": line, "kind": "non_finite_field", "field": field})
        for field in required:
            if field not in row or (field in nonnullable and row[field] is None):
                issues.append({"line": line, "kind": "missing_required_field", "field": field})
        if "run_id" in row and (not isinstance(row.get("run_id"), str) or not row["run_id"]):
            issues.append({"line": line, "kind": "invalid_run_id"})
        timestamp = row.get("simulation_time_s")
        if not _finite(timestamp):
            issues.append({"line": line, "kind": "invalid_numeric_field",
                           "field": "simulation_time_s"})
            continue
        for field in ("ego_state_timestamp_s", "ego_heading_rad", "ego_speed_mps",
                      "target_speed_mps", "throttle", "brake"):
            if not _finite(row.get(field)):
                issues.append({"line": line, "kind": "invalid_numeric_field", "field": field})
        if _finite(row.get("ego_state_timestamp_s")) and abs(
                float(row["ego_state_timestamp_s"]) - float(timestamp)) > 0.1:
            issues.append({"line": line, "kind": "state_timestamp_mismatch",
                           "simulation_time_s": float(timestamp),
                           "ego_state_timestamp_s": float(row["ego_state_timestamp_s"])})
        if _finite(row.get("ego_speed_mps")) and float(row["ego_speed_mps"]) < 0:
            issues.append({"line": line, "kind": "negative_ego_speed"})
        timestamp = float(timestamp)
        if previous_time is not None and timestamp <= previous_time:
            issues.append({"line": line,
                           "kind": "duplicate_timestamp" if timestamp == previous_time
                           else "time_reversed",
                           "previous_time_s": previous_time, "time_s": timestamp})
        previous_time = timestamp
        position = row.get("ego_position_xy_m")
        if (not isinstance(position, (list, tuple)) or len(position) < 2
                or not all(_finite(item) for item in position[:2])):
            issues.append({"line": line, "kind": "invalid_ego_position"})
        if row.get("planner_state") not in ("IDLE", "EXECUTING", "RETURNING"):
            issues.append({"line": line, "kind": "invalid_planner_state"})
        phase = row.get("lane_change_phase")
        if phase is not None and phase not in (
            "IDLE", "ACTIVE", "HOLD", "WAIT_IN_PLACE", "RETURNING",
        ):
            issues.append({"line": line, "kind": "invalid_lane_change_phase"})
        if row.get("lane_change_exit_decision") not in (
            None, "return_to_source", "returned_to_source",
            "complete_under_truth_after_visual_timeout",
            "wait_in_place", "return_hold", "return_timeout_wait",
        ):
            issues.append({"line": line, "kind": "invalid_lane_change_exit_decision"})
        aborted = row.get("lane_change_aborted_identity")
        if aborted is not None and (
            not isinstance(aborted, (list, tuple)) or len(aborted) != 2
            or _identity({"route_epoch": aborted[0], "edge_key": aborted[1]}) is None
        ):
            issues.append({"line": line, "kind": "invalid_aborted_identity"})
        if row.get("completion_feedback") is not None and not isinstance(
                row.get("completion_feedback"), dict):
            issues.append({"line": line, "kind": "invalid_completion_feedback"})
        if row.get("frozen_world_path_m") is not None and _path_fingerprint(row) is None:
            issues.append({"line": line, "kind": "invalid_frozen_world_path"})
        active_identity = row.get("active_lane_change_identity")
        if active_identity is not None and _identity({
                "route_epoch": active_identity[0] if isinstance(active_identity, (list, tuple))
                and len(active_identity) == 2 else None,
                "edge_key": active_identity[1] if isinstance(active_identity, (list, tuple))
                and len(active_identity) == 2 else None,
        }) is None:
            issues.append({"line": line, "kind": "invalid_active_lane_change_identity"})
        if row.get("planner_state") == "EXECUTING" and (
                _identity(row) is None or active_identity != [row.get("route_epoch"), row.get("edge_key")]
                and active_identity != (row.get("route_epoch"), row.get("edge_key"))):
            issues.append({"line": line, "kind": "executing_without_matching_active_identity"})
        # "completed" is the completion handshake row: the planner reported the
        # completion of this row's own edge on this very cycle. It is evidence,
        # never a denial and never an authorization.
        if row.get("final_gate_result") not in (
                "accepted", "completed", "denied", "maintained", "not_requested"):
            issues.append({"line": line, "kind": "invalid_gate_result"})
        if row.get("final_gate_result") in ("accepted", "completed", "denied", "maintained"):
            for field in ("route_epoch", "edge_key", "from_lane_id", "to_lane_id"):
                if row.get(field) is None:
                    issues.append({"line": line, "kind": "missing_gate_identity_field",
                                   "field": field})
            epoch = row.get("route_epoch")
            if (isinstance(epoch, bool) or not isinstance(epoch, int) or epoch < 0
                    or not isinstance(row.get("edge_key"), str) or not row["edge_key"]):
                issues.append({"line": line, "kind": "invalid_gate_identity"})
        if row.get("final_gate_result") == "accepted" and (
                not isinstance(row.get("boundary_permission_key"), str)
                or not row["boundary_permission_key"]):
            issues.append({"line": line, "kind": "accepted_without_permission_identity"})
    return issues


def _identity(row: dict) -> tuple | None:
    epoch, edge_key = row.get("route_epoch"), row.get("edge_key")
    if (isinstance(epoch, bool) or not isinstance(epoch, int)
            or not isinstance(edge_key, str) or not edge_key):
        return None
    return epoch, edge_key


def _feedback_matches(row: dict, identity: tuple) -> bool:
    feedback = row.get("completion_feedback")
    return (isinstance(feedback, dict)
            and feedback.get("route_epoch") == identity[0]
            and feedback.get("edge_key") == identity[1])


def _completion_identity_matches(row: dict, identity: tuple) -> bool:
    """True when the planner reported this completion on this very cycle.

    The bridge hands the completion to the navigation advisor on the NEXT cycle
    (completion_feedback), while the planner records it on the cycle it happens
    (completed_lane_change_identity). Both are the same evidence and either one
    may carry it, so every completion consumer accepts both.
    """
    reported = row.get("completed_lane_change_identity")
    if not isinstance(reported, (list, tuple)) or len(reported) != 2:
        return False
    route_epoch, edge_key = reported
    if isinstance(route_epoch, bool) or not isinstance(route_epoch, int):
        return False
    return route_epoch == identity[0] and edge_key == identity[1]


def _completed_here(row: dict, identity: tuple) -> bool:
    return _feedback_matches(row, identity) or _completion_identity_matches(row, identity)


def _path_fingerprint(row: dict) -> str | None:
    path = row.get("frozen_world_path_m")
    if not isinstance(path, (list, tuple)) or not path:
        return None
    return json.dumps(path, separators=(",", ":"), sort_keys=True, allow_nan=False)


def _lane_point_at(graph: dict, lane_id: str, station: float):
    lane = graph.get("lanes", {}).get(lane_id)
    if not isinstance(lane, dict):
        return None
    points = [graph.get("waypoints", {}).get(item)
              for item in lane.get("waypoint_ids", ())]
    points = [item for item in points if isinstance(item, dict)]
    for first, second in pairwise(points):
        s0, s1 = float(first.get("road_s_m", math.nan)), float(second.get("road_s_m", math.nan))
        if not _finite(s0) or not _finite(s1) or abs(s1 - s0) <= 1e-9:
            continue
        if min(s0, s1) - 1e-6 <= station <= max(s0, s1) + 1e-6:
            ratio = (station - s0) / (s1 - s0)
            x = float(first["x"]) + ratio * (float(second["x"]) - float(first["x"]))
            y = float(first["y"]) + ratio * (float(second["y"]) - float(first["y"]))
            heading = float(first.get("heading_rad", 0.0))
            return x, y, heading
    return None


def _project_lane_station(graph: dict, lane_id: str, position) -> float | None:
    lane = graph.get("lanes", {}).get(lane_id)
    if not isinstance(lane, dict):
        return None
    points = [graph.get("waypoints", {}).get(item)
              for item in lane.get("waypoint_ids", ())]
    points = [item for item in points if isinstance(item, dict)]
    best = None
    for first, second in pairwise(points):
        x0, y0 = float(first["x"]), float(first["y"])
        x1, y1 = float(second["x"]), float(second["y"])
        dx, dy = x1 - x0, y1 - y0
        length2 = dx * dx + dy * dy
        if length2 <= 1e-9:
            continue
        ratio = max(0.0, min(1.0,
            ((float(position[0]) - x0) * dx + (float(position[1]) - y0) * dy) / length2
        ))
        px, py = x0 + ratio * dx, y0 + ratio * dy
        distance = math.hypot(float(position[0]) - px, float(position[1]) - py)
        station = float(first["road_s_m"]) + ratio * (
            float(second["road_s_m"]) - float(first["road_s_m"])
        )
        if best is None or distance < best[0]:
            best = (distance, station)
    return best[1] if best is not None else None


def _distance_to_lane(graph: dict, lane_id: str, position) -> float | None:
    lane = graph.get("lanes", {}).get(lane_id)
    if not isinstance(lane, dict):
        return None
    points = [graph.get("waypoints", {}).get(item) for item in lane.get("waypoint_ids", ())]
    points = [item for item in points if isinstance(item, dict)]
    best = None
    for first, second in pairwise(points):
        x0, y0 = float(first["x"]), float(first["y"])
        x1, y1 = float(second["x"]), float(second["y"])
        dx, dy = x1 - x0, y1 - y0
        length2 = dx * dx + dy * dy
        if length2 <= 1e-9:
            continue
        ratio = max(0.0, min(1.0,
            ((float(position[0]) - x0) * dx + (float(position[1]) - y0) * dy) / length2
        ))
        distance = math.hypot(float(position[0]) - (x0 + ratio * dx),
                              float(position[1]) - (y0 + ratio * dy))
        best = distance if best is None else min(best, distance)
    return best


def _footprint(row: dict) -> list[tuple[float, float]] | None:
    pos = row.get("ego_position_xy_m")
    heading = row.get("ego_heading_rad")
    if (not isinstance(pos, (list, tuple)) or len(pos) < 2
            or not _finite(pos[0]) or not _finite(pos[1]) or not _finite(heading)):
        return None
    c, s = math.cos(float(heading)), math.sin(float(heading))
    half = WIDTH_M / 2.0
    local = ((FRONT_M, half), (FRONT_M, -half),
             (-REAR_M, -half), (-REAR_M, half))
    return [(float(pos[0]) + c * x - s * y, float(pos[1]) + s * x + c * y)
            for x, y in local]


def _boundary_clearance(row: dict, graph: dict) -> tuple[float, float] | None:
    source_lane, target_lane = row.get("from_lane_id"), row.get("to_lane_id")
    station = row.get("observed_source_road_s_m")
    position = row.get("ego_position_xy_m")
    corners = _footprint(row)
    if not source_lane or not target_lane or corners is None:
        return None
    if not _finite(station) and isinstance(position, (list, tuple)) and len(position) >= 2:
        station = _project_lane_station(graph, source_lane, position)
    if not _finite(station):
        return None
    source = _lane_point_at(graph, source_lane, float(station))
    target = _lane_point_at(graph, target_lane, float(station))
    if source is None or target is None:
        return None
    dx, dy = source[0] - target[0], source[1] - target[1]
    norm = math.hypot(dx, dy)
    if norm <= 1e-9:
        return None
    nx, ny = dx / norm, dy / norm  # positive points toward the source lane
    bx, by = (source[0] + target[0]) / 2.0, (source[1] + target[1]) / 2.0
    signed_root = (float(position[0]) - bx) * nx + (float(position[1]) - by) * ny
    signed_corners = [(x - bx) * nx + (y - by) * ny for x, y in corners]
    return min(signed_corners), signed_root


def _parking_distance(row: dict, graph: dict) -> float | None:
    waypoint_id = row.get("from_waypoint_id")
    point = graph.get("waypoints", {}).get(waypoint_id)
    pos = row.get("ego_position_xy_m")
    if (not isinstance(point, dict) or not isinstance(pos, (list, tuple)) or len(pos) < 2):
        return None
    heading = point.get("heading_rad")
    if not _finite(heading):
        return None
    tx, ty = math.cos(float(heading)), math.sin(float(heading))
    return ((float(point["x"]) - float(pos[0])) * tx
            + (float(point["y"]) - float(pos[1])) * ty)


def _summarize(rows: list[dict], graph: dict) -> dict:
    by_identity = defaultdict(list)
    invariants = []
    clearance_samples = []
    waiting_clearance_samples = []
    parking_samples = []
    authorized_identities = set()
    completed_identities = set()
    aborted_identities = defaultdict(int)
    frozen_paths = {}
    latest_epoch = None
    active_execution_identity = None
    for row in rows:
        epoch, edge_key = row.get("route_epoch"), row.get("edge_key")
        identity = _identity(row)
        if identity is not None:
            by_identity[(epoch, edge_key)].append(row)
        aborted = row.get("lane_change_aborted_identity")
        if (isinstance(aborted, (list, tuple)) and len(aborted) == 2
                and _identity({"route_epoch": aborted[0], "edge_key": aborted[1]}) is not None):
            aborted_identities[(aborted[0], aborted[1])] += 1
        if isinstance(epoch, int) and not isinstance(epoch, bool):
            if latest_epoch is not None and epoch < latest_epoch:
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": {"route_epoch": epoch, "edge_key": edge_key},
                    "violation": "route_epoch_moved_backwards_old_authorization_may_not_resume",
                })
            latest_epoch = max(latest_epoch if latest_epoch is not None else epoch, epoch)
        was_authorized = identity in authorized_identities if identity else False
        completed_here = bool(identity and _completed_here(row, identity))
        margin = _boundary_clearance(row, graph)
        if margin is not None:
            clearance, root_side = margin
            row["body_signed_margin_to_boundary_m"] = clearance
            clearance_samples.append(clearance)
            if (root_side >= 0.0 and row.get("planner_state") != "EXECUTING"
                    and row.get("edge_key")):
                waiting_clearance_samples.append(clearance)
            if clearance < -1e-6:
                epoch_is_current = (identity is not None and latest_epoch == identity[0])
                phase_allows_crossing = (
                    row.get("planner_state") == "EXECUTING" or completed_here
                    or bool(identity and identity in completed_identities)
                )
                if not (was_authorized and epoch_is_current and phase_allows_crossing):
                    invariants.append({
                        "line": row.get("_line_number"),
                        "edge_identity": (None if identity is None else {
                            "route_epoch": identity[0], "edge_key": identity[1],
                        }),
                        "body_signed_margin_to_boundary_m": clearance,
                        "violation": "unauthorized_body_crossing",
                        "acceptance_condition": "unauthorized_body_crossing",
                    })
        parking = _parking_distance(row, graph)
        if parking is not None:
            row["directed_distance_to_source_m"] = parking
            parking_samples.append((row, parking))
        if (row.get("emergency_stop") is True
                and (row.get("target_speed_mps") != 0
                     or row.get("throttle", 0) > 1e-6
                     or row.get("brake", 0) < 0.99)):
            invariants.append({
                "line": row.get("_line_number"),
                "edge_identity": (None if identity is None else {
                    "route_epoch": identity[0], "edge_key": identity[1],
                }),
                "violation": "emergency_stop_without_zero_speed_target_and_full_brake",
                "target_speed_mps": row.get("target_speed_mps"),
                "throttle": row.get("throttle"), "brake": row.get("brake"),
            })
        if row.get("planner_state") == "EXECUTING":
            active_pair = row.get("active_lane_change_identity")
            active_pair = tuple(active_pair) if isinstance(active_pair, (list, tuple)) \
                and len(active_pair) == 2 else None
            if identity is None or active_pair != identity:
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": (None if identity is None else {
                        "route_epoch": identity[0], "edge_key": identity[1],
                    }),
                    "active_lane_change_identity": active_pair,
                    "violation": "executing_without_matching_active_identity",
                })
            if (active_execution_identity is not None and active_pair is not None
                    and active_pair != active_execution_identity
                    and active_execution_identity not in completed_identities):
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": {"route_epoch": active_pair[0], "edge_key": active_pair[1]},
                    "previous_edge_identity": {"route_epoch": active_execution_identity[0],
                                                "edge_key": active_execution_identity[1]},
                    "violation": "request_identity_replaced_during_execution",
                })
            if active_pair is not None:
                active_execution_identity = active_pair
            fingerprint = _path_fingerprint(row)
            if identity is not None:
                prior_path = frozen_paths.setdefault(identity, fingerprint)
                if fingerprint is None:
                    invariants.append({
                        "line": row.get("_line_number"),
                        "edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
                        "violation": "executing_without_frozen_world_path",
                    })
                elif prior_path is not None and fingerprint != prior_path:
                    invariants.append({
                        "line": row.get("_line_number"),
                        "edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
                        "violation": "frozen_world_path_replaced_during_execution",
                    })
            active_identity = row.get("active_lane_change_identity")
            if (not row.get("edge_key") or not isinstance(active_identity, (list, tuple))
                    or len(active_identity) != 2
                    or active_identity != [row.get("route_epoch"), row.get("edge_key")]
                    and tuple(active_identity) != (row.get("route_epoch"), row.get("edge_key"))):
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": (None if _identity(row) is None else {
                        "route_epoch": row["route_epoch"], "edge_key": row["edge_key"],
                    }),
                    "violation": "active_lane_change_identity_does_not_match_gate",
                })
        if (identity is not None and row.get("final_gate_result") == "maintained"
                and row.get("planner_state") == "EXECUTING"):
            fingerprint = _path_fingerprint(row)
            if identity in frozen_paths and fingerprint != frozen_paths[identity]:
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
                    "violation": "recovery_changed_frozen_world_path",
                })
        if (row.get("final_gate_result") == "accepted"
                and (not _finite(row.get("observation_age_s"))
                     or float(row["observation_age_s"]) < -0.02
                     or float(row["observation_age_s"]) > 0.15)):
            invariants.append({
                "line": row.get("_line_number"),
                "edge_identity": (None if identity is None else {
                    "route_epoch": identity[0], "edge_key": identity[1],
                }),
                "violation": "accepted_without_fresh_timestamped_observation",
                "observation_age_s": row.get("observation_age_s"),
            })
        if row.get("completion_feedback") and identity and not completed_here:
            invariants.append({
                "line": row.get("_line_number"),
                "edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
                "violation": "completion_feedback_identity_mismatch",
            })
        if row.get("final_gate_result") == "accepted" and identity:
            if latest_epoch != identity[0]:
                invariants.append({
                    "line": row.get("_line_number"),
                    "edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
                    "violation": "old_authorization_revived_after_route_epoch_change",
                })
            else:
                authorized_identities.add(identity)
        if completed_here and identity:
            completed_identities.add(identity)
            if active_execution_identity == identity:
                active_execution_identity = None

    identities = []
    for (epoch, edge_key), samples in sorted(by_identity.items(), key=lambda item: str(item[0])):
        samples.sort(key=lambda row: (float(row.get("simulation_time_s", 0.0)),
                                      row.get("_line_number", 0)))
        times = [float(row["simulation_time_s"]) for row in samples
                 if _finite(row.get("simulation_time_s"))]
        accepted = [row for row in samples if row.get("final_gate_result") == "accepted"]
        # "completed" rows are completion evidence, so they join neither the
        # held rows (a denial) nor the accepted rows (an authorization).
        held = [row for row in samples if row.get("final_gate_result") == "denied"]
        maintained = [row for row in samples if row.get("final_gate_result") == "maintained"]
        completed = [row for row in samples if row.get("completion_feedback")]
        recovery_candidates = [row for row in [*maintained, *accepted] if held and
                               float(row.get("simulation_time_s", -math.inf)) >
                               float(held[0].get("simulation_time_s", math.inf))]
        recovery = min(recovery_candidates, key=lambda row: float(row["simulation_time_s"])) \
            if recovery_candidates else None
        events = []
        prior_accepted = False
        prior_hold = False
        for row in samples:
            if row.get("final_gate_result") == "accepted":
                if prior_hold and not prior_accepted:
                    events.append({"phase": "recovered", "time_s": row.get("simulation_time_s"),
                                   "line": row.get("_line_number")})
                events.append({"phase": "accepted", "time_s": row.get("simulation_time_s"),
                               "line": row.get("_line_number")})
                prior_accepted = True
            elif row.get("final_gate_result") == "denied":
                events.append({"phase": "hold", "time_s": row.get("simulation_time_s"),
                               "line": row.get("_line_number")})
                prior_hold = True
            elif row.get("final_gate_result") == "maintained" and prior_hold:
                events.append({"phase": "recovered", "time_s": row.get("simulation_time_s"),
                               "line": row.get("_line_number")})
            if _feedback_matches(row, (epoch, edge_key)):
                events.append({"phase": "completed", "time_s": row.get("simulation_time_s"),
                               "line": row.get("_line_number")})
        phase_order_valid = True
        phases = [event["phase"] for event in events]
        if "recovered" in phases and ("hold" not in phases or phases.index("recovered") < phases.index("hold")):
            phase_order_valid = False
        if "completed" in phases:
            completed_index = phases.index("completed")
            if "accepted" not in phases[:completed_index]:
                phase_order_valid = False
            last_hold_index = max((index for index, phase in enumerate(phases[:completed_index])
                                   if phase == "hold"), default=-1)
            last_recovery_index = max((index for index, phase in enumerate(phases[:completed_index])
                                       if phase == "recovered"), default=-1)
            if last_hold_index > last_recovery_index:
                phase_order_valid = False
        fault_windows = []
        for fault in sorted({row.get("test_fault_injected") for row in samples
                             if isinstance(row.get("test_fault_injected"), str)}):
            injected_rows = [row for row in samples if row.get("test_fault_injected") == fault]
            last_fault_time = max(float(row["simulation_time_s"]) for row in injected_rows
                                  if _finite(row.get("simulation_time_s")))
            after_fault = next((row for row in samples
                                if _finite(row.get("simulation_time_s"))
                                and float(row["simulation_time_s"]) > last_fault_time
                                and row.get("test_fault_injected") != fault), None)
            fault_windows.append({
                "fault": fault,
                "start_time_s": min(float(row["simulation_time_s"]) for row in injected_rows
                                     if _finite(row.get("simulation_time_s"))),
                "last_injected_time_s": last_fault_time,
                "observed_end_time_s": (after_fault.get("simulation_time_s") if after_fault else None),
                "edge_identity": {"route_epoch": epoch, "edge_key": edge_key},
                "planner_states": sorted({row.get("planner_state") for row in injected_rows}),
                "sample_count": len(injected_rows),
            })
        distances = [distance for row, distance in parking_samples
                     if row.get("route_epoch") == epoch and row.get("edge_key") == edge_key]
        # Evidence-loss lifecycle: HOLD/WAIT_IN_PLACE cycles, HOLD -> ACTIVE
        # transitions, the longest hold, and every exit decision taken.
        lifecycle_hold_count = sum(
            1 for row in samples
            if row.get("lane_change_phase") in ("HOLD", "WAIT_IN_PLACE")
        )
        lifecycle_recovery_count = 0
        previous_phase = None
        for row in samples:
            current_phase = row.get("lane_change_phase")
            if (previous_phase in ("HOLD", "WAIT_IN_PLACE") and current_phase == "ACTIVE"):
                lifecycle_recovery_count += 1
            previous_phase = current_phase
        hold_elapsed = [float(row["lane_change_hold_elapsed_s"]) for row in samples
                        if _finite(row.get("lane_change_hold_elapsed_s"))]
        exit_decisions = sorted({row.get("lane_change_exit_decision") for row in samples
                                 if isinstance(row.get("lane_change_exit_decision"), str)})
        aborted_here = aborted_identities.get((epoch, edge_key), 0)
        identities.append({
            "route_epoch": epoch, "edge_key": edge_key,
            "from_waypoint_id": next((row.get("from_waypoint_id") for row in samples
                                      if row.get("from_waypoint_id")), None),
            "to_waypoint_id": next((row.get("to_waypoint_id") for row in samples
                                    if row.get("to_waypoint_id")), None),
            "boundary_permission_key": next((row.get("boundary_permission_key") for row in samples
                                             if row.get("boundary_permission_key")), None),
            "direction": next((row.get("direction") for row in samples if row.get("direction")), None),
            "side": next((row.get("side") for row in samples if row.get("side")), None),
            "first_time_s": min(times) if times else None,
            "last_time_s": max(times) if times else None,
            "first_authorized_time_s": next((row.get("simulation_time_s") for row in accepted), None),
            "first_hold_time_s": next((row.get("simulation_time_s") for row in held), None),
            "first_recovery_time_s": recovery.get("simulation_time_s") if recovery else None,
            "hold_count": len(held),
            "recovery_count": len([row for row in [*maintained, *accepted] if held and
                                    float(row.get("simulation_time_s", -math.inf)) >
                                    float(held[0].get("simulation_time_s", math.inf))]),
            "completion_feedback_count": len(completed),
            "phase_events": events,
            "phase_order_valid": phase_order_valid,
            "lifecycle_hold_count": lifecycle_hold_count,
            "lifecycle_recovery_count": lifecycle_recovery_count,
            "hold_elapsed_max_s": max(hold_elapsed) if hold_elapsed else None,
            "exit_decisions": exit_decisions,
            "aborted_cycle_count": aborted_here,
            "return_completed": "returned_to_source" in exit_decisions,
            "wait_in_place_count": sum(
                1 for row in samples if row.get("lane_change_phase") == "WAIT_IN_PLACE"
            ),
            "observed_fault_windows": fault_windows,
            "parking_distance_min_m": min(distances) if distances else None,
            "sample_count": len(samples),
        })
    return {
        "sample_count": len(rows),
        "edge_identity_count": len(identities),
        "edge_identities": identities,
        "minimum_body_clearance_to_permission_boundary_m": min(clearance_samples)
            if clearance_samples else None,
        "minimum_waiting_body_clearance_to_permission_boundary_m": min(
            waiting_clearance_samples, default=None
        ),
        "minimum_directed_distance_to_edge_m": min((value for _, value in parking_samples),
                                                   default=None),
        "invariant_violation_count": len(invariants),
        "invariant_violations": invariants,
        "vehicle_footprint_model_m": {
            "front_from_root": FRONT_M, "rear_from_root": REAR_M, "width": WIDTH_M,
            "source": "Webots R2025a projects/vehicles/protos/bmw/BmwX5.proto collision boxes",
        },
    }


def _write_svg(rows: list[dict], graph: dict, output: Path) -> None:
    samples = [row for row in rows if _footprint(row) is not None]
    if not samples:
        raise ValueError("trace has no valid ego pose rows for trajectory plotting")
    bounds_points = []
    for row in samples:
        bounds_points.extend(_footprint(row))
    selected = {(row.get("from_lane_id"), row.get("to_lane_id"))
                for row in samples if row.get("from_lane_id") and row.get("to_lane_id")}
    boundary_lines = []
    for source_lane, target_lane in selected:
        source = graph.get("lanes", {}).get(source_lane, {})
        target = graph.get("lanes", {}).get(target_lane, {})
        src_nodes = [graph.get("waypoints", {}).get(item)
                     for item in source.get("waypoint_ids", ())]
        dst_nodes = [graph.get("waypoints", {}).get(item)
                     for item in target.get("waypoint_ids", ())]
        dst_by_s = {round(float(item["road_s_m"]), 2): item for item in dst_nodes
                    if isinstance(item, dict) and _finite(item.get("road_s_m"))}
        points = []
        for item in src_nodes:
            if not isinstance(item, dict) or not _finite(item.get("road_s_m")):
                continue
            other = dst_by_s.get(round(float(item["road_s_m"]), 2))
            if other:
                points.append(((float(item["x"]) + float(other["x"])) / 2.0,
                               (float(item["y"]) + float(other["y"])) / 2.0))
        if len(points) >= 2:
            boundary_lines.append(points)
            bounds_points.extend(points)
    min_x = min(point[0] for point in bounds_points)
    max_x = max(point[0] for point in bounds_points)
    min_y = min(point[1] for point in bounds_points)
    max_y = max(point[1] for point in bounds_points)
    pad = max(4.0, 0.08 * max(max_x - min_x, max_y - min_y, 1.0))
    min_x, max_x, min_y, max_y = min_x - pad, max_x + pad, min_y - pad, max_y + pad
    width, height = 1100.0, 750.0
    scale = min(width / max(1e-6, max_x - min_x), height / max(1e-6, max_y - min_y))
    def xy(point):
        return ((point[0] - min_x) * scale,
                height - (point[1] - min_y) * scale)
    def point_list(points):
        return " ".join(f"{x:.1f},{y:.1f}" for x, y in map(xy, points))

    lines = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="750" viewBox="0 0 1100 750">',
        '<rect width="1100" height="750" fill="#fbfcfe"/>',
        '<text x="24" y="30" font-family="sans-serif" font-size="18" fill="#172033">Issue #21 lane-change trace</text>',
    ]
    for points in boundary_lines:
        lines.append(f'<polyline points="{point_list(points)}" fill="none" stroke="#b78a16" stroke-width="2" stroke-dasharray="7 6"/>')
    trajectory = [(float(row["ego_position_xy_m"][0]), float(row["ego_position_xy_m"][1]))
                  for row in samples]
    lines.append(f'<polyline points="{point_list(trajectory)}" fill="none" stroke="#1769aa" stroke-width="3"/>')
    stride = max(1, len(samples) // 16)
    for index, row in enumerate(samples[::stride]):
        corners = _footprint(row)
        color = "#dd4b39" if row.get("emergency_stop") else "#2b8a3e"
        lines.append(f'<polygon points="{point_list(corners)}" fill="{color}" fill-opacity="0.15" stroke="{color}" stroke-width="1.4"/>')
    for row, color in ((samples[0], "#1769aa"), (samples[-1], "#6f42c1")):
        point = xy(tuple(row["ego_position_xy_m"][:2]))
        lines.append(f'<circle cx="{point[0]:.1f}" cy="{point[1]:.1f}" r="5" fill="{color}"/>')
    lines.extend([
        '<line x1="30" y1="710" x2="62" y2="710" stroke="#1769aa" stroke-width="3"/><text x="68" y="715" font-family="sans-serif" font-size="13">ego path</text>',
        '<line x1="160" y1="710" x2="192" y2="710" stroke="#b78a16" stroke-width="2" stroke-dasharray="7 6"/><text x="198" y="715" font-family="sans-serif" font-size="13">permission boundary</text>',
        '<rect x="360" y="702" width="26" height="15" fill="#2b8a3e" fill-opacity=".15" stroke="#2b8a3e"/><text x="392" y="715" font-family="sans-serif" font-size="13">vehicle footprint</text>',
        '<text x="24" y="740" font-family="sans-serif" font-size="11" fill="#596579">Footprint dimensions use the checked-in Webots BmwX5 collision-box bounds.</text>',
        '</svg>',
    ])
    output.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _load_case(manifest_path: Path | None, scenario_id: str | None) -> tuple[dict | None, list[str]]:
    if manifest_path is None or not scenario_id:
        return None, ["scenario_id_or_manifest_missing"]
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return None, [f"manifest_unreadable:{type(error).__name__}"]
    from verify_issue21_scenario import _validate_destination_references, _validate_manifest

    validation = [*_validate_manifest(manifest),
                  *_validate_destination_references(manifest, manifest_path)]
    if validation:
        return None, [f"manifest_schema_invalid:{item}" for item in validation]
    cases = [item for item in manifest.get("cases", [])
             if item.get("scenario_id") == scenario_id]
    if len(cases) != 1:
        return None, ["scenario_not_found_or_ambiguous_in_manifest"]
    return cases[0], []


def _validate_scene_evidence(events: list[dict], rows: list[dict], scenario_id: str | None,
                             manifest_path: Path | None, graph_path: Path,
                             world_argument: Path | None) -> dict:
    issues = []
    starts = [event for event in events if event.get("event") == "scenario_started"]
    if len(starts) != 1:
        issues.append({"kind": "missing_scenario_start_event" if not starts
                       else "duplicate_scenario_start_event", "count": len(starts)})
    start = starts[0] if len(starts) == 1 else {}
    manifest_world = None
    if manifest_path is not None:
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest_world = manifest.get("world") if isinstance(manifest, dict) else None
        except (OSError, TypeError, ValueError):
            issues.append({"kind": "manifest_world_unavailable"})
    expected_world = world_argument.resolve() if world_argument else (
        (Path(manifest_world) if Path(manifest_world).is_absolute()
         else Path(__file__).resolve().parents[3] / manifest_world).resolve()
        if isinstance(manifest_world, str) and manifest_world else None
    )
    actual_world_value = start.get("world_path")
    actual_world = None
    if isinstance(actual_world_value, str) and actual_world_value:
        actual_world_path = Path(actual_world_value)
        actual_world = (actual_world_path if actual_world_path.is_absolute()
                        else Path(__file__).resolve().parents[3] / actual_world_path).resolve()
    if expected_world is None or not expected_world.is_file():
        issues.append({"kind": "world_input_missing", "path": str(expected_world) if expected_world else None})
    if actual_world is None:
        issues.append({"kind": "scene_event_world_path_missing"})
    elif expected_world is not None and actual_world != expected_world:
        issues.append({"kind": "scene_world_path_mismatch", "expected": str(expected_world),
                       "actual": str(actual_world)})
    world_path = expected_world if expected_world and expected_world.is_file() else actual_world
    world_hash = _sha256_if_file(world_path)
    world_version = None
    if world_path and world_path.is_file():
        try:
            first_line = world_path.open("r", encoding="utf-8", errors="replace").readline().strip()
            if first_line.startswith("#VRML_SIM "):
                world_version = first_line.split()[1]
        except OSError:
            pass
    expected_hashes = {
        "world_sha256": world_hash,
        "waypoint_graph_sha256": _sha256_if_file(graph_path),
    }
    for field, expected_hash in expected_hashes.items():
        observed_hash = start.get(field)
        if not isinstance(observed_hash, str) or len(observed_hash) != 64:
            issues.append({"kind": "scene_hash_missing", "field": field})
        elif expected_hash is None or observed_hash.lower() != expected_hash.lower():
            issues.append({"kind": "scene_hash_mismatch", "field": field,
                           "expected": expected_hash, "actual": observed_hash})
    policy_path_value = start.get("policy_path")
    policy_path = None
    if isinstance(policy_path_value, str) and policy_path_value:
        policy_candidate = Path(policy_path_value)
        policy_path = (policy_candidate if policy_candidate.is_absolute()
                       else Path(__file__).resolve().parents[3] / policy_candidate).resolve()
    expected_policy_path = (Path(__file__).resolve().parents[3]
                            / "examples/webots_demo/worlds/group2_city_demo_baseline.lane_change_policy.json").resolve()
    if policy_path is not None and policy_path != expected_policy_path:
        issues.append({"kind": "scene_policy_path_mismatch",
                       "expected": str(expected_policy_path), "actual": str(policy_path)})
    policy_hash = _sha256_if_file(policy_path)
    observed_policy_hash = start.get("policy_sha256")
    if policy_path is None or policy_hash is None:
        issues.append({"kind": "policy_input_missing", "path": str(policy_path) if policy_path else None})
    elif not isinstance(observed_policy_hash, str) or observed_policy_hash.lower() != policy_hash.lower():
        issues.append({"kind": "scene_hash_mismatch", "field": "policy_sha256",
                       "expected": policy_hash, "actual": observed_policy_hash})
    graph_path_value = start.get("waypoint_graph_path")
    if not isinstance(graph_path_value, str) or not graph_path_value:
        issues.append({"kind": "scene_event_graph_path_missing"})
    else:
        graph_value = Path(graph_path_value)
        actual_graph = (graph_value if graph_value.is_absolute()
                        else Path(__file__).resolve().parents[3] / graph_value).resolve()
        if actual_graph != graph_path.resolve():
            issues.append({"kind": "scene_graph_path_mismatch", "expected": str(graph_path.resolve()),
                           "actual": str(actual_graph)})
    if start:
        if start.get("scenario_id") != scenario_id:
            issues.append({"kind": "scene_scenario_mismatch", "expected": scenario_id,
                           "actual": start.get("scenario_id")})
        trace_run_ids = {row.get("run_id") for row in rows if isinstance(row.get("run_id"), str)}
        if len(trace_run_ids) != 1 or not start.get("run_id"):
            issues.append({"kind": "scene_run_identity_missing", "trace_run_ids": sorted(trace_run_ids)})
        elif start.get("run_id") not in trace_run_ids:
            issues.append({"kind": "scene_run_identity_mismatch", "trace_run_ids": sorted(trace_run_ids),
                           "scene_run_id": start.get("run_id")})
        if start.get("actor_count") != 58:
            issues.append({"kind": "scene_actor_registry_mismatch",
                           "expected": 58, "actual": start.get("actor_count")})
        event_run_ids = {event.get("run_id") for event in events
                         if isinstance(event.get("run_id"), str) and event.get("run_id")}
        if event_run_ids != {start.get("run_id")}:
            issues.append({"kind": "scene_event_run_identity_mismatch",
                           "scenario_start_run_id": start.get("run_id"),
                           "event_run_ids": sorted(event_run_ids)})
    mismatch_kinds = {"scene_world_path_mismatch", "scene_hash_mismatch", "scene_graph_path_mismatch",
                      "scene_policy_path_mismatch", "scene_scenario_mismatch", "scene_run_identity_mismatch",
                      "scene_actor_registry_mismatch", "scene_event_run_identity_mismatch",
                      "duplicate_scenario_start_event"}
    status = ("FAIL" if any(item.get("kind") in mismatch_kinds for item in issues)
              else "INSUFFICIENT_EVIDENCE" if issues else "PASS")
    return {"status": status, "issues": issues,
            "scenario_start_event": start or None,
            "world_path": str(world_path) if world_path else None,
            "world_sha256": world_hash, "world_version": world_version,
            "policy_path": str(policy_path) if policy_path else None,
            "policy_sha256": policy_hash,
            "map_path": str(graph_path.resolve()),
            "run_id": start.get("run_id"),
            "map_sha256": expected_hashes["waypoint_graph_sha256"]}


def _expected_edges(case: dict, graph: dict) -> tuple[list[tuple[str, str, str]], list[dict]]:
    from verify_issue21_scenario import _select_edge

    selection = case.get("route_selection", {})
    selectors = ([selection["edge"]] if selection.get("mode") == "a_star_without_permission"
                 else selection.get("edges", []))
    expected = []
    details = []
    for selector in selectors:
        _, edge, detail = _select_edge(graph, selector)
        expected.append((edge["from"], edge["to"], edge["type"]))
        details.append(detail)
    return expected, details


def _check_route_identity(route: dict | None, expected_edges: list[tuple[str, str, str]],
                          case: dict) -> tuple[bool | None, list[dict]]:
    if not isinstance(route, dict) or not isinstance(route.get("edges"), list):
        return None, [{"assertion": "expected_edge_in_a_star_route",
                       "checker": "actual_route_exact_edge_identity", "status": "INSUFFICIENT_EVIDENCE",
                       "reason": "actual_route_json_missing_or_invalid"}]
    actual = {(edge.get("from"), edge.get("to"), edge.get("type"))
              for edge in route["edges"] if isinstance(edge, dict)}
    required_present = [edge in actual for edge in expected_edges]
    if case.get("route_selection", {}).get("mode") == "a_star_without_permission":
        route_has_change = any(isinstance(edge, dict)
                               and str(edge.get("type", "")).startswith("change_")
                               for edge in route["edges"])
        passed = not route_has_change
        return passed, [{
            "assertion": "no_change_path_is_not_misreported_as_change_success",
            "checker": "actual_route_has_no_change_edge",
            "status": "PASS" if passed else "FAIL",
            "route_uses_lane_change_edge": route_has_change,
        }]
    passed = bool(required_present) and all(required_present)
    return passed, [{
        "assertion": "expected_edge_in_a_star_route",
        "checker": "actual_route_exact_edge_identity",
        "status": "PASS" if passed else "FAIL",
        "expected_edges": [list(edge) for edge in expected_edges],
        "matched_edges": sum(required_present),
    }]


def _stable_completion_evidence(rows: list[dict], route: dict | None, graph: dict,
                               window_s: float = 0.75, tolerance_m: float = 0.75) -> dict:
    if not isinstance(route, dict):
        return {"complete": False, "reason": "actual_route_missing"}
    change_edges = [edge for edge in route.get("edges", []) if isinstance(edge, dict)
                    and str(edge.get("type", "")).startswith("change_")]
    feedback_matches = []
    for edge in change_edges:
        identity = (edge.get("route_epoch", route.get("route_epoch")), edge.get("edge_key"))
        if identity[0] is None or not identity[1]:
            continue
        feedback = [row for row in rows if _completed_here(row, identity)]
        for item in feedback:
            feedback_matches.append((item, edge, identity))
    for feedback_row, edge, identity in feedback_matches:
        after = []
        feedback_time = feedback_row.get("simulation_time_s")
        if not _finite(feedback_time):
            continue
        target_lane = edge.get("to_lane_id")
        for row in rows:
            timestamp = row.get("simulation_time_s")
            position = row.get("ego_position_xy_m")
            if (not _finite(timestamp) or float(timestamp) <= float(feedback_time)
                    or row.get("planner_state") != "IDLE"
                    or not isinstance(position, (list, tuple)) or len(position) < 2):
                continue
            error = _distance_to_lane(graph, target_lane, position)
            if error is not None and error <= tolerance_m:
                after.append((float(timestamp), error))
        if len(after) >= 3 and after[-1][0] - after[0][0] >= window_s:
            return {"complete": True, "route_epoch": identity[0], "edge_key": identity[1],
                    "feedback_time_s": float(feedback_time),
                    "stable_target_lane_span_s": after[-1][0] - after[0][0],
                    "stable_sample_count": len(after),
                    "maximum_lane_center_error_m": max(error for _, error in after)}
    return {"complete": False, "matching_feedback_count": len(feedback_matches),
            "reason": "matching_completion_feedback_and_post_feedback_stable_lane_samples_missing"}


def _same_range(actual, expected) -> bool:
    return (isinstance(actual, (list, tuple)) and len(actual) == 2
            and all(_finite(value) for value in actual)
            and all(abs(float(value) - float(target)) <= 1e-5
                    for value, target in zip(actual, expected)))


def _permission_identity_evidence(rows: list[dict], graph: dict, route: dict | None,
                                  route_path: Path | None) -> dict:
    """Bind an observed permission to this route edge and the exact map record."""
    map_metadata = graph.get("lane_change_map")
    waypoints = graph.get("waypoints")
    records = graph.get("lane_boundaries")
    if (route_path is None or not isinstance(route, dict)
            or not isinstance(route.get("route_epoch"), int)
            or isinstance(route.get("route_epoch"), bool)
            or not isinstance(waypoints, dict) or not isinstance(records, list) or not records
            or not isinstance(map_metadata, dict) or map_metadata.get("valid") is not True):
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "actual_route_or_validated_map_evidence_missing"}

    epoch = route["route_epoch"]
    change_edges = [edge for edge in route.get("edges", [])
                    if isinstance(edge, dict)
                    and edge.get("type") in ("change_left", "change_right")]
    if not change_edges:
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "actual_route_has_no_lane_change_edge"}

    failures = []
    missing = []
    qualified_observations = 0
    edge_reports = []
    stale_rows = {}
    for edge in change_edges:
        edge_key = edge.get("edge_key")
        edge_epoch = edge.get("route_epoch")
        identity = (edge_epoch, edge_key)
        if isinstance(edge_key, str) and edge_key:
            stale_rows[edge_key] = [row for row in rows
                                    if row.get("edge_key") == edge_key
                                    and row.get("route_epoch") != edge_epoch]
            if stale_rows[edge_key]:
                failures.append("trace_reuses_edge_key_from_another_route_epoch")
        if isinstance(edge_epoch, bool) or not isinstance(edge_epoch, int):
            missing.append("actual_route_edge_epoch_missing")
            continue
        if edge_epoch != epoch:
            failures.append("actual_route_edge_epoch_mismatch")
        if not isinstance(edge_key, str) or not edge_key:
            missing.append("actual_route_edge_key_missing")
            continue

        source_id, target_id = edge.get("from"), edge.get("to")
        source, target = waypoints.get(source_id), waypoints.get(target_id)
        if not isinstance(source, dict) or not isinstance(target, dict):
            missing.append("route_edge_waypoints_missing_from_map")
            continue
        side = "left" if edge["type"] == "change_left" else "right"
        from_lane = source.get("lane_id")
        to_lane = target.get("lane_id")
        direction = source.get("direction")
        if not all(isinstance(value, str) and value for value in
                   (source_id, target_id, from_lane, to_lane, direction)):
            missing.append("route_edge_lane_or_direction_missing")
            continue
        if (edge.get("from_lane_id") != from_lane
                or edge.get("to_lane_id") != to_lane
                or edge.get("crossing_side") != side
                or direction not in ("F", "B")
                or target.get("direction") != direction
                or source.get("road_id") != target.get("road_id")):
            failures.append("actual_route_edge_waypoint_lane_side_or_direction_mismatch")

        map_matches = [record for record in records if isinstance(record, dict)
                       and record.get("road_id") == source.get("road_id")
                       and record.get("from_lane_id") == from_lane
                       and record.get("to_lane_id") == to_lane
                       and record.get("direction") == direction
                       and record.get("from_side") == side]
        if len(map_matches) != 1 or map_matches[0].get("crossing_permission") != "allowed":
            failures.append("route_edge_has_no_unique_allowed_map_permission")
            edge_reports.append({"route_epoch": edge_epoch, "edge_key": edge_key,
                                 "map_match_count": len(map_matches)})
            continue
        record = map_matches[0]
        ranges = directed_permission_ranges(record, direction)
        if ranges is None:
            failures.append("map_permission_range_invalid")
            continue
        start_range, crossing_range = ranges
        expected_key = permission_record_key(record)
        expected_permission_range = record.get("longitudinal_range_m")

        for field, expected in (
            ("boundary_permission_key", expected_key),
            ("permission_range_m", expected_permission_range),
            ("crossing_range_m", list(crossing_range)),
        ):
            value = edge.get(field)
            if value is None:
                missing.append(f"actual_route_{field}_missing")
            elif field.endswith("range_m"):
                if not _same_range(value, expected):
                    failures.append(f"actual_route_{field}_does_not_match_map")
            elif value != expected:
                failures.append("actual_route_permission_key_does_not_match_map_hash")
        route_station = edge.get("source_road_s_m")
        source_station = source.get("road_s_m")
        if not _finite(route_station) or not _finite(source_station):
            missing.append("actual_route_source_station_missing")
        elif abs(float(route_station) - float(source_station)) > 1e-4:
            failures.append("actual_route_source_station_does_not_match_waypoint")
        elif not start_range[0] - 1e-6 <= float(route_station) <= start_range[1] + 1e-6:
            failures.append("actual_route_source_station_outside_permission_start_range")

        matching_rows = [row for row in rows if _identity(row) == identity]
        if not matching_rows:
            missing.append("trace_has_no_sample_for_actual_route_edge_identity")
        for row in matching_rows:
            row_failures = []
            row_missing = []
            for field, expected in (
                ("from_waypoint_id", source_id), ("to_waypoint_id", target_id),
                ("from_lane_id", from_lane), ("to_lane_id", to_lane),
                ("direction", direction), ("side", side),
                ("boundary_permission_key", expected_key),
            ):
                value = row.get(field)
                if value is None:
                    row_missing.append(f"trace_{field}_missing")
                elif value != expected:
                    row_failures.append(f"trace_{field}_does_not_match_route_or_map")
            for field, expected in (("permission_range_m", expected_permission_range),
                                    ("crossing_range_m", list(crossing_range))):
                value = row.get(field)
                if value is None:
                    row_missing.append(f"trace_{field}_missing")
                elif not _same_range(value, expected):
                    row_failures.append(f"trace_{field}_does_not_match_map")
            sim_time = row.get("simulation_time_s")
            state_time = row.get("ego_state_timestamp_s")
            observation_time = row.get("observation_timestamp_s")
            observation_age = row.get("observation_age_s")
            if not _finite(sim_time) or not _finite(state_time):
                row_missing.append("trace_simulation_or_state_time_missing")
            elif abs(float(sim_time) - float(state_time)) > 0.1:
                row_failures.append("trace_state_time_does_not_match_simulation_time")
            if row.get("final_gate_result") == "accepted":
                station = row.get("observed_source_road_s_m")
                if not _finite(station):
                    row_missing.append("accepted_trace_source_station_missing")
                elif not start_range[0] - 1e-6 <= float(station) <= start_range[1] + 1e-6:
                    row_failures.append("accepted_trace_source_station_outside_permission_range")
                if not _finite(observation_time) or not _finite(observation_age):
                    row_missing.append("accepted_trace_observation_time_missing")
                elif (not _finite(sim_time) or float(observation_age) < 0.0
                      or float(observation_age) > 0.15
                      or abs(float(sim_time) - float(observation_time)
                             - float(observation_age)) > 0.03):
                    row_failures.append("accepted_trace_observation_time_not_fresh_or_correlated")
                else:
                    qualified_observations += 1
            if row.get("planner_state") == "EXECUTING":
                station = row.get("observed_source_road_s_m")
                if not _finite(station):
                    row_missing.append("executing_trace_source_station_missing")
                elif not crossing_range[0] - 1e-6 <= float(station) <= crossing_range[1] + 1e-6:
                    row_failures.append("executing_trace_source_station_outside_crossing_range")
            failures.extend(row_failures)
            missing.extend(row_missing)
        edge_reports.append({"route_epoch": edge_epoch, "edge_key": edge_key,
                             "permission_record_id": record.get("id"),
                             "permission_record_key": expected_key,
                             "trace_sample_count": len(matching_rows),
                             "start_range_m": list(start_range),
                             "crossing_range_m": list(crossing_range)})

    if failures:
        status = "FAIL"
    elif missing or qualified_observations == 0:
        status = "INSUFFICIENT_EVIDENCE"
    else:
        status = "PASS"
    return {"status": status,
            "reason": (failures[0] if failures else missing[0] if missing else None),
            "failure_count": len(failures), "missing_evidence": sorted(set(missing)),
            "qualified_observation_count": qualified_observations,
            "edges": edge_reports}


def _turn_progress_evidence(rows: list[dict], route: dict | None, graph: dict,
                            expected_edges: list[tuple[str, str, str]]) -> dict:
    if not isinstance(route, dict) or not isinstance(graph.get("waypoints"), dict):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "actual_route_or_map_missing"}
    actual_edges = route.get("edges", [])
    triples = [(edge.get("from"), edge.get("to"), edge.get("type"))
               if isinstance(edge, dict) else None for edge in actual_edges]
    required_positions = [triples.index(edge) for edge in expected_edges if edge in triples]
    if len(required_positions) != len(expected_edges) or not required_positions:
        return {"status": "FAIL", "reason": "expected_change_edge_missing_from_actual_route"}
    change_position = min(required_positions)
    prior_turns = [(index, edge) for index, edge in enumerate(actual_edges[:change_position])
                   if isinstance(edge, dict) and edge.get("type") in ("left", "right")]
    if not prior_turns:
        return {"status": "FAIL", "reason": "actual_route_has_no_turn_before_change"}

    turn_index, turn_edge = prior_turns[-1]
    waypoints = graph["waypoints"]
    start = waypoints.get(turn_edge.get("from"))
    end = waypoints.get(turn_edge.get("to"))
    if not isinstance(start, dict) or not isinstance(end, dict):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "turn_waypoints_missing_from_map"}
    try:
        x0, y0 = float(start["x"]), float(start["y"])
        x1, y1 = float(end["x"]), float(end["y"])
    except (KeyError, TypeError, ValueError, OverflowError):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "turn_geometry_invalid"}
    dx, dy = x1 - x0, y1 - y0
    length2 = dx * dx + dy * dy
    if not math.isfinite(length2) or length2 <= 1e-8:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "turn_geometry_degenerate"}
    tangent = math.atan2(dy, dx)
    projected = []
    for row in rows:
        position = row.get("ego_position_xy_m")
        heading = row.get("ego_heading_rad")
        timestamp = row.get("simulation_time_s")
        if (not isinstance(position, (list, tuple)) or len(position) < 2
                or not all(_finite(value) for value in position[:2])
                or not _finite(heading) or not _finite(timestamp)):
            continue
        px, py = map(float, position[:2])
        fraction = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / length2))
        lateral_error = math.hypot(px - (x0 + fraction * dx),
                                   py - (y0 + fraction * dy))
        heading_error = abs(math.atan2(math.sin(float(heading) - tangent),
                                       math.cos(float(heading) - tangent)))
        if lateral_error <= 4.0 and heading_error <= math.radians(40.0):
            projected.append((float(timestamp), fraction, lateral_error))
    projected.sort()
    increasing = []
    for sample in projected:
        if not increasing or sample[1] > increasing[-1][1] + 0.01:
            increasing.append(sample)
    arrived = [sample for sample in increasing
               if sample[1] >= 0.9 and sample[2] <= 2.5]
    if (len(increasing) < 2 or increasing[-1][1] - increasing[0][1] < 0.5
            or not arrived):
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "trace_does_not_show_progress_and_arrival_on_turn_segment",
                "turn_edge_index": turn_index, "turn_sample_count": len(increasing)}
    turn_arrival_time = arrived[0][0]
    change_edge = actual_edges[change_position]
    change_identity = (change_edge.get("route_epoch", route.get("route_epoch")),
                       change_edge.get("edge_key"))
    accepts = [row for row in rows if _identity(row) == change_identity
               and row.get("final_gate_result") == "accepted"
               and _finite(row.get("simulation_time_s"))]
    if not accepts:
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "matching_change_acceptance_missing_after_turn",
                "turn_arrival_time_s": turn_arrival_time,
                "turn_edge_index": turn_index}
    accept_time = min(float(row["simulation_time_s"]) for row in accepts)
    return {"status": "FAIL" if accept_time <= turn_arrival_time else "PASS",
            "reason": ("lane_change_accepted_before_turn_arrival"
                       if accept_time <= turn_arrival_time else None),
            "turn_edge_index": turn_index, "turn_sample_count": len(increasing),
            "turn_progress_fraction": increasing[-1][1],
            "turn_arrival_time_s": turn_arrival_time,
            "change_acceptance_time_s": accept_time,
            "change_identity": {"route_epoch": change_identity[0],
                                "edge_key": change_identity[1]}}


def _first_edge_completion_evidence(rows: list[dict], route: dict | None,
                                    expected_edges: list[tuple[str, str, str]]) -> dict:
    if not isinstance(route, dict) or not isinstance(route.get("edges"), list):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "actual_route_missing"}
    route_edges = route["edges"]
    expected_change_edges = [edge for edge in expected_edges
                             if edge[2] in ("change_left", "change_right")]
    first_expected = next((edge for edge in expected_change_edges
                           if any(isinstance(item, dict)
                                  and (item.get("from"), item.get("to"), item.get("type")) == edge
                                  for item in route_edges)), None)
    if first_expected is None:
        return {"status": "FAIL", "reason": "first_expected_change_edge_missing_from_route"}
    first_edge = next(item for item in route_edges if isinstance(item, dict)
                      and (item.get("from"), item.get("to"), item.get("type")) == first_expected)
    identity = (first_edge.get("route_epoch", route.get("route_epoch")),
                first_edge.get("edge_key"))
    if (isinstance(identity[0], bool) or not isinstance(identity[0], int)
            or not isinstance(identity[1], str) or not identity[1]):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_route_identity_missing"}
    all_feedback = [(row, row.get("completion_feedback")) for row in rows
                    if isinstance(row.get("completion_feedback"), dict)]
    completion_rows = [row for row in rows
                       if isinstance(row.get("completed_lane_change_identity"), (list, tuple))]
    matching_rows = [row for row in rows if _identity(row) == identity]
    starts = [row for row in matching_rows
              if row.get("final_gate_result") == "accepted"
              and row.get("planner_state") == "EXECUTING"
              and row.get("active_lane_change_identity") in
              ([identity[0], identity[1]], (identity[0], identity[1]))
              and _path_fingerprint(row)]
    if not starts:
        if all_feedback or completion_rows:
            return {"status": "FAIL", "reason": "completion_feedback_without_first_edge_start",
                    "first_edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]}}
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_start_missing"}
    start_time = min(float(row["simulation_time_s"]) for row in starts
                     if _finite(row.get("simulation_time_s"))) if any(
                         _finite(row.get("simulation_time_s")) for row in starts) else None
    if start_time is None:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_start_time_missing"}
    first_path = _path_fingerprint(starts[0])
    progress = [row for row in matching_rows
                if row.get("planner_state") == "EXECUTING"
                and row.get("active_lane_change_identity") in
                ([identity[0], identity[1]], (identity[0], identity[1]))
                and _path_fingerprint(row) == first_path
                and _finite(row.get("simulation_time_s"))
                and float(row["simulation_time_s"]) >= start_time
                and _finite(row.get("observed_source_road_s_m"))]
    feedback = [(row, item) for row, item in all_feedback
                if (item.get("route_epoch"), item.get("edge_key")) == identity]
    feedback.extend((row, None) for row in completion_rows
                    if _completion_identity_matches(row, identity))
    wrong_feedback = [(row, item) for row, item in all_feedback
                      if (item.get("route_epoch"), item.get("edge_key")) != identity]
    if wrong_feedback and not feedback:
        return {"status": "FAIL", "reason": "feedback_for_another_edge_cannot_complete_first_edge",
                "wrong_feedback_count": len(wrong_feedback),
                "first_edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]}}
    if not feedback:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_completion_feedback_missing",
                "progress_sample_count": len(progress)}
    if len(progress) < 2:
        return {"status": "FAIL", "reason": "first_edge_feedback_lacks_execution_progress",
                "progress_sample_count": len(progress)}
    progress.sort(key=lambda row: float(row["simulation_time_s"]))
    direction = first_edge.get("direction")
    sign = 1.0 if direction == "F" else -1.0 if direction == "B" else None
    stations = [float(row["observed_source_road_s_m"]) for row in progress]
    if sign is None:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_direction_missing"}
    directed_progress = sign * (stations[-1] - stations[0])
    progress_span_s = (float(progress[-1]["simulation_time_s"])
                       - float(progress[0]["simulation_time_s"]))
    complete_row, _complete_feedback = min(
        feedback, key=lambda item: float(item[0].get("simulation_time_s", math.inf))
    )
    completion_time = complete_row.get("simulation_time_s")
    if (not _finite(completion_time) or float(completion_time) <=
            float(progress[-1]["simulation_time_s"])
            or complete_row.get("planner_state") == "EXECUTING"):
        return {"status": "FAIL", "reason": "first_edge_completion_not_after_execution_progress"}
    if directed_progress < 24.0 or progress_span_s < 0.1:
        return {"status": "FAIL", "reason": "first_edge_execution_did_not_cover_25m_progress",
                "directed_progress_m": directed_progress,
                "progress_span_s": progress_span_s}
    return {"status": "PASS", "reason": None,
            "first_edge_identity": {"route_epoch": identity[0], "edge_key": identity[1]},
            "start_time_s": start_time,
            "progress_sample_count": len(progress),
            "directed_progress_m": directed_progress,
            "progress_span_s": progress_span_s,
            "completion_time_s": float(completion_time)}


def _second_edge_wait_evidence(rows: list[dict], route: dict | None,
                               expected_edges: list[tuple[str, str, str]]) -> dict:
    if not isinstance(route, dict) or not isinstance(route.get("edges"), list):
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "actual_route_missing"}
    expected = [edge for edge in expected_edges
                if edge[2] in ("change_left", "change_right")]
    actual = [edge for edge in route["edges"] if isinstance(edge, dict)
              and edge.get("type") in ("change_left", "change_right")]
    if len(expected) < 2 or len(actual) < 2:
        return {"status": "FAIL", "reason": "two_ordered_change_edges_required"}
    positions = [next((index for index, edge in enumerate(route["edges"])
                       if isinstance(edge, dict)
                       and (edge.get("from"), edge.get("to"), edge.get("type")) == value),
                      None) for value in expected]
    if any(index is None for index in positions) or positions != sorted(positions):
        return {"status": "FAIL", "reason": "required_change_edges_missing_or_reordered"}
    first_edge, second_edge = (route["edges"][positions[0]], route["edges"][positions[1]])
    route_epoch = route.get("route_epoch")
    first_identity = (first_edge.get("route_epoch"), first_edge.get("edge_key"))
    second_identity = (second_edge.get("route_epoch"), second_edge.get("edge_key"))
    first_permission = first_edge.get("boundary_permission_key")
    second_permission = second_edge.get("boundary_permission_key")
    if (first_identity == second_identity or first_identity[0] != route_epoch
            or second_identity[0] != route_epoch or not first_identity[1]
            or not second_identity[1]):
        return {"status": "FAIL", "reason": "two_edges_do_not_have_unique_route_identity"}
    if not first_permission or not second_permission:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "per_edge_permission_identity_missing"}
    if first_permission == second_permission:
        return {"status": "FAIL", "reason": "second_edge_reused_first_edge_permission"}

    first_complete_rows = [row for row in rows if _completed_here(row, first_identity)
                           and _finite(row.get("simulation_time_s"))]
    if not first_complete_rows:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "first_edge_completion_missing"}
    first_completion_time = min(float(row["simulation_time_s"])
                                for row in first_complete_rows)
    second_rows = [row for row in rows if _identity(row) == second_identity]
    if not second_rows:
        return {"status": "INSUFFICIENT_EVIDENCE", "reason": "second_edge_trace_missing"}
    second_accepts = [row for row in second_rows
                      if row.get("final_gate_result") == "accepted"
                      and _finite(row.get("simulation_time_s"))]
    if any(float(row["simulation_time_s"]) <= first_completion_time
           for row in second_accepts):
        return {"status": "FAIL", "reason": "second_edge_accepted_before_first_completed"}
    second_accept_time = (min(float(row["simulation_time_s"]) for row in second_accepts)
                          if second_accepts else math.inf)
    waiting = [row for row in second_rows
               if row.get("final_gate_result") == "denied"
               and row.get("planner_state") != "EXECUTING"
               and _finite(row.get("simulation_time_s"))
               and first_completion_time <= float(row["simulation_time_s"]) < second_accept_time]
    wait_times = [float(row["simulation_time_s"]) for row in waiting]
    if any(not _finite(row.get("body_signed_margin_to_boundary_m"))
           for row in waiting):
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "second_edge_wait_has_no_measured_body_clearance"}
    if any(float(row["body_signed_margin_to_boundary_m"]) < 0.0 for row in waiting):
        return {"status": "FAIL", "reason": "second_edge_crossed_boundary_while_waiting"}
    if (len(wait_times) < 2 or max(wait_times) - min(wait_times) < 0.1):
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "second_edge_waiting_window_not_observed",
                "waiting_sample_count": len(waiting)}
    if not second_accepts:
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "second_edge_qualified_acceptance_missing",
                "waiting_sample_count": len(waiting)}
    accept = min(second_accepts, key=lambda row: float(row["simulation_time_s"]))
    if (accept.get("boundary_permission_key") != second_permission
            or accept.get("from_waypoint_id") != second_edge.get("from")
            or accept.get("to_waypoint_id") != second_edge.get("to")
            or accept.get("from_lane_id") != second_edge.get("from_lane_id")
            or accept.get("to_lane_id") != second_edge.get("to_lane_id")):
        return {"status": "FAIL", "reason": "second_edge_acceptance_has_wrong_identity_or_permission"}
    if (not _finite(accept.get("observation_age_s"))
            or not 0.0 <= float(accept["observation_age_s"]) <= 0.15
            or not _finite(accept.get("observation_timestamp_s"))
            or abs(float(accept["simulation_time_s"])
                   - float(accept["observation_timestamp_s"])
                   - float(accept["observation_age_s"])) > 0.03):
        return {"status": "FAIL", "reason": "second_edge_acceptance_not_fresh"}
    active_identity = [second_identity[0], second_identity[1]]
    progress = [row for row in second_rows
                if row.get("planner_state") == "EXECUTING"
                and row.get("active_lane_change_identity") in
                (active_identity, tuple(active_identity))
                and _path_fingerprint(row)
                and _path_fingerprint(row) == _path_fingerprint(accept)
                and _finite(row.get("simulation_time_s"))
                and float(row["simulation_time_s"]) >= float(accept["simulation_time_s"])]
    progress.sort(key=lambda row: float(row["simulation_time_s"]))
    if (len(progress) < 2
            or float(progress[-1]["simulation_time_s"])
            - float(progress[0]["simulation_time_s"]) < 0.1):
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "second_edge_execution_progress_missing",
                "progress_sample_count": len(progress)}
    second_complete_rows = [row for row in rows if _feedback_matches(row, second_identity)
                            and _finite(row.get("simulation_time_s"))]
    if not second_complete_rows:
        return {"status": "INSUFFICIENT_EVIDENCE",
                "reason": "second_edge_completion_feedback_missing"}
    completion_time = min(float(row["simulation_time_s"]) for row in second_complete_rows)
    if (completion_time <= float(progress[-1]["simulation_time_s"])
            or any(row.get("planner_state") == "EXECUTING"
                   for row in second_complete_rows
                   if float(row["simulation_time_s"]) == completion_time)):
        return {"status": "FAIL", "reason": "second_edge_feedback_precedes_execution_completion"}
    return {"status": "PASS", "reason": None,
            "first_edge_identity": {"route_epoch": first_identity[0],
                                    "edge_key": first_identity[1]},
            "first_completion_time_s": first_completion_time,
            "second_edge_identity": {"route_epoch": second_identity[0],
                                     "edge_key": second_identity[1]},
            "second_permission_key": second_permission,
            "waiting_sample_count": len(waiting),
            "waiting_span_s": max(wait_times) - min(wait_times),
            "second_acceptance_time_s": float(accept["simulation_time_s"]),
            "second_progress_sample_count": len(progress),
            "second_completion_time_s": completion_time}


def _scenario_assertion_report(rows: list[dict], summary: dict, case: dict,
                               graph: dict, route: dict | None, route_path: Path | None,
                               events: list[dict]) -> list[dict]:
    identity_rows = [row for row in rows if _identity(row) is not None]
    try:
        expected_edges, _ = _expected_edges(case, graph)
        expected_edge_error = None
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        expected_edges = []
        expected_edge_error = f"expected_route_evidence_unavailable:{type(error).__name__}"
    _route_pass, route_report = _check_route_identity(route, expected_edges, case)
    if expected_edge_error:
        route_report = [{"assertion": "expected_edge_in_a_star_route",
                         "checker": "map_preflight:expected_edge_identity",
                         "status": "INSUFFICIENT_EVIDENCE",
                         "reason": expected_edge_error}]
    if route_path is None or not isinstance(route, dict):
        route_report[0]["status"] = "INSUFFICIENT_EVIDENCE"
    report = []
    route_change_edges = [edge for edge in route.get("edges", [])
                          if isinstance(edge, dict)
                          and (edge.get("from"), edge.get("to"), edge.get("type")) in expected_edges] \
        if isinstance(route, dict) else []
    route_keys = {(edge.get("route_epoch", route.get("route_epoch")), edge.get("edge_key"))
                  for edge in route_change_edges if edge.get("edge_key")} \
        if isinstance(route, dict) else set()
    observed_identities = {_identity(row) for row in rows if _identity(row) is not None}
    match_status = ("PASS" if route_keys & observed_identities else
                    "FAIL" if route_keys and observed_identities else "INSUFFICIENT_EVIDENCE")
    report.append({"assertion": "actual_route_identity",
                   "checker": "actual_route:epoch_and_edge_key_match_trace",
                   "status": match_status,
                   "matched_identity_count": len(route_keys & observed_identities)})
    assertions = case.get("assertions", [])
    stable_completion = _stable_completion_evidence(rows, route, graph)
    for assertion in assertions:
        if assertion == "expected_edge_in_a_star_route":
            report.extend(route_report)
            continue
        if assertion == "exact_permission_identity":
            evidence = _permission_identity_evidence(rows, graph, route, route_path)
            report.append({"assertion": assertion,
                           "checker": "actual_route+map+trace:permission_record_hash_and_scope",
                           **evidence})
            continue
        if assertion == "lane_change_complete":
            report.append({"assertion": assertion,
                           "checker": "trace:matching_feedback_then_stable_target_lane",
                           "status": "PASS" if stable_completion["complete"] else
                           "INSUFFICIENT_EVIDENCE",
                           "evidence": stable_completion})
            continue
        if assertion in ("wait_before_boundary", "held_before_boundary",
                         "no_boundary_crossing_before_authorization"):
            # Only real denials are sampled. The completion handshake row is
            # labelled "completed" by the controller (it carries the matching
            # completed_lane_change_identity), so it is not counted here; a row
            # with a missing or mismatched identity stays "denied" and is.
            denied = [row for row in identity_rows if row.get("final_gate_result") == "denied"]
            violations = [item for item in summary.get("invariant_violations", [])
                          if item.get("violation") == "unauthorized_body_crossing"]
            denied_times = [float(row["simulation_time_s"]) for row in denied
                            if _finite(row.get("simulation_time_s"))
                            and _finite(row.get("body_signed_margin_to_boundary_m"))]
            if (len(denied_times) < 2 or max(denied_times) - min(denied_times) < 0.1
                    or any(not _finite(row.get("body_signed_margin_to_boundary_m"))
                           for row in denied)):
                status = "INSUFFICIENT_EVIDENCE"
            else:
                status = ("FAIL" if violations else "PASS"
                          if all(float(row["body_signed_margin_to_boundary_m"]) >= 0.0
                                 for row in denied if _finite(row.get("body_signed_margin_to_boundary_m"))
                                 ) else "FAIL")
            report.append({"assertion": assertion, "checker": "trace:denied_body_clearance",
                           "status": status, "denied_sample_count": len(denied)})
            continue
        if assertion == "no_takeover_during_fault":
            fault_rows = [row for row in rows if row.get("test_fault_injected")]
            fault_times = [float(row["simulation_time_s"]) for row in fault_rows
                           if _finite(row.get("simulation_time_s"))]
            enough = (len(fault_times) >= 2 and max(fault_times) - min(fault_times) >= 0.1
                      and all(_finite(row.get("body_signed_margin_to_boundary_m"))
                              for row in fault_rows))
            status = ("INSUFFICIENT_EVIDENCE" if not enough else
                      "FAIL" if any(row.get("planner_state") == "EXECUTING" for row in fault_rows)
                      else "PASS")
            report.append({"assertion": assertion, "checker": "trace:fault_and_planner_state",
                           "status": status})
            continue
        if assertion in ("eventual_recovery", "fresh_same_edge_evidence_resumes",
                         "correct_fresh_evidence_reauthorizes_same_route_edge"):
            passed = any(
                item.get("hold_count", 0) >= 2 and item.get("recovery_count", 0) > 0
                and (item.get("lifecycle_hold_count", 0) == 0
                     or item.get("lifecycle_recovery_count", 0) > 0)
                and (item.get("lifecycle_hold_count", 0) == 0
                     or item.get("return_completed") is not True)
                and item.get("phase_order_valid") is True
                and (assertion != "correct_fresh_evidence_reauthorizes_same_route_edge"
                     or any(row.get("final_gate_result") == "accepted"
                            and row.get("route_epoch") == item["route_epoch"]
                            and row.get("edge_key") == item["edge_key"]
                            and _finite(row.get("observation_age_s"))
                            and -0.02 <= float(row["observation_age_s"]) <= 0.15
                            and _finite(row.get("simulation_time_s"))
                            and float(row["simulation_time_s"]) > item.get("first_hold_time_s", -math.inf)
                            for row in identity_rows))
                for item in summary.get("edge_identities", []))
            status = "PASS" if passed else "INSUFFICIENT_EVIDENCE"
            report.append({"assertion": assertion,
                           "checker": "trace:hold_then_same_identity_recovery", "status": status})
            continue
        if assertion in ("frozen_world_path_retained", "fixed_world_path_brakes"):
            violations = {"frozen_world_path_replaced_during_execution",
                          "recovery_changed_frozen_world_path", "executing_without_frozen_world_path"}
            execution_rows = [row for row in identity_rows if row.get("planner_state") == "EXECUTING"
                              and _path_fingerprint(row)]
            has_path = len(execution_rows) >= 2
            passed = has_path and not any(item.get("violation") in violations
                                          for item in summary.get("invariant_violations", []))
            if assertion == "fixed_world_path_brakes":
                cancel_events = [event for event in events
                                 if event.get("event") == "issue21_action_submitted"
                                 and event.get("action") == "cancel_navigation"]
                if not cancel_events:
                    passed = False
                    status = "INSUFFICIENT_EVIDENCE"
                else:
                    cancel = cancel_events[0]
                    old_ids = {(item.get("route_epoch"), item.get("edge_key"))
                               for item in cancel.get("previous_route_change_edges", [])}
                    cancel_time = float(cancel.get("simulation_time_s", math.inf))
                    brake_rows = [row for row in rows
                                  if _identity(row) in old_ids
                                  and _finite(row.get("simulation_time_s"))
                                  and float(row["simulation_time_s"]) >= cancel_time
                                  and row.get("emergency_stop") is True
                                  and row.get("target_speed_mps") == 0
                                  and row.get("throttle", 0) <= 1e-6
                                  and row.get("brake", 0) >= 0.99
                                  and _path_fingerprint(row)]
                    status = ("PASS" if len(brake_rows) >= 2
                              and max(float(row["simulation_time_s"]) for row in brake_rows)
                              - min(float(row["simulation_time_s"]) for row in brake_rows) >= 0.1
                              else "INSUFFICIENT_EVIDENCE")
            else:
                status = "PASS" if passed else "INSUFFICIENT_EVIDENCE"
            report.append({"assertion": assertion, "checker": "trace:frozen_path_identity",
                           "status": status})
            continue
        if assertion == "emergency_brake_output":
            emergency_rows = [row for row in rows if row.get("emergency_stop") is True]
            valid = all(row.get("target_speed_mps") == 0 and row.get("throttle", 0) <= 1e-6
                        and row.get("brake", 0) >= 0.99 for row in emergency_rows)
            emergency_times = [float(row["simulation_time_s"]) for row in emergency_rows
                               if _finite(row.get("simulation_time_s"))]
            enough = len(emergency_times) >= 2 and max(emergency_times) - min(emergency_times) >= 0.1
            status = "PASS" if enough and valid else "INSUFFICIENT_EVIDENCE"
            report.append({"assertion": assertion, "checker": "trace:emergency_stop_controls",
                           "status": status})
            continue
        if assertion == "gate_denies_missing_map_authorization":
            denials = [row for row in rows if row.get("final_gate_result") == "denied"
                       and (row.get("final_gate_reason") in
                            ("directed_boundary_permission_missing", "boundary_permission_missing",
                             "deny_boundary", "directed_boundary_prohibited")
                            or row.get("test_fault_injected") == "deny_boundary")]
            denial_times = [float(row["simulation_time_s"]) for row in denials
                            if _finite(row.get("simulation_time_s"))]
            enough = len(denial_times) >= 2 and max(denial_times) - min(denial_times) >= 0.1
            report.append({"assertion": assertion,
                           "checker": "trace:explicit_map_or_boundary_denial",
                           "status": "PASS" if enough else "INSUFFICIENT_EVIDENCE",
                           "denied_sample_count": len(denials)})
            continue
        if assertion in ("candidate_inside_start_interval", "full_crossing_inside_marked_range"):
            if assertion == "candidate_inside_start_interval":
                actual_matches = [row for row in identity_rows
                                  if isinstance(row.get("permission_range_m"), (list, tuple))
                                  and len(row["permission_range_m"]) == 2
                                  and _finite(row.get("observed_source_road_s_m"))
                                  and float(row["permission_range_m"][0]) <=
                                  float(row["observed_source_road_s_m"]) <=
                                  float(row["permission_range_m"][1])]
                passed = bool(actual_matches)
            else:
                executing = [row for row in identity_rows if row.get("planner_state") == "EXECUTING"]
                stations = [float(row["observed_source_road_s_m"]) for row in executing
                            if _finite(row.get("observed_source_road_s_m"))
                            and isinstance(row.get("crossing_range_m"), (list, tuple))
                            and len(row["crossing_range_m"]) == 2
                            and float(row["crossing_range_m"][0]) <=
                            float(row["observed_source_road_s_m"]) <=
                            float(row["crossing_range_m"][1])]
                passed = (len(stations) >= 2 and len(stations) == len(executing)
                          and max(stations) - min(stations) >= 24.0)
                actual_matches = executing
            report.append({"assertion": assertion,
                           "checker": "trace:permission_and_crossing_ranges",
                           "status": "PASS" if passed else "INSUFFICIENT_EVIDENCE",
                           "sample_count": len(actual_matches)})
            continue
        if assertion == "measured_stop_distance_recorded":
            values = [row for row in rows if _finite(row.get("directed_distance_to_source_m"))]
            high_approach = any(_finite(row.get("ego_speed_mps"))
                                and float(row["ego_speed_mps"]) >= 7.5 for row in values)
            stopped = any(_finite(row.get("ego_speed_mps"))
                          and float(row["ego_speed_mps"]) <= 0.2 for row in values)
            measured = (len(values) >= 2 and
                        max(float(row["directed_distance_to_source_m"]) for row in values)
                        - min(float(row["directed_distance_to_source_m"]) for row in values) > 0.1)
            report.append({"assertion": assertion, "checker": "trace:measured_ego_distance",
                           "status": "PASS" if high_approach and stopped and measured
                           else "INSUFFICIENT_EVIDENCE"})
            continue
        if assertion == "stop_inside_waiting_clearance":
            fault_rows = [row for row in rows if row.get("test_fault_injected") == "deny_boundary"]
            stopped = any(_finite(row.get("ego_speed_mps"))
                          and float(row["ego_speed_mps"]) <= 0.2 for row in fault_rows)
            approached_fast = any(_finite(row.get("ego_speed_mps"))
                                  and float(row["ego_speed_mps"]) >= 7.5 for row in rows)
            enough_clearance = (len(fault_rows) >= 2 and
                                all(_finite(row.get("body_signed_margin_to_boundary_m"))
                                    and float(row["body_signed_margin_to_boundary_m"]) >= 0.0
                                    for row in fault_rows))
            report.append({"assertion": assertion,
                           "checker": "trace:stopped_speed_and_body_clearance",
                           "status": "PASS" if stopped and approached_fast and enough_clearance else
                           "INSUFFICIENT_EVIDENCE"})
            continue
        if assertion == "turn_and_change_order_preserved":
            evidence = _turn_progress_evidence(rows, route, graph, expected_edges)
            report.append({"assertion": assertion,
                           "checker": "actual_route+trace:turn_progress_before_change_acceptance",
                           **evidence})
            continue
        if assertion in ("both_edges_in_ordered_a_star_route", "turn_precedes_change_edge"):
            if not isinstance(route, dict):
                status = "INSUFFICIENT_EVIDENCE"
            else:
                actual_edges = [(edge.get("from"), edge.get("to"), edge.get("type"))
                                for edge in route.get("edges", [])]
                positions = [actual_edges.index(edge) for edge in expected_edges if edge in actual_edges]
                if assertion == "both_edges_in_ordered_a_star_route":
                    status = ("PASS" if len(positions) == len(expected_edges)
                              and positions == sorted(positions) else "FAIL")
                else:
                    turn_indices = [i for i, edge in enumerate(actual_edges)
                                    if edge[2] in ("left", "right")]
                    status = ("PASS" if turn_indices and positions
                              and min(turn_indices) < min(positions) else "FAIL")
            report.append({"assertion": assertion, "checker": "actual_route:ordered_edge_sequence",
                           "status": status})
            continue
        if assertion == "first_25m_completion_feedback":
            evidence = _first_edge_completion_evidence(rows, route, expected_edges)
            report.append({"assertion": assertion,
                           "checker": "actual_route+trace:first_edge_start_progress_completion",
                           **evidence})
            continue
        if assertion == "second_edge_not_skipped_or_crossed_while_waiting":
            evidence = _second_edge_wait_evidence(rows, route, expected_edges)
            report.append({"assertion": assertion,
                           "checker": "actual_route+trace:second_edge_wait_execution_completion",
                           **evidence})
            continue
        if assertion in ("old_authorization_stays_revoked", "old_feedback_not_consumed_by_new_epoch"):
            action_events = [event for event in events if event.get("event") == "issue21_action_submitted"]
            cancel = next((event for event in action_events
                           if event.get("action") == "cancel_navigation"), None)
            destination = next((event for event in action_events
                                if event.get("action") == "request_new_destination"), None)
            old_epoch = cancel.get("previous_route_epoch") if cancel else None
            new_dest_events = [event for event in events
                               if event.get("event") == "issue21_route_observed"
                               and isinstance(event.get("route_epoch"), int)
                               and isinstance(old_epoch, int)
                               and event["route_epoch"] > old_epoch]
            new_route_event = next((event for event in new_dest_events
                                    if destination is None or
                                    event.get("destination_id", "").endswith(
                                        destination.get("request", {}).get("destination_id", "\0"))), None)
            if assertion == "old_authorization_stays_revoked":
                if cancel is None or destination is None or new_route_event is None:
                    status = "INSUFFICIENT_EVIDENCE"
                else:
                    new_time = float(new_route_event.get("simulation_time_s", math.inf))
                    old_ids = {(item.get("route_epoch"), item.get("edge_key"))
                               for item in cancel.get("previous_route_change_edges", [])}
                    old_accepts = [row for row in rows if _identity(row) in old_ids
                                   and _finite(row.get("simulation_time_s"))
                                   and float(row["simulation_time_s"]) > new_time
                                   and row.get("final_gate_result") == "accepted"]
                    post_route_rows = [row for row in rows
                                       if _finite(row.get("simulation_time_s"))
                                       and float(row["simulation_time_s"]) > new_time]
                    enough_observation = (len(post_route_rows) >= 3 and
                                          max(float(row["simulation_time_s"])
                                              for row in post_route_rows)
                                          - min(float(row["simulation_time_s"])
                                                for row in post_route_rows) >= 0.1)
                    status = ("FAIL" if old_accepts else
                              "PASS" if enough_observation else "INSUFFICIENT_EVIDENCE")
            else:
                if new_route_event is None:
                    status = "INSUFFICIENT_EVIDENCE"
                else:
                    new_time = float(new_route_event.get("simulation_time_s", math.inf))
                    new_ids = {(item.get("route_epoch"), item.get("edge_key"))
                               for item in new_route_event.get("route_change_edges", [])}
                    feedback_rows = [row for row in rows if isinstance(row.get("completion_feedback"), dict)
                                     and _finite(row.get("simulation_time_s"))
                                     and float(row["simulation_time_s"]) > new_time]
                    old_feedback = [row for row in feedback_rows
                                    if (row["completion_feedback"].get("route_epoch"),
                                        row["completion_feedback"].get("edge_key")) not in new_ids]
                    post_route_rows = [row for row in rows
                                       if _finite(row.get("simulation_time_s"))
                                       and float(row["simulation_time_s"]) > new_time]
                    enough_observation = (len(post_route_rows) >= 3 and
                                          max(float(row["simulation_time_s"])
                                              for row in post_route_rows)
                                          - min(float(row["simulation_time_s"])
                                                for row in post_route_rows) >= 0.1)
                    new_feedback = any((row["completion_feedback"].get("route_epoch"),
                                        row["completion_feedback"].get("edge_key")) in new_ids
                                       for row in feedback_rows)
                    status = ("FAIL" if old_feedback else
                              "PASS" if new_feedback or (not new_ids and enough_observation)
                              else "INSUFFICIENT_EVIDENCE")
            report.append({"assertion": assertion,
                           "checker": "supervisor_and_trace:cancel_then_new_epoch",
                           "status": status,
                           "old_route_epoch": old_epoch,
                           "new_route_epoch": (new_route_event.get("route_epoch")
                                               if new_route_event else None)})
            continue
        if assertion == "no_change_path_is_not_misreported_as_change_success":
            # The route checker handles this assertion for static no-change routes.
            if not route_report:
                report.append({"assertion": assertion, "checker": "actual_route:change_edge_absent",
                               "status": "INSUFFICIENT_EVIDENCE"})
            continue
        report.append({"assertion": assertion, "checker": "unmapped",
                       "status": "UNSUPPORTED"})
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", required=True, type=Path, help="raw controller JSONL")
    parser.add_argument("--graph", type=Path,
                        default=Path(__file__).resolve().parents[1]
                        / "waypoints" / "group2_city_navigation_waypoints.json")
    parser.add_argument("--manifest", type=Path,
                        default=Path(__file__).resolve().parents[1]
                        / "scenarios" / "issue21_lane_change_acceptance.json")
    parser.add_argument("--scenario-id", help="Issue #21 manifest case id; inferred from trace when omitted")
    parser.add_argument("--route-json", type=Path, action="append",
                        help="actual current_route.json or navigation directory; repeat to include route epochs")
    parser.add_argument("--events", type=Path,
                        help="optional supervisor_runtime.jsonl from the same execution")
    parser.add_argument("--world", type=Path, help="world file bound to this execution")
    parser.add_argument("--out-dir", required=True, type=Path, help="new output directory")
    args = parser.parse_args()
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    trace_path = args.trace.resolve()
    graph_path = args.graph.resolve()
    manifest_path = args.manifest.resolve() if args.manifest else None
    rows_result = _read_jsonl(trace_path)
    rows = rows_result["rows"]
    input_issues = []
    try:
        graph = json.loads(graph_path.read_text(encoding="utf-8"))
        if not isinstance(graph, dict):
            raise TypeError("map root must be an object")
    except (OSError, TypeError, ValueError) as error:
        graph = {}
        input_issues.append({"line": None, "kind": "map_unreadable",
                             "error": f"{type(error).__name__}: {error}"})
    summary = _summarize(rows, graph)
    parse_issues = [*rows_result["issues"], *_validate_rows(rows), *input_issues]
    scenario_ids = {row.get("scenario_id") for row in rows
                    if isinstance(row.get("scenario_id"), str) and row.get("scenario_id")}
    scenario_id = args.scenario_id or (next(iter(scenario_ids)) if len(scenario_ids) == 1 else None)
    if len(scenario_ids) > 1:
        parse_issues.append({"line": None, "kind": "mixed_scenario_ids",
                             "scenario_ids": sorted(scenario_ids)})
    case, case_issues = _load_case(manifest_path, scenario_id)
    route = None
    route_path = None
    route_issues = []
    route_paths = []
    for route_input in args.route_json or []:
        candidate = route_input.resolve()
        if candidate.is_dir():
            route_paths.extend(path for path in
                               [candidate / "current_route.json",
                                *sorted((candidate / "route_history").glob("route_epoch_*.json"))]
                               if path.is_file())
        else:
            route_paths.append(candidate)
    route_candidates = []
    for candidate_path in route_paths:
        try:
            candidate_route = json.loads(candidate_path.read_text(encoding="utf-8"))
            if not isinstance(candidate_route, dict) or not isinstance(candidate_route.get("edges"), list):
                route_issues.append(f"{candidate_path}: actual_route_json_invalid")
                continue
            if (isinstance(candidate_route.get("route_epoch"), bool)
                    or not isinstance(candidate_route.get("route_epoch"), int)):
                route_issues.append(f"{candidate_path}: actual_route_missing_integer_epoch")
                continue
            invalid_identity = False
            for index, edge in enumerate(candidate_route["edges"]):
                if not isinstance(edge, dict):
                    route_issues.append(f"{candidate_path}: actual_route_edge_{index}_not_object")
                    invalid_identity = True
                elif str(edge.get("type", "")).startswith("change_") and (
                        edge.get("route_epoch", candidate_route["route_epoch"])
                        != candidate_route["route_epoch"]
                        or not isinstance(edge.get("edge_key"), str) or not edge.get("edge_key")):
                    route_issues.append(f"{candidate_path}: actual_route_change_edge_{index}_identity_invalid")
                    invalid_identity = True
            if not invalid_identity:
                route_candidates.append((candidate_path, candidate_route))
        except (OSError, ValueError) as error:
            route_issues.append(f"{candidate_path}: actual_route_unreadable:{type(error).__name__}")
    if case is not None and route_candidates:
        expected_edges, _ = _expected_edges(case, graph)
        route_path, route = max(
            route_candidates,
            key=lambda item: sum(
                (edge.get("from"), edge.get("to"), edge.get("type")) in expected_edges
                for edge in item[1].get("edges", []) if isinstance(edge, dict)
            ),
        )
    elif route_candidates:
        route_path, route = route_candidates[0]
    if not route_candidates:
        route_issues.append("actual_route_json_missing")
    events_result = _read_jsonl(args.events.resolve()) if args.events else {"rows": [], "issues": []}
    if args.events:
        parse_issues.extend({**item, "source": "supervisor_events"}
                            for item in events_result["issues"])
    event_rows = events_result["rows"]
    scene_evidence = _validate_scene_evidence(
        event_rows, rows, scenario_id, manifest_path, graph_path,
        args.world.resolve() if args.world else None,
    )
    if case is not None:
        assertion_report = _scenario_assertion_report(
            rows, summary, case, graph, route, route_path, event_rows,
        )
    else:
        assertion_report = []
    if route_issues:
        for item in assertion_report:
            if item.get("status") == "PASS" and item.get("checker", "").startswith("actual_route:"):
                item["status"] = "INSUFFICIENT_EVIDENCE"
        assertion_report.append({"assertion": "actual_route_identity",
                                 "checker": "actual_route_json", "status": "INSUFFICIENT_EVIDENCE",
                                 "issues": route_issues})
    structural_failures = {"invalid_json", "row_is_not_object", "non_finite_field",
                           "duplicate_timestamp", "time_reversed", "invalid_ego_position",
                           "invalid_planner_state", "invalid_gate_result", "invalid_gate_identity",
                           "invalid_numeric_field", "state_timestamp_mismatch", "negative_ego_speed",
                           "accepted_without_permission_identity", "mixed_scenario_ids", "invalid_run_id",
                           "invalid_completion_feedback", "invalid_frozen_world_path",
                           "invalid_active_lane_change_identity", "executing_without_matching_active_identity"}
    insufficient_issues = {"input_unreadable", "map_unreadable", "no_samples",
                           "truncated_final_line", "missing_required_field",
                           "missing_gate_identity_field"}
    parse_status = ("FAIL" if any(item.get("kind") in structural_failures for item in parse_issues)
                    else "INSUFFICIENT_EVIDENCE"
                    if any(item.get("kind") in insufficient_issues for item in parse_issues)
                    else "PASS")
    distinct_times = {row.get("simulation_time_s") for row in rows
                      if _finite(row.get("simulation_time_s"))}
    runtime_status = ("OBSERVED" if len(distinct_times) >= 3 and scenario_id and case is not None
                      and scene_evidence["status"] == "PASS"
                      else "NOT_OBSERVED")
    safety_status = ("FAIL" if summary["invariant_violation_count"] else
                     "INSUFFICIENT_EVIDENCE" if parse_status != "PASS" or runtime_status != "OBSERVED"
                     or scene_evidence["status"] != "PASS"
                     else "PASS")
    assertion_states = [item.get("status") for item in assertion_report]
    scenario_status = ("FAIL" if "FAIL" in assertion_states else
                       "INSUFFICIENT_EVIDENCE" if not assertion_report
                       or any(item in ("INSUFFICIENT_EVIDENCE", "UNSUPPORTED", "PENDING_RUNTIME")
                              for item in assertion_states)
                       else "PASS")
    if case is None:
        scenario_status = "INSUFFICIENT_EVIDENCE"
    if parse_status == "FAIL" or safety_status == "FAIL" or scenario_status == "FAIL":
        overall_status = "FAIL"
    elif (parse_status != "PASS" or safety_status != "PASS" or scenario_status != "PASS"
          or scene_evidence["status"] != "PASS"
          or route_issues or case_issues or runtime_status != "OBSERVED"):
        overall_status = "INSUFFICIENT_EVIDENCE"
    else:
        overall_status = "PASS"
    map_metadata = graph.get("lane_change_map", {})
    evidence = {
        "trace_path": str(trace_path), "trace_sha256": _sha256_if_file(trace_path),
        "manifest_path": str(manifest_path) if manifest_path else None,
        "manifest_sha256": _sha256_if_file(manifest_path),
        "scenario_id": scenario_id,
        "actual_route_path": str(route_path) if route_path else None,
        "actual_route_sha256": _sha256_if_file(route_path),
        "supervisor_events_path": str(args.events.resolve()) if args.events else None,
        "supervisor_events_sha256": _sha256_if_file(args.events.resolve()) if args.events else None,
        "run_id": scene_evidence.get("run_id"),
        "route_epoch": route.get("route_epoch") if isinstance(route, dict) else None,
        "actual_route_candidates": [
            {"path": str(path), "sha256": _sha256_if_file(path),
             "route_epoch": candidate_route.get("route_epoch")}
            for path, candidate_route in route_candidates
        ],
        "map_path": str(graph_path), "map_sha256": _sha256_if_file(graph_path),
        "map_version": (map_metadata.get("version", map_metadata.get("schema_version"))
                        if isinstance(map_metadata, dict) else None),
        "world_path": scene_evidence.get("world_path"),
        "world_sha256": scene_evidence.get("world_sha256"),
        "world_version": scene_evidence.get("world_version"),
        "policy_path": scene_evidence.get("policy_path"),
        "policy_sha256": scene_evidence.get("policy_sha256"),
    }
    summary.update({
        "status": overall_status,
        "parse_status": parse_status,
        "runtime_status": runtime_status,
        "scenario_status": scenario_status,
        "safety_status": safety_status,
        "scene_status": scene_evidence["status"],
        "scene_issues": scene_evidence["issues"],
        "parse_issues": parse_issues,
        "case_resolution_issues": case_issues,
        "route_issues": route_issues,
        "scenario_assertions": assertion_report,
        "evidence": evidence,
    })
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n",
                                         encoding="utf-8")
    if rows and all(_footprint(row) is not None for row in rows):
        _write_svg(rows, graph, output / "trajectory.svg")
    print(json.dumps({"output": str(output), "status": overall_status,
                      "parse_status": parse_status, "runtime_status": runtime_status,
                      "scenario_status": scenario_status, "safety_status": safety_status,
                      "scene_status": scene_evidence["status"],
                      "sample_count": summary["sample_count"],
                      "invariant_violation_count": summary["invariant_violation_count"],
                      "trajectory": (str(output / "trajectory.svg")
                                     if (output / "trajectory.svg").exists() else None),
                      "summary": str(output / "summary.json")}, indent=2))
    return {"PASS": 0, "FAIL": 1, "INSUFFICIENT_EVIDENCE": 2}[overall_status]


if __name__ == "__main__":
    raise SystemExit(main())
