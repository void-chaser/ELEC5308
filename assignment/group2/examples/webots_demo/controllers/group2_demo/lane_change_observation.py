"""Build qualified target-lane observations for the Webots city demo.

Map permission, lane geometry, and traffic clearance are computed separately.
Actor positions come from a Webots-only Supervisor truth stream and are never
presented as camera/LiDAR perception.
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any

from group2_autonomy.planning.lane_change import TargetLaneObservation

WEBOTS_ROOT = Path(__file__).resolve().parents[2]
TOOLS_DIR = WEBOTS_ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
from lane_change_map import (
    LANE_CHANGE_TRAJECTORY_M,
    boundary_record,
    directed_permission_ranges,
    permission_record_key,
)

if __package__:
    from .navigation_guidance import to_vehicle_frame, wrap_angle
else:
    from navigation_guidance import to_vehicle_frame, wrap_angle


MAX_TRUTH_AGE_S = 0.15
MAX_STATE_SKEW_S = 0.05
# Match the navigation bridge's early execution window. All map permission,
# source-lane localization, actor coverage, gaps and time checks remain active.
MAX_NEW_CHANGE_EDGE_DISTANCE_M = 25.0
VISUAL_CONFLICT_LIMIT_M = 1.0
LANE_CENTER_SPACING_M = 3.5
ACTOR_LANE_MARGIN_M = 0.75
MAX_LOCAL_HEADING_CHANGE_RAD = math.radians(3.0)
MAX_EGO_HEADING_ERROR_RAD = math.radians(12.0)
ACTIVE_CHANGE_END_TOLERANCE_M = 1.5


@dataclass(frozen=True)
class TruthActor:
    def_name: str
    x_m: float
    y_m: float
    yaw_rad: float
    vx_mps: float
    vy_mps: float


@dataclass(frozen=True)
class ActorSnapshot:
    source: str | None
    timestamp_s: float | None
    sequence: int | None
    actors: tuple[TruthActor, ...]
    actor_ids: tuple[str, ...]
    expected_actor_ids: tuple[str, ...]
    coverage_valid: bool
    reason: str | None = None
    session_id: str | None = None
    missing_actor_ids: tuple[str, ...] = ()
    unregistered_actor_ids: tuple[str, ...] = ()
    scene_actor_ids: tuple[str, ...] = ()


@dataclass(frozen=True)
class ObservationBuildResult:
    observation: TargetLaneObservation
    denial_reason: str | None
    diagnostics: dict[str, Any] = field(default_factory=dict)


def _invalid_snapshot(reason: str, now_s: float, expected: tuple[str, ...] = (),
                      *, source: str | None = None, sequence: int | None = None,
                      timestamp_s: float | None = None,
                      session_id: str | None = None,
                      missing_actor_ids: tuple[str, ...] = (),
                      unregistered_actor_ids: tuple[str, ...] = (),
                      scene_actor_ids: tuple[str, ...] = ()) -> ActorSnapshot:
    return ActorSnapshot(
        source, timestamp_s, sequence, (), (), expected,
        False, reason, session_id, missing_actor_ids, unregistered_actor_ids,
        scene_actor_ids,
    )


def _finite_number(value: Any) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (OverflowError, TypeError, ValueError):
        return False


def _unique_json_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON object key")
        result[key] = value
    return result


def parse_truth_snapshot(raw: Any, *, expected_actor_ids: tuple[str, ...], now_s: float,
                         max_age_s: float = MAX_TRUTH_AGE_S) -> ActorSnapshot:
    """Validate one serialized supervisor packet without refreshing its time."""
    try:
        expected = (tuple(expected_actor_ids)
                    if isinstance(expected_actor_ids, (tuple, list)) else ())
    except (TypeError, ValueError):
        expected = ()
    if (not expected or any(not isinstance(item, str) or not item for item in expected)
            or len(set(expected)) != len(expected)):
        return _invalid_snapshot("truth_expected_registry_invalid", now_s)
    expected = tuple(sorted(expected))
    if (not _finite_number(now_s) or not _finite_number(max_age_s) or max_age_s < 0):
        return _invalid_snapshot("truth_time_parameters_invalid", 0.0, expected)
    if isinstance(raw, bytes):
        try:
            raw = raw.decode("utf-8")
        except UnicodeDecodeError:
            return _invalid_snapshot("truth_packet_not_utf8", now_s, expected)
    if isinstance(raw, str):
        try:
            raw = json.loads(raw, object_pairs_hook=_unique_json_object)
        except (ValueError, TypeError, RecursionError):
            return _invalid_snapshot("truth_packet_not_json", now_s, expected)
    if not isinstance(raw, dict) or raw.get("schema_version") != 2:
        metadata = raw if isinstance(raw, dict) else {}
        sequence = metadata.get("sequence")
        if not isinstance(sequence, int) or isinstance(sequence, bool) or sequence < 0:
            sequence = None
        timestamp = metadata.get("timestamp_s")
        if not _finite_number(timestamp):
            timestamp = None
        source = metadata.get("source")
        if not isinstance(source, str):
            source = None
        session_id = metadata.get("session_id")
        if not isinstance(session_id, str):
            session_id = None
        return _invalid_snapshot("truth_schema_invalid", now_s, expected,
                                 source=source, sequence=sequence,
                                 timestamp_s=float(timestamp) if timestamp is not None else None,
                                 session_id=session_id)
    timestamp = raw.get("timestamp_s")
    sequence = raw.get("sequence")
    session_id = raw.get("session_id")
    if (not _finite_number(timestamp) or not isinstance(sequence, int)
            or isinstance(sequence, bool) or sequence < 0
            or not isinstance(session_id, str) or not session_id.strip()):
        return _invalid_snapshot("truth_timestamp_invalid", now_s, expected)
    age = float(now_s) - float(timestamp)
    packet_source = raw.get("source") if isinstance(raw.get("source"), str) else None
    if age < -0.02 or age > max_age_s:
        return _invalid_snapshot("truth_snapshot_stale_or_future", now_s, expected,
                                 source=packet_source, sequence=sequence,
                                 timestamp_s=float(timestamp), session_id=session_id)
    if raw.get("source") != "webots_supervisor_world_truth":
        return _invalid_snapshot("truth_source_untrusted", now_s, expected,
                                 source=packet_source, sequence=sequence,
                                 timestamp_s=float(timestamp), session_id=session_id)
    listed = raw.get("actor_ids")
    expected_in_packet = raw.get("expected_actor_ids")
    scene = raw.get("scene_actor_ids")
    missing = raw.get("missing_actor_ids")
    unregistered = raw.get("unregistered_actor_ids")
    inventory_error = raw.get("inventory_error")
    actors_raw = raw.get("actors")
    lists = (listed, expected_in_packet, scene, missing, unregistered)
    if (not all(isinstance(values, list) for values in lists)
            or not isinstance(actors_raw, list)
            or (inventory_error is not None and
                (not isinstance(inventory_error, str) or not inventory_error))
            or any(any(not isinstance(item, str) or not item for item in values)
                   for values in lists)):
        return _invalid_snapshot("truth_actor_arrays_missing", now_s, expected,
                                 source=packet_source, sequence=sequence,
                                 timestamp_s=float(timestamp), session_id=session_id)
    listed_ids, packet_expected, scene_ids = map(tuple, (listed, expected_in_packet, scene))
    missing_ids, unregistered_ids = map(tuple, (missing, unregistered))
    diagnostics = {"source": packet_source, "sequence": sequence,
                   "timestamp_s": float(timestamp), "session_id": session_id,
                   "missing_actor_ids": missing_ids, "unregistered_actor_ids": unregistered_ids,
                   "scene_actor_ids": scene_ids}
    if any(len(values) != len(set(values)) for values in (listed_ids, packet_expected, scene_ids,
                                                           missing_ids, unregistered_ids)):
        return _invalid_snapshot("truth_actor_registry_duplicate", now_s, expected, **diagnostics)
    if (listed_ids != tuple(sorted(expected)) or tuple(sorted(packet_expected)) != expected
            or tuple(sorted(scene_ids)) != expected or missing_ids or unregistered_ids
            or inventory_error is not None
            or len(actors_raw) != len(expected)):
        return _invalid_snapshot("truth_actor_registry_mismatch", now_s, expected, **diagnostics)
    if raw.get("coverage_valid") is not True:
        return _invalid_snapshot("truth_coverage_incomplete", now_s, expected, **diagnostics)
    actors = []
    for actor in actors_raw:
        if not isinstance(actor, dict):
            return _invalid_snapshot("truth_actor_malformed", now_s, expected, **diagnostics)
        name = actor.get("def")
        values = [actor.get(k) for k in ("x_m", "y_m", "yaw_rad", "vx_mps", "vy_mps")]
        if (not isinstance(name, str) or not name
                or not all(_finite_number(v) for v in values)):
            return _invalid_snapshot("truth_actor_pose_invalid", now_s, expected, **diagnostics)
        actors.append(TruthActor(name, *(float(v) for v in values)))
    if (len({a.def_name for a in actors}) != len(expected)
            or {a.def_name for a in actors} != set(expected)):
        return _invalid_snapshot("truth_actor_payload_mismatch", now_s, expected, **diagnostics)
    return ActorSnapshot(
        source="webots_supervisor_world_truth",
        timestamp_s=float(timestamp),
        sequence=sequence,
        actors=tuple(actors),
        actor_ids=tuple(sorted(listed_ids)),
        expected_actor_ids=expected,
        coverage_valid=True,
        session_id=session_id,
        scene_actor_ids=tuple(sorted(scene_ids)),
    )


class WebotsTruthSnapshotReader:
    """Read the latest Emitter/Receiver packet while retaining source time."""

    def __init__(self, driver: Any, expected_actor_ids: tuple[str, ...],
                 *, device_name: str = "lane_change_truth_receiver",
                 timestep_ms: int | None = None):
        try:
            ids = tuple(expected_actor_ids) if isinstance(expected_actor_ids, (tuple, list)) else ()
        except (TypeError, ValueError):
            ids = ()
        self.registry_valid = bool(ids) and all(
            isinstance(item, str) and item for item in ids
        ) and len(set(ids)) == len(ids)
        self.expected_actor_ids = tuple(sorted(ids)) if self.registry_valid else ()
        self.receiver = None
        self._last_snapshot: ActorSnapshot | None = None
        self._last_session_id: str | None = None
        self._last_sequence = -1
        self._last_source_timestamp_s = -math.inf
        self._last_fingerprint: str | None = None
        self._latched_error: str | None = None
        try:
            self.receiver = driver.getDevice(device_name)
            if self.receiver is not None:
                step = timestep_ms or int(driver.getBasicTimeStep())
                self.receiver.enable(step)
        except (AttributeError, RuntimeError, TypeError):
            self.receiver = None

    @staticmethod
    def _packet_text(receiver: Any) -> str | bytes:
        if hasattr(receiver, "getString"):
            return receiver.getString()
        return receiver.getData()

    def read(self, now_s: float) -> ActorSnapshot:
        if not self.registry_valid:
            return _invalid_snapshot("truth_expected_registry_invalid", now_s)
        if self.receiver is None:
            return _invalid_snapshot("truth_receiver_unavailable", now_s, self.expected_actor_ids)
        batch_error = None
        batch_error_snapshot = None
        saw_packet = False
        latest_valid = None
        try:
            queue_length = int(self.receiver.getQueueLength())
            while queue_length > 0:
                saw_packet = True
                raw = self._packet_text(self.receiver)
                parsed = parse_truth_snapshot(
                    raw, expected_actor_ids=self.expected_actor_ids, now_s=now_s
                )
                try:
                    decoded = json.loads(
                        raw.decode("utf-8") if isinstance(raw, bytes) else raw,
                        object_pairs_hook=_unique_json_object,
                    )
                    fingerprint = json.dumps(decoded, sort_keys=True, separators=(",", ":"))
                except (ValueError, TypeError, UnicodeDecodeError, RecursionError):
                    decoded = None
                    fingerprint = repr(raw)
                if parsed.reason is not None:
                    reason = parsed.reason
                    # Even a well-formed packet with incomplete coverage burns
                    # its sequence. Correcting/replaying its payload under the
                    # same sequence must not restore a prior clear snapshot.
                    if (isinstance(decoded, dict)
                            and decoded.get("schema_version") == 2
                            and decoded.get("source") == "webots_supervisor_world_truth"
                            and decoded.get("session_id") == self._last_session_id
                            and isinstance(decoded.get("sequence"), int)
                            and not isinstance(decoded.get("sequence"), bool)
                            and _finite_number(decoded.get("timestamp_s"))):
                        invalid_sequence = decoded["sequence"]
                        invalid_timestamp = float(decoded["timestamp_s"])
                        if invalid_sequence == self._last_sequence:
                            reason = ("truth_sequence_duplicate"
                                      if fingerprint == self._last_fingerprint
                                      else "truth_sequence_conflict")
                        elif invalid_sequence < self._last_sequence:
                            reason = "truth_sequence_out_of_order"
                        elif invalid_timestamp <= self._last_source_timestamp_s:
                            reason = "truth_timestamp_not_advanced"
                        else:
                            self._last_sequence = invalid_sequence
                            self._last_source_timestamp_s = invalid_timestamp
                            self._last_fingerprint = fingerprint
                    batch_error = reason
                elif self._last_session_id is not None and parsed.session_id != self._last_session_id:
                    self._last_session_id = parsed.session_id
                    self._last_sequence = parsed.sequence
                    self._last_source_timestamp_s = parsed.timestamp_s
                    self._last_fingerprint = fingerprint
                    self._last_snapshot = None
                    batch_error = "truth_session_changed_rehandshake"
                else:
                    if self._last_session_id is None:
                        self._last_session_id = parsed.session_id
                    if parsed.sequence == self._last_sequence:
                        batch_error = ("truth_sequence_duplicate" if fingerprint == self._last_fingerprint
                                       else "truth_sequence_conflict")
                    elif parsed.sequence < self._last_sequence:
                        batch_error = "truth_sequence_out_of_order"
                    elif parsed.timestamp_s <= self._last_source_timestamp_s:
                        batch_error = "truth_timestamp_not_advanced"
                    else:
                        self._last_sequence = parsed.sequence
                        self._last_source_timestamp_s = parsed.timestamp_s
                        self._last_fingerprint = fingerprint
                        latest_valid = parsed
                if batch_error is not None and batch_error_snapshot is None:
                    batch_error_snapshot = _invalid_snapshot(
                        batch_error, now_s, self.expected_actor_ids,
                        source=parsed.source, sequence=parsed.sequence,
                        timestamp_s=parsed.timestamp_s, session_id=parsed.session_id,
                        missing_actor_ids=parsed.missing_actor_ids,
                        unregistered_actor_ids=parsed.unregistered_actor_ids,
                        scene_actor_ids=parsed.scene_actor_ids,
                    )
                self.receiver.nextPacket()
                queue_length = int(self.receiver.getQueueLength())
        except (AttributeError, RuntimeError, TypeError, ValueError):
            self._latched_error = "truth_receiver_read_failed"
            return _invalid_snapshot(self._latched_error, now_s, self.expected_actor_ids)
        if batch_error is not None:
            self._latched_error = batch_error
            return batch_error_snapshot or _invalid_snapshot(
                batch_error, now_s, self.expected_actor_ids
            )
        if latest_valid is not None:
            self._last_snapshot = latest_valid
            self._latched_error = None
        if self._latched_error is not None:
            return _invalid_snapshot(self._latched_error, now_s, self.expected_actor_ids)
        if self._last_snapshot is None:
            reason = "truth_packet_not_received" if not saw_packet else "truth_packet_invalid"
            return _invalid_snapshot(reason, now_s, self.expected_actor_ids)
        # Re-validate against this planning time; never stamp a cached packet as new.
        return parse_truth_snapshot(
            {
                "schema_version": 2,
                "source": self._last_snapshot.source,
                "session_id": self._last_snapshot.session_id,
                "sequence": self._last_snapshot.sequence,
                "timestamp_s": self._last_snapshot.timestamp_s,
                "coverage_valid": self._last_snapshot.coverage_valid,
                "actor_ids": list(self._last_snapshot.actor_ids),
                "expected_actor_ids": list(self._last_snapshot.expected_actor_ids),
                "scene_actor_ids": list(self._last_snapshot.scene_actor_ids),
                "missing_actor_ids": [],
                "unregistered_actor_ids": [],
                "inventory_error": None,
                "actors": [vars(actor) | {"def": actor.def_name}
                           for actor in self._last_snapshot.actors],
            },
            expected_actor_ids=self.expected_actor_ids,
            now_s=now_s,
        )


def _project_polyline(points: list[tuple[float, float]], stations: list[float],
                      x: float, y: float) -> tuple[float, float, float, float] | None:
    """Return (station, signed-left offset, tangent heading, lateral distance)."""
    if len(points) < 2 or len(stations) != len(points):
        return None
    best = None
    for i, (a, b) in enumerate(pairwise(points)):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        if length2 <= 1e-10:
            continue
        t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / length2))
        px, py = a[0] + t * dx, a[1] + t * dy
        length = math.sqrt(length2)
        left_x, left_y = -dy / length, dx / length
        delta_x, delta_y = x - px, y - py
        signed = delta_x * left_x + delta_y * left_y
        station = stations[i] + t * (stations[i + 1] - stations[i])
        heading = math.atan2(dy, dx)
        candidate = (math.hypot(delta_x, delta_y), station, signed, heading)
        if best is None or candidate[0] < best[0]:
            best = candidate
    if best is None:
        return None
    return best[1], best[2], best[3], best[0]


def _lane_geometry(graph: dict, lane_id: str) -> tuple[dict, list[dict], list[tuple[float, float]], list[float]] | None:
    lane = graph.get("lanes", {}).get(lane_id)
    if not isinstance(lane, dict):
        return None
    points_by_id = graph.get("waypoints", {})
    try:
        nodes = [points_by_id[node_id] for node_id in lane["waypoint_ids"]]
        points = [(float(n["x"]), float(n["y"])) for n in nodes]
        stations = [float(n["road_s_m"]) for n in nodes]
    except (KeyError, TypeError, ValueError):
        return None
    if len(nodes) < 2 or not all(math.isfinite(v) for p in points for v in p + (0.0,)):
        return None
    if not all(math.isfinite(s) for s in stations):
        return None
    return lane, nodes, points, stations


def _expected_active_heading_offset_rad(side: str, directed_progress_m: float) -> float:
    """Heading of the frozen quintic lane-change path relative to the lane tangent.

    BasicPlanner freezes y(x) = offset * (10u^3 - 15u^4 + 6u^5), u = x / L, with
    L = LANE_CHANGE_TRAJECTORY_M and |offset| = LANE_CENTER_SPACING_M at the
    manoeuvre start. Its slope peaks at 1.875 * offset / L (about 14.7 deg), so a
    vehicle correctly tracking the plan is not aligned with either lane tangent.
    Progress outside [0, L] has zero expected offset.
    """
    if not math.isfinite(directed_progress_m):
        return 0.0
    u = max(0.0, min(1.0, directed_progress_m / LANE_CHANGE_TRAJECTORY_M))
    slope = (LANE_CENTER_SPACING_M / LANE_CHANGE_TRAJECTORY_M
             * (30.0 * u ** 2 - 60.0 * u ** 3 + 30.0 * u ** 4))
    return math.atan(slope) * (1.0 if side == "left" else -1.0)


def _visual_map_max_delta(lane_result: Any, nodes: list[dict], state: Any,
                          minimum_confidence: float = 0.5) -> float | None:
    """Diagnostic only: max |visual - map| lateral delta at 5/10/15 m, or None."""
    try:
        if lane_result is None or float(getattr(lane_result, "confidence", 0.0)) < minimum_confidence:
            return None
        visual = sorted((float(p[0]), float(p[1])) for p in getattr(lane_result, "centreline", ())
                        if len(p) >= 2 and math.isfinite(float(p[0])) and math.isfinite(float(p[1])))
        if len(visual) < 2:
            return None
        local = [to_vehicle_frame(float(n["x"]), float(n["y"]), float(state.position[0]),
                                  float(state.position[1]), float(state.heading_rad)) for n in nodes]
        local = [item for item in local if item[0] > 0.0]
        if not local:
            return None
        deltas = []
        for forward in (5.0, 10.0, 15.0):
            visual_lateral = min(visual, key=lambda item: abs(item[0] - forward))[1]
            map_lateral = min(local, key=lambda item: abs(item[0] - forward))[1]
            deltas.append(abs(map_lateral - visual_lateral))
        return max(deltas)
    except (TypeError, ValueError, AttributeError):
        return None


def _sample_visual_conflict(lane_result: Any, source_nodes: list[dict], state: Any,
                            minimum_confidence: float = 0.5) -> bool:
    """Compare vision only with the mapped source lane; never infer target geometry."""
    if lane_result is None or float(getattr(lane_result, "confidence", 0.0)) < minimum_confidence:
        return False
    visual = tuple(getattr(lane_result, "centreline", ()))
    if len(visual) < 2:
        return False
    visual = sorted((float(p[0]), float(p[1])) for p in visual
                    if len(p) >= 2 and math.isfinite(float(p[0])) and math.isfinite(float(p[1])))
    if len(visual) < 2:
        return True
    map_local = [to_vehicle_frame(float(n["x"]), float(n["y"]),
                                  float(state.position[0]), float(state.position[1]),
                                  float(state.heading_rad)) for n in source_nodes]
    comparisons = []
    for forward in (5.0, 10.0, 15.0):
        candidates = [(abs(x - forward), lateral) for x, lateral in visual]
        visual_lateral = min(candidates, key=lambda item: item[0])[1]
        map_candidates = [(abs(x - forward), lateral) for x, lateral in map_local if x > 0.0]
        if not map_candidates:
            return True
        delta_x, map_lateral = min(map_candidates, key=lambda item: item[0])
        if delta_x > 4.0:
            return True
        comparisons.append(abs(map_lateral - visual_lateral))
    return max(comparisons, default=0.0) > VISUAL_CONFLICT_LIMIT_M


_VISUAL_DIAGNOSTIC_DISTANCES_M = (5.0, 10.0, 15.0)
_VISUAL_DIAGNOSTIC_POINT_LIMIT = 12
_VISUAL_DIAGNOSTIC_DECIMALS = 3
_VISUAL_CENTRELINE_SOURCES = (
    "both_boundaries",
    "left_only_offset",
    "right_only_offset",
    "previous_frame",
    "none",
)


def _diagnostic_points(points: Any) -> list[list[float]]:
    """Return up to 12 finite (forward, lateral) points rounded to millimetres."""
    result: list[list[float]] = []
    if points is None:
        return result
    try:
        iterator = iter(points)
    except TypeError:
        return result
    for point in iterator:
        try:
            forward = float(point[0])
            lateral = float(point[1])
        except (IndexError, KeyError, TypeError, ValueError):
            continue
        if not math.isfinite(forward) or not math.isfinite(lateral):
            continue
        result.append([round(forward, _VISUAL_DIAGNOSTIC_DECIMALS),
                       round(lateral, _VISUAL_DIAGNOSTIC_DECIMALS)])
        if len(result) >= _VISUAL_DIAGNOSTIC_POINT_LIMIT:
            break
    return result


def _local_map_points(nodes: list[dict], state: Any) -> list[tuple[float, float]]:
    """Project mapped lane nodes into the vehicle frame and keep forward points."""
    local: list[tuple[float, float]] = []
    for node in nodes:
        try:
            point = to_vehicle_frame(float(node["x"]), float(node["y"]),
                                     float(state.position[0]), float(state.position[1]),
                                     float(state.heading_rad))
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(point[0]) and math.isfinite(point[1]) and point[0] > 0.0:
            local.append((float(point[0]), float(point[1])))
    return sorted(local)


def _local_visual_points(lane_result: Any, attribute: str) -> list[tuple[float, float]]:
    """Return one camera polyline as finite (forward, lateral) samples."""
    points = getattr(lane_result, attribute, ()) if lane_result is not None else ()
    result: list[tuple[float, float]] = []
    for point in points or ():
        try:
            forward = float(point[0])
            lateral = float(point[1])
        except (IndexError, KeyError, TypeError, ValueError):
            continue
        if math.isfinite(forward) and math.isfinite(lateral):
            result.append((forward, lateral))
    return sorted(result)


def _nearest_lateral(points: list[tuple[float, float]], forward: float) -> float | None:
    """Return the lateral value of the sample nearest to ``forward`` metres."""
    if not points:
        return None
    return float(min(points, key=lambda item: abs(item[0] - forward))[1])


def _visual_evidence_diagnostics(lane_result: Any, minimum_confidence: float,
                                 visual_evidence: Any) -> dict:
    """Describe the camera evidence used by the visual consistency gate.

    Diagnostics only: no value returned here is read by the gate.
    """
    evidence = visual_evidence if isinstance(visual_evidence, dict) else {}
    corridor = evidence.get("corridor")
    corridor = corridor if isinstance(corridor, dict) else {}
    try:
        confidence = float(getattr(lane_result, "confidence", 0.0))
    except (TypeError, ValueError):
        confidence = 0.0
    if not math.isfinite(confidence):
        confidence = 0.0
    centre = _diagnostic_points(getattr(lane_result, "centreline", None)
                                if lane_result is not None else None)
    left = _diagnostic_points(getattr(lane_result, "left_boundary", None)
                              if lane_result is not None else None)
    right = _diagnostic_points(getattr(lane_result, "right_boundary", None)
                               if lane_result is not None else None)
    source = evidence.get("centreline_source") or corridor.get("centreline_source")
    if source not in _VISUAL_CENTRELINE_SOURCES:
        source = "both_boundaries" if centre and left and right else "none"
    is_fresh = evidence.get("is_fresh", True)
    return {
        "visual_lane_confidence": confidence,
        "visual_lane_frame_id": evidence.get("frame_id"),
        "visual_lane_timestamp_s": evidence.get("timestamp_s"),
        "visual_lane_is_fresh": bool(is_fresh),
        "visual_lane_above_confidence_threshold": bool(
            confidence >= minimum_confidence
        ),
        "visual_centreline_source": source,
        "visual_centreline_local_m": centre,
        "visual_left_boundary_local_m": left,
        "visual_right_boundary_local_m": right,
        "visual_centreline_point_count": len(centre),
        "corridor_component_count": corridor.get("component_count"),
        "corridor_eligible_component_count": corridor.get("eligible_component_count"),
        "corridor_selected_label": corridor.get("selected_label"),
        "corridor_selected_label_score": corridor.get("selected_score"),
        "corridor_runner_up_score": corridor.get("runner_up_score"),
        "corridor_score_margin": corridor.get("score_margin"),
        "corridor_selected_centroid_px": corridor.get("selected_centroid_px"),
        "corridor_runner_up_centroid_px": corridor.get("runner_up_centroid_px"),
        "corridor_valid_rows": corridor.get("valid_rows"),
        "corridor_sample_rows": corridor.get("sample_rows"),
        "corridor_width_px_rows": corridor.get("row_widths_px"),
        "corridor_confidence": corridor.get("confidence"),
    }


def _map_comparison_diagnostics(lane_result: Any, source_nodes: list[dict],
                                target_nodes: list[dict], state: Any) -> dict:
    """Map-vs-vision lateral table at 5/10/15 m for the visual gate.

    Diagnostics only: the table reproduces the quantities
    ``_sample_visual_conflict`` compares but never influences its result.
    """
    map_source = _local_map_points(source_nodes, state)
    map_target = _local_map_points(target_nodes, state)
    visual_centre = _local_visual_points(lane_result, "centreline")
    visual_left = _local_visual_points(lane_result, "left_boundary")
    visual_right = _local_visual_points(lane_result, "right_boundary")
    table = []
    for forward in _VISUAL_DIAGNOSTIC_DISTANCES_M:
        source_lateral = _nearest_lateral(map_source, forward)
        target_lateral = _nearest_lateral(map_target, forward)
        divider_lateral = (None if source_lateral is None or target_lateral is None
                           else (source_lateral + target_lateral) / 2.0)
        centre_lateral = _nearest_lateral(visual_centre, forward)
        left_lateral = _nearest_lateral(visual_left, forward)
        right_lateral = _nearest_lateral(visual_right, forward)
        width = (None if left_lateral is None or right_lateral is None
                 else abs(left_lateral - right_lateral))
        table.append({
            "forward_m": forward,
            "map_source_lateral_m": source_lateral,
            "map_target_lateral_m": target_lateral,
            "map_divider_lateral_m": divider_lateral,
            "visual_centre_lateral_m": centre_lateral,
            "visual_left_lateral_m": left_lateral,
            "visual_right_lateral_m": right_lateral,
            "visual_width_m": width,
            "visual_centre_to_divider_m": (None if centre_lateral is None
                                           or divider_lateral is None
                                           else centre_lateral - divider_lateral),
        })
    return {
        "visual_map_samples": table,
        "visual_map_sample_forward_m": [row["forward_m"] for row in table],
        "map_source_lateral_m": [row["map_source_lateral_m"] for row in table],
        "map_target_lateral_m": [row["map_target_lateral_m"] for row in table],
        "map_divider_lateral_m": [row["map_divider_lateral_m"] for row in table],
        "visual_centre_lateral_m": [row["visual_centre_lateral_m"] for row in table],
        "visual_left_lateral_m": [row["visual_left_lateral_m"] for row in table],
        "visual_right_lateral_m": [row["visual_right_lateral_m"] for row in table],
        "visual_corridor_width_m": [row["visual_width_m"] for row in table],
    }


def _lane_clearance(actors, points, stations, lane_direction, ego_s, tangent,
                    lane_half_width, speed, *, lane_label):
    """Return front/rear clearance for one mapped lane from world truth."""
    front_gap = rear_gap = None
    front_closing = rear_closing = None
    front_clear = rear_clear = False
    front_actor = rear_actor = None
    obstacles = []
    for actor in actors:
        projected = _project_polyline(points, stations, actor.x_m, actor.y_m)
        if projected is None:
            return {"projection_failed": True, "ambiguous": False}
        actor_s, _left, _heading, lateral_error = projected
        if lateral_error > lane_half_width + ACTOR_LANE_MARGIN_M:
            continue
        # A centre near a lane boundary cannot be assigned safely between this
        # lane and its adjacent lane from world truth alone.
        if lateral_error > lane_half_width - 0.25:
            return {"projection_failed": False, "ambiguous": True}
        # road_s_m stays in Road.wayPoints[0] -> [1] coordinates, so it
        # decreases while travelling along a B-direction lane.
        delta_s = ((ego_s - actor_s) if lane_direction == "B"
                   else (actor_s - ego_s))
        # Lane polylines are stored in travel order for both F and B.
        actor_velocity_along = actor.vx_mps * tangent[0] + actor.vy_mps * tangent[1]
        if delta_s > 0.0:
            obstacles.append((delta_s, "front", actor_velocity_along, actor))
        elif delta_s < 0.0:
            obstacles.append((-delta_s, "rear", actor_velocity_along, actor))
        else:
            obstacles.append((0.0, "front", actor_velocity_along, actor))

    def describe(actor, speed_along):
        return {
            "id": actor.def_name,
            "position_xy_m": (actor.x_m, actor.y_m),
            "world_velocity_xy_mps": (actor.vx_mps, actor.vy_mps),
            f"speed_along_{lane_label}_lane_mps": speed_along,
        }

    fronts = [item for item in obstacles if item[1] == "front"]
    rears = [item for item in obstacles if item[1] == "rear"]
    if fronts:
        separation, _, actor_speed, actor = min(fronts, key=lambda item: item[0])
        front_gap = separation  # centre-to-centre metres from world XY
        front_closing = max(0.0, speed - actor_speed)
        front_actor = describe(actor, actor_speed)
    else:
        # Full actor registry coverage with no range or occlusion gap.
        front_clear = True
    if rears:
        separation, _, actor_speed, actor = min(rears, key=lambda item: item[0])
        rear_gap = separation
        rear_closing = max(0.0, actor_speed - speed)
        rear_actor = describe(actor, actor_speed)
    else:
        rear_clear = True
    return {
        "projection_failed": False,
        "ambiguous": False,
        "front_gap_m": front_gap,
        "rear_gap_m": rear_gap,
        "front_closing_speed_mps": front_closing,
        "rear_closing_speed_mps": rear_closing,
        "front_clear": front_clear,
        "rear_clear": rear_clear,
        "front_actor": front_actor,
        "rear_actor": rear_actor,
    }


VISUAL_BAND_LIMIT_M = VISUAL_CONFLICT_LIMIT_M
VISUAL_BAND_MIN_SAMPLES = 2
VISUAL_BAND_STATIONS_M = (5.0, 10.0, 15.0)
# Two 3.5 m lanes plus a 1.0 m allowance. A wider corridor has merged a
# third lane and is not the band this manoeuvre crosses.
VISUAL_BAND_MAX_WIDTH_M = 8.0


def _interpolated_lateral(points: list[tuple[float, float]], station: float) -> float | None:
    """Return the lateral at an exact forward station, or None when unbracketed."""
    if len(points) < 2:
        return None
    ordered = sorted(points)
    if station < ordered[0][0] - 1e-9 or station > ordered[-1][0] + 1e-9:
        return None
    for (x0, y0), (x1, y1) in pairwise(ordered):
        if x0 - 1e-9 <= station <= x1 + 1e-9:
            if x1 - x0 <= 1e-9:
                return float(y0)
            ratio = (station - x0) / (x1 - x0)
            return float(y0 + ratio * (y1 - y0))
    return float(ordered[-1][1])


def _is_forward_monotone(points: list[tuple[float, float]]) -> bool:
    """Reject a polyline delivered in reverse travel order."""
    return all(second[0] >= first[0] - 1e-9 for first, second in pairwise(points))


def _execution_visual_band_conflict(lane_result: Any, source_nodes: list[dict],
                                    target_nodes: list[dict], state: Any,
                                    minimum_confidence: float) -> tuple[bool, dict]:
    """Phase-correct visual consistency test used while a change is executing.

    A vehicle straddling the divider cannot produce a lane-centre measurement:
    the ego-corridor head legitimately returns one corridor spanning both
    lanes, centred near the divider. The correct question for that phase is
    whether the camera corridor still lies within the mapped band spanned by
    the source and target lane centres, evaluated at the same forward station
    in the vehicle frame (linear interpolation, so the vehicle yaw cancels
    exactly instead of biasing a nearest-node comparison).
    """
    diagnostics: dict = {
        "visual_band_conflict": None,
        "visual_band_reason": None,
        "visual_band_valid_samples": 0,
        "visual_band_samples": [],
    }
    if lane_result is None:
        diagnostics["visual_band_reason"] = "no_lane_result"
        return False, diagnostics
    try:
        confidence = float(getattr(lane_result, "confidence", 0.0))
    except (TypeError, ValueError):
        confidence = 0.0
    if not math.isfinite(confidence) or confidence < minimum_confidence:
        diagnostics["visual_band_reason"] = "confidence_below_threshold"
        return False, diagnostics
    raw_centre = list(getattr(lane_result, "centreline", ()) or ())
    raw_left = list(getattr(lane_result, "left_boundary", ()) or ())
    raw_right = list(getattr(lane_result, "right_boundary", ()) or ())
    centre = _local_visual_points(lane_result, "centreline")
    left = _local_visual_points(lane_result, "left_boundary")
    right = _local_visual_points(lane_result, "right_boundary")
    if len(centre) < 2:
        diagnostics["visual_band_reason"] = "centreline_too_short"
        return True, diagnostics
    for raw in (raw_centre, raw_left, raw_right):
        delivered = []
        for point in raw:
            try:
                delivered.append((float(point[0]), float(point[1])))
            except (IndexError, KeyError, TypeError, ValueError):
                continue
        if not _is_forward_monotone(delivered):
            diagnostics["visual_band_reason"] = "visual_polyline_reversed"
            return True, diagnostics
    map_source = _local_map_points(source_nodes, state)
    map_target = _local_map_points(target_nodes, state)
    table = []
    valid = 0
    for station in VISUAL_BAND_STATIONS_M:
        centre_lateral = _interpolated_lateral(centre, station)
        source_lateral = _interpolated_lateral(map_source, station)
        target_lateral = _interpolated_lateral(map_target, station)
        if centre_lateral is None or source_lateral is None or target_lateral is None:
            table.append({"forward_m": station, "usable": False})
            continue
        low = min(source_lateral, target_lateral)
        high = max(source_lateral, target_lateral)
        left_lateral = _interpolated_lateral(left, station)
        right_lateral = _interpolated_lateral(right, station)
        width = (None if left_lateral is None or right_lateral is None
                 else abs(left_lateral - right_lateral))
        inside = low - VISUAL_BAND_LIMIT_M <= centre_lateral <= high + VISUAL_BAND_LIMIT_M
        # The left boundary must stay left of the right boundary. A mirrored
        # lateral convention inverts this without changing the width.
        inverted = (left_lateral is not None and right_lateral is not None
                    and left_lateral <= right_lateral)
        too_wide = width is not None and width > VISUAL_BAND_MAX_WIDTH_M
        table.append({
            "forward_m": station,
            "usable": True,
            "visual_centre_lateral_m": centre_lateral,
            "map_source_lateral_m": source_lateral,
            "map_target_lateral_m": target_lateral,
            "band_low_m": low,
            "band_high_m": high,
            "visual_left_lateral_m": left_lateral,
            "visual_right_lateral_m": right_lateral,
            "visual_width_m": width,
            "inside_band": bool(inside),
        })
        valid += 1
        reason = None
        if inverted:
            reason = "corridor_boundaries_inverted"
        elif not inside:
            reason = "centre_outside_lane_band"
        elif too_wide:
            reason = "corridor_wider_than_lane_band"
        if reason is not None:
            diagnostics.update({
                "visual_band_conflict": True,
                "visual_band_reason": reason,
                "visual_band_valid_samples": valid,
                "visual_band_samples": table,
            })
            return True, diagnostics
    diagnostics.update({
        "visual_band_conflict": valid < VISUAL_BAND_MIN_SAMPLES,
        "visual_band_reason": (None if valid >= VISUAL_BAND_MIN_SAMPLES
                               else "insufficient_band_samples"),
        "visual_band_valid_samples": valid,
        "visual_band_samples": table,
    })
    return valid < VISUAL_BAND_MIN_SAMPLES, diagnostics


class TargetLaneObservationBuilder:
    """Combine an explicit route edge with map geometry and fresh actor truth."""

    def __init__(self, graph: dict, *, map_valid: bool,
                 expected_actor_ids: tuple[str, ...],
                 minimum_lane_confidence: float = 0.5):
        self.graph = graph
        try:
            actor_ids = (tuple(expected_actor_ids)
                         if isinstance(expected_actor_ids, (tuple, list)) else ())
        except (TypeError, ValueError):
            actor_ids = ()
        self.actor_registry_valid = (
            bool(actor_ids)
            and all(isinstance(item, str) and item for item in actor_ids)
            and len(set(actor_ids)) == len(actor_ids)
        )
        self.expected_actor_ids = tuple(sorted(actor_ids)) if self.actor_registry_valid else ()
        self.map_valid = bool(map_valid) and self.actor_registry_valid
        if not math.isfinite(minimum_lane_confidence) or not 0.0 <= minimum_lane_confidence <= 1.0:
            raise ValueError("minimum_lane_confidence must be in [0, 1]")
        self.minimum_lane_confidence = float(minimum_lane_confidence)

    def build(self, request: Any, state: Any, *, now_s: float,
              actor_snapshot: ActorSnapshot | None,
              lane_result: Any = None,
              active_change: bool = False,
              visual_evidence: Any = None) -> ObservationBuildResult:
        """Return a fail-closed observation and a concise denial reason."""
        req = request if isinstance(request, dict) else {}
        from_lane = req.get("from_lane_id")
        to_lane = req.get("to_lane_id")
        side = req.get("crossing_side")
        edge_type = req.get("type") or req.get("edge_type")
        valid_geometry = False
        boundary_allowed = False
        front_gap = rear_gap = None
        front_closing = rear_closing = None
        front_clear = rear_clear = False
        front_coverage_valid = rear_coverage_valid = False
        source_front_coverage_valid = source_rear_coverage_valid = False
        source_front_gap = source_rear_gap = None
        source_front_closing = source_rear_closing = None
        source_front_clear = source_rear_clear = False
        visual_conflict = False
        visual_conflict_source = False
        visual_conflict_target = False
        geometry_internally_valid = False
        observed_at = None
        # No projection has happened yet. A denied observation must not carry a
        # plausible-looking "already arrived" offset; NaN is the explicit
        # "unset" value and is rejected by LaneChangePlanner.
        lateral_offset = math.nan
        observed_source_s = None
        observed_direction = None
        denial = None
        snapshot = actor_snapshot
        front_actor_diagnostic = None
        rear_actor_diagnostic = None
        diagnostics = {
            "packet_source": getattr(snapshot, "source", None),
            "packet_timestamp_s": getattr(snapshot, "timestamp_s", None),
            "packet_sequence": getattr(snapshot, "sequence", None),
            "packet_session_id": getattr(snapshot, "session_id", None),
            "packet_age_s": (float(now_s) - float(snapshot.timestamp_s)
                             if _finite_number(now_s)
                             and _finite_number(getattr(snapshot, "timestamp_s", None)) else None),
            "packet_rejection_reason": getattr(snapshot, "reason", None),
            "coverage_valid": getattr(snapshot, "coverage_valid", False) is True,
            "expected_actor_ids": getattr(snapshot, "expected_actor_ids", ()),
            "actor_ids": getattr(snapshot, "actor_ids", ()),
            "scene_actor_ids": getattr(snapshot, "scene_actor_ids", ()),
            "missing_actor_ids": getattr(snapshot, "missing_actor_ids", ()),
            "unregistered_actor_ids": getattr(snapshot, "unregistered_actor_ids", ()),
            "ego_position_xy_m": getattr(state, "position", None),
            "ego_heading_rad": getattr(state, "heading_rad", None),
            "ego_speed_mps": getattr(state, "speed_mps", None),
            "ego_state_timestamp_s": getattr(state, "timestamp", None),
            "route_epoch": req.get("route_epoch"),
            "edge_key": req.get("edge_key"),
            "from_waypoint_id": req.get("from_waypoint_id"),
            "to_waypoint_id": req.get("to_waypoint_id"),
            "boundary_permission_key": req.get("boundary_permission_key"),
            "permission_range_m": req.get("permission_range_m"),
            "crossing_range_m": req.get("crossing_range_m"),
            "execution_start_source_road_s_m": req.get(
                "execution_start_source_road_s_m"
            ),
            "active_change": bool(active_change),
            "from_lane_id": from_lane,
            "to_lane_id": to_lane,
            "direction": req.get("direction"),
            "side": side,
        }
        # Camera evidence is described on every cycle the observation is built,
        # including cycles that are later denied, so the trace can show what the
        # visual gate was looking at. These keys are never read back.
        diagnostics.update(_visual_evidence_diagnostics(
            lane_result, self.minimum_lane_confidence, visual_evidence
        ))

        def result() -> ObservationBuildResult:
            def ttc_status(gap, closing, clear, coverage):
                if coverage is not True:
                    return "coverage_invalid"
                if gap is None:
                    return "clear" if clear is True else "unknown"
                if not _finite_number(closing):
                    return "closing_speed_invalid"
                return "no_closing" if float(closing) <= 1e-9 else "finite"

            evidence = visual_evidence if isinstance(visual_evidence, dict) else {}
            visual_frame_id = evidence.get("frame_id")
            if isinstance(visual_frame_id, bool) or not isinstance(visual_frame_id, int):
                visual_frame_id = None
            observation = TargetLaneObservation(
                lateral_offset_m=lateral_offset,
                boundary_crossing_allowed=boundary_allowed,
                nearest_front_gap_m=front_gap,
                nearest_rear_gap_m=rear_gap,
                lane_geometry_valid=bool(valid_geometry and not visual_conflict),
                observation_timestamp_s=observed_at,
                from_lane_id=from_lane if isinstance(from_lane, str) else None,
                to_lane_id=to_lane if isinstance(to_lane, str) else None,
                change_side=side if side in ("left", "right") else None,
                front_clear=front_clear,
                rear_clear=rear_clear,
                front_coverage_valid=front_coverage_valid,
                rear_coverage_valid=rear_coverage_valid,
                front_closing_speed_mps=front_closing,
                rear_closing_speed_mps=rear_closing,
                route_epoch=req.get("route_epoch") if isinstance(req.get("route_epoch"), int) else None,
                edge_key=req.get("edge_key") if isinstance(req.get("edge_key"), str) else None,
                from_waypoint_id=(req.get("from_waypoint_id")
                                  if isinstance(req.get("from_waypoint_id"), str) else None),
                to_waypoint_id=(req.get("to_waypoint_id")
                                if isinstance(req.get("to_waypoint_id"), str) else None),
                boundary_permission_key=(req.get("boundary_permission_key")
                                         if isinstance(req.get("boundary_permission_key"), str) else None),
                observed_source_road_s_m=observed_source_s,
                observed_direction=observed_direction,
                evidence_status=denial,
                geometry_internally_valid=geometry_internally_valid,
                visual_conflict_source=visual_conflict_source,
                visual_conflict_target=visual_conflict_target,
                visual_is_fresh=bool(evidence.get("is_fresh", False)),
                visual_frame_id=visual_frame_id,
                source_front_gap_m=source_front_gap,
                source_rear_gap_m=source_rear_gap,
                source_front_clear=source_front_clear,
                source_rear_clear=source_rear_clear,
                source_front_coverage_valid=source_front_coverage_valid,
                source_rear_coverage_valid=source_rear_coverage_valid,
                source_front_closing_speed_mps=source_front_closing,
                source_rear_closing_speed_mps=source_rear_closing,
            )
            diagnostics.update({
                "observation_timestamp_s": observed_at,
                "observation_age_s": (float(now_s) - float(observed_at)
                                       if _finite_number(now_s)
                                       and _finite_number(observed_at) else None),
                "observed_source_road_s_m": observed_source_s,
                "observed_direction": observed_direction,
                "lateral_offset_m": (lateral_offset
                                      if _finite_number(lateral_offset) else None),
                "front_gap_m": front_gap,
                "front_closing_speed_mps": front_closing,
                "front_ttc_s": (front_gap / front_closing
                                if front_gap is not None and front_closing is not None
                                and front_closing > 1e-9 else None),
                "front_ttc_status": ttc_status(front_gap, front_closing,
                                               front_clear, front_coverage_valid),
                "front_actor": front_actor_diagnostic,
                "rear_gap_m": rear_gap,
                "rear_closing_speed_mps": rear_closing,
                "rear_ttc_s": (rear_gap / rear_closing
                               if rear_gap is not None and rear_closing is not None
                               and rear_closing > 1e-9 else None),
                "rear_ttc_status": ttc_status(rear_gap, rear_closing,
                                              rear_clear, rear_coverage_valid),
                "rear_actor": rear_actor_diagnostic,
                "source_front_gap_m": source_front_gap,
                "source_rear_gap_m": source_rear_gap,
                "source_front_clear": source_front_clear,
                "source_rear_clear": source_rear_clear,
                "source_front_coverage_valid": source_front_coverage_valid,
                "source_rear_coverage_valid": source_rear_coverage_valid,
                "evidence_status": denial,
                "geometry_internally_valid": geometry_internally_valid,
                "builder_denial_reason": denial,
                "final_gate_reason": None,
            })
            return ObservationBuildResult(observation, denial, diagnostics)

        if not self.map_valid or self.graph.get("lane_change_map", {}).get("valid") is not True:
            denial = ("truth_expected_registry_invalid" if not self.actor_registry_valid
                      else "lane_change_map_invalid")
            return result()
        if not all(isinstance(v, str) and v for v in (from_lane, to_lane)) or side not in ("left", "right"):
            denial = "route_change_edge_missing_lane_pair"
            return result()
        expected_type = "change_left" if side == "left" else "change_right"
        if edge_type != expected_type:
            denial = "route_edge_side_mismatch"
            return result()
        if not active_change:
            try:
                edge_distance = float(req.get("distance_to_m", math.inf))
            except (TypeError, ValueError):
                edge_distance = math.inf
            if not math.isfinite(edge_distance) or edge_distance > MAX_NEW_CHANGE_EDGE_DISTANCE_M:
                denial = "change_edge_not_imminent"
                return result()
        boundary = boundary_record(self.graph, from_lane, to_lane, side)
        if boundary is None:
            denial = "directed_boundary_permission_missing"
            return result()
        route_epoch = req.get("route_epoch")
        edge_key = req.get("edge_key")
        from_waypoint_id = req.get("from_waypoint_id")
        to_waypoint_id = req.get("to_waypoint_id")
        permission_key = req.get("boundary_permission_key")
        direction = req.get("direction")
        source_waypoint = self.graph.get("waypoints", {}).get(from_waypoint_id)
        target_waypoint = self.graph.get("waypoints", {}).get(to_waypoint_id)
        expected_range = req.get("permission_range_m")
        expected_crossing_range = req.get("crossing_range_m")
        request_source_s = req.get("source_road_s_m")
        execution_start_source_s = req.get("execution_start_source_road_s_m")
        try:
            parsed_range = tuple(float(value) for value in expected_range)
            parsed_crossing_range = tuple(float(value) for value in expected_crossing_range)
            boundary_range = tuple(float(value) for value in boundary["longitudinal_range_m"])
        except (TypeError, ValueError, KeyError):
            parsed_range = parsed_crossing_range = boundary_range = ()
        permission_ranges = directed_permission_ranges(boundary, direction)
        if permission_ranges is None:
            source_start_range = full_crossing_range = ()
        else:
            source_start_range, full_crossing_range = permission_ranges
        matching_graph_edge = any(
            edge.get("from") == from_waypoint_id
            and edge.get("to") == to_waypoint_id
            and edge.get("type") == expected_type
            and edge.get("from_lane_id") == from_lane
            and edge.get("to_lane_id") == to_lane
            and edge.get("crossing_side") == side
            for edge in self.graph.get("edges", ())
            if isinstance(edge, dict)
        )
        if (permission_ranges is None
                or isinstance(route_epoch, bool) or not isinstance(route_epoch, int) or route_epoch < 0
                or not isinstance(edge_key, str) or not edge_key
                or not isinstance(from_waypoint_id, str) or not isinstance(to_waypoint_id, str)
                or not isinstance(source_waypoint, dict) or not isinstance(target_waypoint, dict)
                or source_waypoint.get("lane_id") != from_lane
                or target_waypoint.get("lane_id") != to_lane
                or not isinstance(request_source_s, (int, float))
                or not math.isfinite(float(request_source_s))
                or abs(float(source_waypoint.get("road_s_m", math.nan))
                       - float(request_source_s)) > 1e-4
                or direction not in ("F", "B")
                or source_waypoint.get("direction") != direction
                or permission_key != permission_record_key(boundary)
                or not isinstance(expected_range, (tuple, list)) or len(expected_range) != 2
                or len(parsed_range) != 2 or not all(math.isfinite(v) for v in parsed_range)
                or parsed_range != boundary_range
                or not isinstance(expected_crossing_range, (tuple, list))
                or len(parsed_crossing_range) != 2
                or parsed_crossing_range != full_crossing_range
                or not source_start_range[0] <= float(request_source_s) <= source_start_range[1]
                or not matching_graph_edge):
            denial = "route_edge_or_permission_identity_mismatch"
            if (permission_ranges is not None and isinstance(request_source_s, (int, float))
                    and not (source_start_range[0] <= float(request_source_s) <= source_start_range[1])):
                denial = "route_edge_start_interval_invalid"
            return result()
        if boundary.get("marking_type") != "dashed_white" or boundary.get("crossing_permission") != "allowed":
            denial = "directed_boundary_prohibited"
            return result()
        source_geometry = _lane_geometry(self.graph, from_lane)
        target_geometry = _lane_geometry(self.graph, to_lane)
        if source_geometry is None or target_geometry is None:
            denial = "source_or_target_lane_missing"
            return result()
        source_lane, source_nodes, source_points, source_stations = source_geometry
        target_lane, target_nodes, target_points, target_stations = target_geometry
        if (source_lane.get("road_id") != target_lane.get("road_id")
                or source_lane.get("direction") != target_lane.get("direction")):
            denial = "lane_pair_not_same_direction_road"
            return result()
        if source_lane.get("adjacent_left_lane" if side == "left" else "adjacent_right_lane") != to_lane:
            denial = "lane_pair_not_adjacent"
            return result()
        target_reverse_neighbor = "adjacent_right_lane" if side == "left" else "adjacent_left_lane"
        if target_lane.get(target_reverse_neighbor) != from_lane:
            denial = "neighbor_relation_conflict"
            return result()
        position = getattr(state, "position", None)
        heading = getattr(state, "heading_rad", math.nan)
        state_time = getattr(state, "timestamp", math.nan)
        if (position is None or len(position) < 2
                or not all(_finite_number(v) for v in
                           (position[0], position[1], heading, state_time, now_s))):
            denial = "vehicle_pose_invalid"
            return result()
        if abs(float(now_s) - float(state_time)) > MAX_STATE_SKEW_S:
            denial = "vehicle_pose_stale"
            return result()
        src_projection = _project_polyline(source_points, source_stations, float(position[0]), float(position[1]))
        dst_projection = _project_polyline(target_points, target_stations, float(position[0]), float(position[1]))
        if src_projection is None or dst_projection is None:
            denial = "lane_centerline_unprojectable"
            return result()
        source_s, source_ego_left, source_heading, _ = src_projection
        observed_source_s = source_s
        observed_direction = source_lane.get("direction")
        target_s, ego_left_of_target, target_heading, _ = dst_projection
        lateral_offset = -ego_left_of_target
        # Phase-specific heading invariant. Before execution the ego must be
        # aligned with the lanes. While executing, the reference is the frozen
        # trajectory's own heading at the current station progress, not the
        # bare lane tangent; the same tolerance then still rejects a reversed
        # vehicle or one yawing toward the wrong side.
        expected_heading_offset = 0.0
        if active_change:
            heading_origin = (execution_start_source_s
                              if isinstance(execution_start_source_s, (int, float))
                              and math.isfinite(float(execution_start_source_s))
                              else request_source_s)
            if isinstance(heading_origin, (int, float)) and math.isfinite(float(heading_origin)):
                heading_progress = ((1.0 if direction == "F" else -1.0)
                                    * (source_s - float(heading_origin)))
                expected_heading_offset = _expected_active_heading_offset_rad(
                    side, heading_progress
                )
        heading_error = wrap_angle(float(heading) - target_heading - expected_heading_offset)
        diagnostics.update({
            "source_lane_tangent_rad": source_heading,
            "target_lane_tangent_rad": target_heading,
            "expected_heading_offset_rad": expected_heading_offset,
            "ego_heading_error_rad": heading_error,
            "ego_source_left_offset_m": source_ego_left,
            "target_road_s_m": target_s,
        })
        if (abs(heading_error) > MAX_EGO_HEADING_ERROR_RAD
                or abs(wrap_angle(source_heading - target_heading)) > math.radians(2.0)):
            denial = "vehicle_or_lane_direction_incompatible"
            return result()
        if (not active_change
                and (lateral_offset <= 0.0 if side == "left" else lateral_offset >= 0.0)):
            denial = "target_lane_offset_has_wrong_sign"
            return result()

        road = self.graph.get("roads", {}).get(source_lane.get("road_id"), {})
        lane_width = float(road.get("width_m", 0.0)) / max(1, int(road.get("number_of_lanes", 1)))
        if active_change:
            travel_sign = 1.0 if direction == "F" else -1.0
            progress_origin = (float(execution_start_source_s)
                               if isinstance(execution_start_source_s, (int, float))
                               and math.isfinite(float(execution_start_source_s))
                               else float(request_source_s))
            if not full_crossing_range[0] <= progress_origin <= full_crossing_range[1]:
                denial = "active_execution_start_outside_crossing_range"
                return result()
            directed_progress = travel_sign * (source_s - progress_origin)
            in_full_crossing = full_crossing_range[0] <= source_s <= full_crossing_range[1]
            if (not in_full_crossing or directed_progress < -0.5
                    or directed_progress > LANE_CHANGE_TRAJECTORY_M + ACTIVE_CHANGE_END_TOLERANCE_M):
                denial = "outside_permitted_road_s_range"
                return result()
        else:
            travel_sign = 1.0 if direction == "F" else -1.0
            directed_progress = travel_sign * (source_s - float(request_source_s))
            # The 25 m manoeuvre starts from the observed pose. The candidate
            # start interval, not merely the full marked-road interval, must
            # contain that pose to keep the entire change map-permitted.
            in_full_crossing = full_crossing_range[0] <= source_s <= full_crossing_range[1]
            early_start = directed_progress < -5.5
            in_safe_start = source_start_range[0] <= source_s <= source_start_range[1]
            if ((not in_full_crossing or (early_start and not in_safe_start))
                    or directed_progress < -MAX_NEW_CHANGE_EDGE_DISTANCE_M - 0.5
                    or directed_progress > 0.5):
                denial = "outside_permitted_road_s_range"
                return result()
            # Bind the observed road station to the exact pending A* edge.
            # The wider early-start window must never let evidence for a
            # different waypoint on the same lane pair authorize this one.
            try:
                requested_distance = float(req.get("distance_to_m", math.nan))
            except (TypeError, ValueError, OverflowError):
                requested_distance = math.nan
            if (not math.isfinite(requested_distance)
                    or (abs(directed_progress) > 5.5
                        and abs(-directed_progress - requested_distance) > 2.5)):
                denial = "outside_permitted_road_s_range"
                return result()
        allowed_route_drift = (LANE_CHANGE_TRAJECTORY_M + ACTIVE_CHANGE_END_TOLERANCE_M
                               if active_change else MAX_NEW_CHANGE_EDGE_DISTANCE_M + 0.5)
        travel_sign = 1.0 if direction == "F" else -1.0
        progress_origin = (
            float(execution_start_source_s)
            if active_change and isinstance(execution_start_source_s, (int, float))
            and math.isfinite(float(execution_start_source_s))
            else float(request_source_s)
        )
        directed_progress = travel_sign * (source_s - progress_origin)
        if ((active_change and not -0.5 <= directed_progress <= allowed_route_drift)
                or (not active_change
                    and not -allowed_route_drift <= directed_progress <= 0.5)):
            denial = "ego_not_at_bound_route_edge_position"
            return result()
        if not active_change and abs(source_ego_left) > max(0.75, lane_width * 0.42):
            denial = "vehicle_not_localized_in_source_lane"
            return result()
        if active_change and abs(lateral_offset) > lane_width + 0.7:
            denial = "active_change_target_geometry_diverged"
            return result()
        if not active_change and abs(target_s - source_s) > 1.0:
            denial = "source_target_station_mismatch"
            return result()

        for nodes in (source_nodes, target_nodes):
            local_low, local_high = ((source_s - 3.0, source_s + 29.0)
                                     if direction == "F"
                                     else (source_s - 29.0, source_s + 3.0))
            local = [n for n in nodes if local_low <= float(n.get("road_s_m", math.inf))
                     <= local_high]
            if len(local) < 3:
                denial = "local_lane_centerline_discontinuous"
                return result()
            if any(math.hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"])) > 4.6
                   for a, b in pairwise(local)):
                denial = "local_lane_centerline_discontinuous"
                return result()
            headings = [float(n["heading_rad"]) for n in local]
            cumulative = [0.0]
            for a, b in pairwise(headings):
                cumulative.append(cumulative[-1] + wrap_angle(b - a))
            if max(cumulative, default=0.0) - min(cumulative, default=0.0) > MAX_LOCAL_HEADING_CHANGE_RAD:
                denial = "lane_change_planner_requires_local_straight"
                return result()
        matching_distances = [
            math.hypot(float(a["x"]) - float(b["x"]), float(a["y"]) - float(b["y"]))
            for a in source_nodes for b in target_nodes
            if abs(float(a["road_s_m"]) - float(b["road_s_m"])) <= 0.2
        ]
        center_distance = min(matching_distances, default=math.inf)
        if abs(center_distance - LANE_CENTER_SPACING_M) > 0.3:
            denial = "adjacent_lane_center_spacing_invalid"
            return result()
        conflict_source = _sample_visual_conflict(
            lane_result, source_nodes, state, self.minimum_lane_confidence
        )
        conflict_target = _sample_visual_conflict(
            lane_result, target_nodes, state, self.minimum_lane_confidence
        )
        diagnostics.update(_map_comparison_diagnostics(
            lane_result, source_nodes, target_nodes, state
        ))
        diagnostics.update({
            "visual_source_max_delta_m": _visual_map_max_delta(
                lane_result, source_nodes, state, self.minimum_lane_confidence),
            "visual_target_max_delta_m": _visual_map_max_delta(
                lane_result, target_nodes, state, self.minimum_lane_confidence),
            "visual_conflict_source": conflict_source,
            "visual_conflict_target": conflict_target,
        })
        band_conflict = False
        if active_change:
            band_conflict, band_diagnostics = _execution_visual_band_conflict(
                lane_result, source_nodes, target_nodes, state,
                self.minimum_lane_confidence,
            )
            diagnostics.update(band_diagnostics)
        # Before execution vision must agree with the mapped source lane; the
        # source-only comparison below is deliberately unchanged for IDLE.
        # While the frozen manoeuvre crosses the boundary the question is
        # different: the ego-corridor head legitimately returns one corridor
        # spanning both lanes, so execution uses the phase-correct band test
        # in _execution_visual_band_conflict instead of a lane-centre match.
        # The denial is applied after the truth block so the observation still
        # carries the clearance the hold/exit policy needs.
        visual_conflict_source = bool(conflict_source)
        visual_conflict_target = bool(conflict_target)
        visual_conflict = bool(band_conflict if active_change else conflict_source)
        valid_geometry = True
        boundary_allowed = True

        if snapshot is None or not snapshot.coverage_valid:
            denial = (snapshot.reason if snapshot and snapshot.reason else "truth_coverage_missing")
            return result()
        if (snapshot.source != "webots_supervisor_world_truth"
                or snapshot.expected_actor_ids != self.expected_actor_ids
                or tuple(sorted(snapshot.actor_ids)) != self.expected_actor_ids):
            denial = "truth_actor_registry_mismatch"
            return result()
        if (not isinstance(snapshot.actors, (tuple, list))
                or any(not isinstance(actor.def_name, str) or not actor.def_name
                       for actor in snapshot.actors)):
            denial = "truth_actor_payload_mismatch"
            return result()
        observed_actor_ids = tuple(sorted(actor.def_name for actor in snapshot.actors))
        if (observed_actor_ids != self.expected_actor_ids
                or len(set(observed_actor_ids)) != len(observed_actor_ids)
                or any(not all(_finite_number(value) for value in
                               (actor.x_m, actor.y_m, actor.yaw_rad, actor.vx_mps, actor.vy_mps))
                       for actor in snapshot.actors)):
            denial = "truth_actor_payload_mismatch"
            return result()
        if not _finite_number(snapshot.timestamp_s):
            denial = "truth_timestamp_invalid"
            return result()
        age = float(now_s) - float(snapshot.timestamp_s)
        if age < -0.02 or age > MAX_TRUTH_AGE_S:
            denial = "truth_snapshot_stale"
            return result()
        front_coverage_valid = rear_coverage_valid = True
        observed_at = min(float(state_time), float(snapshot.timestamp_s))
        ego_s = target_s
        lane_half_width = lane_width / 2.0
        tangent = (math.cos(target_heading), math.sin(target_heading))
        speed = float(getattr(state, "speed_mps", math.nan))
        if not math.isfinite(speed) or speed < 0.0:
            denial = "vehicle_speed_invalid"
            return result()
        clearance = _lane_clearance(
            snapshot.actors, target_points, target_stations,
            target_lane.get("direction"), ego_s, tangent, lane_half_width, speed,
            lane_label="target",
        )
        if clearance["projection_failed"]:
            denial = "truth_actor_lane_projection_failed"
            return result()
        if clearance["ambiguous"]:
            denial = "target_lane_actor_assignment_ambiguous"
            return result()
        front_gap = clearance["front_gap_m"]
        rear_gap = clearance["rear_gap_m"]
        front_closing = clearance["front_closing_speed_mps"]
        rear_closing = clearance["rear_closing_speed_mps"]
        front_clear = clearance["front_clear"]
        rear_clear = clearance["rear_clear"]
        front_actor_diagnostic = clearance["front_actor"]
        rear_actor_diagnostic = clearance["rear_actor"]

        # Source-lane clearance for the abort/return branch. An ambiguous or
        # unprojectable source actor leaves the return coverage invalid, which
        # keeps return_is_safe() false instead of denying the whole observation.
        source_clearance = _lane_clearance(
            snapshot.actors, source_points, source_stations,
            source_lane.get("direction"), source_s,
            (math.cos(source_heading), math.sin(source_heading)),
            lane_half_width, speed, lane_label="source",
        )
        if not source_clearance["projection_failed"] and not source_clearance["ambiguous"]:
            source_front_gap = source_clearance["front_gap_m"]
            source_rear_gap = source_clearance["rear_gap_m"]
            source_front_closing = source_clearance["front_closing_speed_mps"]
            source_rear_closing = source_clearance["rear_closing_speed_mps"]
            source_front_clear = source_clearance["front_clear"]
            source_rear_clear = source_clearance["rear_clear"]
            source_front_coverage_valid = True
            source_rear_coverage_valid = True

        # Every non-visual check passed. The visual consistency gate is applied
        # last so the same observation still carries the target and source
        # clearance the hold/exit policy needs to classify the loss cause.
        geometry_internally_valid = True
        if visual_conflict:
            denial = "visual_map_conflict"
        return result()

