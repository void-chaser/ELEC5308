"""Junction phase policy: bounded visual -> connector -> visual handover.

The policy is a decision function, not a controller. Every cycle it receives the vehicle state,
the current visual lane result (from the planner's own validity/anchoring stage) and the visual
path already expressed in the vehicle frame, and it returns exactly one executed path, its
source, a speed cap and an optional stop request. The planner then smooths/resamples that path
and applies its normal speed rules; the controller runs once.

Phases and transitions (all distances are route arc length from the plan's start):

ROAD_LANE_KEEP
    Executes the visual centreline only. Enters JUNCTION_APPROACH when the ego is within
    APPROACH_START_M of the next locked connector entry.

JUNCTION_APPROACH
    Still visual. The speed profile decelerates to the connector's curvature speed at the
    handover point. When the ego reaches entry_station - HANDOVER_LEAD_M, a continuity check
    (lateral and heading against the locked connector) must pass before the map path is used.
    If it does not pass, vision continues until entry_station + HANDOVER_LATEST_M, after which
    the run fails safe into a bounded stop. A loss of vision before the handover point is a
    bounded stop, never an early map fallback.

JUNCTION_TRAVERSE
    Executes the locked connector (straight included) plus a bounded exit-lane continuation.
    Vision is ignored for lateral control even when its confidence is high. The connector
    identity and route epoch are re-checked every cycle; departing the connector by more than
    TRAVERSE_MAX_LATERAL_M, exceeding TRAVERSE_MAX_TIME_S or losing the identity is a failure
    stop. Ends at exit_station + EXIT_CONFIRM_M, so the whole body leaves the junction.

LANE_REACQUIRE
    Executes a bounded exit-lane continuation (at most REACQUIRE_MAX_DISTANCE_M past the exit
    station and REACQUIRE_MAX_TIME_S). Vision is handed back only after
    REACQUIRE_STABLE_FRAMES_MIN distinct new observations over REACQUIRE_STABLE_HOLD_S whose
    geometry agrees with the declared exit lane at the observed near/far points and in
    heading. A confident neighbouring, opposing or branch lane is rejected. Exceeding either
    bound is a bounded stop.

STOP
    A latched state. Either the operator requested STOP (emergency: target 0) or a phase bound
    failed (controlled stop along the last executed geometry). It is never cleared by a later
    request; a new run is required.

A route request with a higher epoch can replace the plan between junctions. The replacement is
refused when the current lane is not the new plan's start lane; a stale epoch, an unknown route
or a connector identity mismatch is refused and recorded.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from typing import Any

try:
    from . import junction_config
except ImportError:  # pragma: no cover - direct-import test path
    import junction_config

PHASE_ROAD_LANE_KEEP = "ROAD_LANE_KEEP"
PHASE_JUNCTION_APPROACH = "JUNCTION_APPROACH"
PHASE_JUNCTION_TRAVERSE = "JUNCTION_TRAVERSE"
PHASE_LANE_REACQUIRE = "LANE_REACQUIRE"
PHASE_STOP = "STOP"

#: Route-station window used by the per-cycle projection. The route may pass the
#: same junction or block twice; the window keeps progress monotonic while still
#: covering the fastest expected progress between two control cycles.
PROJECTION_BACK_M = 20.0
PROJECTION_AHEAD_M = 120.0

SOURCE_VISION = "ego_corridor"
SOURCE_CONNECTOR = "junction_connector"
SOURCE_EXIT_LANE = "junction_exit_lane"
SOURCE_NONE = "none"

STOP_OPERATOR = "operator_stop"
STOP_HANDOVER_FAILED = "handover_geometry_invalid"
STOP_VISION_BEFORE_HANDOVER = "vision_lost_before_handover"
STOP_DEPARTED_CONNECTOR = "departed_connector"
STOP_TRAVERSE_TIMEOUT = "traverse_timeout"
STOP_IDENTITY_MISMATCH = "connector_identity_mismatch"
STOP_REACQUIRE_TIMEOUT = "reacquire_timeout"
STOP_REACQUIRE_DISTANCE = "reacquire_distance"
STOP_STALE_GUIDANCE = "stale_guidance"
STOP_CONNECTOR_GEOMETRY = "connector_geometry_invalid"
STOP_EXIT_LANE_GEOMETRY = "exit_lane_geometry_invalid"
STOP_MERGE_WAIT_TIMEOUT = "merge_wait_timeout"
STOP_MERGE_OBSERVATION_UNAVAILABLE = "merge_observation_unavailable"
STOP_TRAVERSE_STALLED_UNKNOWN = "traverse_stalled_unknown"

#: Merge-yield condition for a generated connector.  The ego must not commit
#: while a tracked object occupies the sibling lane whose through movement
#: shares the exit.  The wait is bounded; it never extends a visual handover.
MERGE_LOOKAHEAD_M = 45.0
MERGE_LANE_HALF_M = 2.2
#: A lidar return counts as a vehicle in the sibling lane only inside the
#: vehicle body band around the lane centre.  A wider band would classify the
#: adjacent lane edge, a pole or a parked car at the shoulder as a merge
#: conflict.
MERGE_RETURN_HALF_M = 1.4
#: A merge conflict needs a *spatially related* cluster of in-lane returns.  One
#: point is not enough evidence either way: partial occlusion or a missing return
#: can leave a real vehicle with a single echo, so an isolated point is never
#: promoted to clear on the strength of its width.  It is reported and only
#: cleared by a NEW scan that does not contain it; if it persists at the same
#: place for several new scans it is treated as a real sparse obstruction.
MERGE_MIN_RETURN_POINTS = 2
#: Two returns belong to the same cluster when they are this close in the lane
#: frame (metres).  A vehicle body is contiguous, so a one-metre link is a
#: conservative spatial relation, not a count-only rule.
MERGE_CLUSTER_LINK_M = 0.75
#: An isolated return this close to the previous scan's isolated return is the
#: same physical point (metres).
MERGE_ISOLATED_MATCH_M = 0.75
#: Consecutive NEW scans with the same isolated point before it becomes a conflict.
MERGE_ISOLATED_CONFIRM_SCANS = 3
MERGE_WAIT_MAX_S = 8.0
#: A merge decision is valid only on a fresh observation that actually covers
#: the sibling lane.  The base sensor is a 180 deg forward lidar at 3.91 m
#: forward of the rear axle, so the covered sector is 5..45 m ahead; a missing
#: scan, a stale scan or a lane outside that sector is UNKNOWN, not clear.
MERGE_OBSERVATION_MAX_AGE_S = 0.35
MERGE_MIN_COVERAGE_FRACTION = 0.70
MERGE_MIN_COVERAGE_SAMPLES = 2
MERGE_UNKNOWN_MAX_S = 8.0
#: The merge gate is a commit decision.  It runs in the approach and only for
#: the first few metres of the traverse; after that the accepted in-path
#: obstacle rule owns the executed connector.  The sibling entry lane geometry
#: ends at the stop line, so a gate that demanded it 40 m into the junction
#: would be UNKNOWN for the wrong reason.
MERGE_COMMIT_DISTANCE_M = 38.0
#: A left exit selection commits near the exit lane mouth: once the ego is on
#: the chosen exit lane the shared-exit path is behind it, so continuing the
#: gate would demand geometry that no longer exists.
MERGE_LEFT_COMMIT_DISTANCE_M = 20.0
#: Stationary waits inside a connector.  Legal waits (fresh red, in-path
#: obstacle) get a cumulative 60 s; unknown stalls get 8 s.  Budgets are per
#: connector and are never reset by a short creep, so a slow crawl cannot
#: extend the traverse indefinitely.
TRAVERSE_STATIONARY_SPEED_MPS = 0.05
TRAVERSE_MOVING_SPEED_MPS = 1.0
TRAVERSE_LEGAL_WAIT_MAX_S = 60.0
TRAVERSE_UNKNOWN_WAIT_MAX_S = 8.0


class JunctionPolicyError(ValueError):
    """Raised when the policy is constructed or driven with inconsistent inputs."""


@dataclass(frozen=True)
class JunctionPathDecision:
    """One cycle's executed path and the reasons behind it."""

    path: tuple[tuple[float, float], ...]
    path_source: str
    speed_cap_mps: float | None
    stop: bool
    emergency: bool
    stop_reason: str | None
    phase: str
    diagnostics: dict[str, Any] = field(default_factory=dict)
    #: Bounded parking only: the executed path ends at the bay reference point,
    #: so the road stop margin (front bumper 2 m before the goal) must not be
    #: applied.  None keeps the accepted road/junction contract unchanged.
    terminal_stop_margin_m: float | None = None


def world_to_vehicle(state: Any,
                     points: tuple[tuple[float, float], ...]) -> tuple[tuple[float, float], ...]:
    """Express fixed world points in the current vehicle frame, dropping points behind it."""
    x0, y0 = float(state.position[0]), float(state.position[1])
    c, s = math.cos(float(state.heading_rad)), math.sin(float(state.heading_rad))
    local = []
    for x, y in points:
        dx, dy = x - x0, y - y0
        forward = c * dx + s * dy
        lateral = -s * dx + c * dy
        if forward >= -1e-6:
            local.append((forward, lateral))
    deduped: list[tuple[float, float]] = []
    for point in local:
        if deduped and math.hypot(point[0] - deduped[-1][0],
                                  point[1] - deduped[-1][1]) < 1e-3:
            continue
        deduped.append(point)
    return tuple(deduped)


def forward_length(path: tuple[tuple[float, float], ...]) -> float:
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in itertools.pairwise(path)))


def lateral_at_forward(path: tuple[tuple[float, float], ...], forward_m: float) -> float | None:
    """Linear interpolation of the path lateral coordinate at a forward distance."""
    if len(path) < 2:
        return None
    for (x0, y0), (x1, y1) in itertools.pairwise(path):
        if x0 <= forward_m <= x1 and x1 - x0 > 1e-9:
            return y0 + (forward_m - x0) * (y1 - y0) / (x1 - x0)
    return None


def heading_between(path: tuple[tuple[float, float], ...], start_m: float,
                    end_m: float) -> float | None:
    """Path direction between two forward stations."""
    near = lateral_at_forward(path, start_m)
    far = lateral_at_forward(path, end_m)
    if near is None or far is None:
        return None
    return math.atan2(far - near, end_m - start_m)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _project_world(points: tuple[tuple[float, float], ...], x: float,
                   y: float) -> tuple[float, float, float] | None:
    """Nearest point on a world polyline: (distance, signed lateral, segment heading)."""
    best: tuple[float, float, float] | None = None
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + t * dx, ay + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            lateral = (dx * (y - py) - dy * (x - px)) / math.sqrt(length_sq)
            best = (distance, lateral, math.atan2(dy, dx))
    return best


def _cut_lane_ahead(lane: tuple[tuple[float, float], ...], x: float, y: float,
                    max_ahead_m: float) -> tuple[tuple[float, float], ...]:
    """Lane points from the ego's projection forward, at most max_ahead_m of arc length."""
    if len(lane) < 2:
        return lane
    best: tuple[float, int, float, float] | None = None
    for index, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(lane)):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + t * dx, ay + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            best = (distance, index, px, py)
    if best is None:
        return lane
    _, index, px, py = best
    ahead: list[tuple[float, float]] = [(px, py)]
    travelled = 0.0
    cursor = (px, py)
    for point in lane[index + 1:]:
        travelled += math.hypot(point[0] - cursor[0], point[1] - cursor[1])
        if travelled > max_ahead_m:
            break
        ahead.append(point)
        cursor = point
    return tuple(ahead)


class JunctionDrivePolicy:
    """Stateful phase machine for one route epoch."""

    def __init__(
        self,
        plan: Any,
        lane_world: dict[str, tuple[tuple[float, float], ...]],
        *,
        suppress_vision_on_first_reacquire: bool = False,
        road_speed_cap_mps: float | None = junction_config.ROAD_SPEED_CAP_MPS,
    ) -> None:
        if plan is None or not getattr(plan, "segments", None):
            raise JunctionPolicyError("a junction plan with at least one connector is required")
        if road_speed_cap_mps is not None and (
            not isinstance(road_speed_cap_mps, (int, float))
            or isinstance(road_speed_cap_mps, bool)
            or not math.isfinite(float(road_speed_cap_mps))
            or float(road_speed_cap_mps) < 0.0
        ):
            raise JunctionPolicyError("road_speed_cap_mps must be None or non-negative")
        self.plan = plan
        self.lane_world = dict(lane_world)
        #: Extra ceiling applied by the route-end stop curve.  The frozen junction/road-only
        #: test modes keep the accepted 5 m/s cap.  The normal entry passes None, so far from
        #: the route end the curve is geometric and the planner's road limit (a recognised
        #: speed-limit sign, cruise or curvature) decides the target.  A value here only ever
        #: lowers the stop curve, never raises a target.
        self.road_speed_cap_mps = (None if road_speed_cap_mps is None
                                   else float(road_speed_cap_mps))
        for segment in plan.segments:
            for lane_id in (segment.entry_lane_id, segment.exit_lane_id):
                if lane_id not in self.lane_world:
                    raise JunctionPolicyError(f"lane geometry missing for {lane_id}")
        self.suppress_vision_on_first_reacquire = bool(suppress_vision_on_first_reacquire)
        self.phase = PHASE_ROAD_LANE_KEEP
        self.phase_started_s: float | None = None
        self.next_index = 0
        self.latched: Any = None
        self.stop_latched = False
        self.stop_emergency = False
        self.stop_reason: str | None = None
        self.stop_requested_at_s: float | None = None
        self.vision_suppressed = False
        self.stability_count = 0
        self.stability_started_s: float | None = None
        self.last_stable_observation: float | None = None
        self.handover: dict[str, Any] = {}
        self.failure: dict[str, Any] | None = None
        self.replacements: list[dict[str, Any]] = []
        self.rejections: list[dict[str, Any]] = []
        self.events: list[dict[str, Any]] = []
        self.last_diagnostics: dict[str, Any] = {}
        self.last_decision: JunctionPathDecision | None = None
        self.last_station: dict[str, Any] | None = None
        self._last_state: Any = None
        # Legal traffic waiting (a fresh red/yellow signal or a fresh in-path
        # obstacle). Only the driving-phase clock of APPROACH/TRAVERSE is paused;
        # the visual-reacquire bound is never extended this way.
        self.legal_wait_total_s = 0.0
        self.legal_wait_open = False
        self.legal_wait_last_reason: list[str] = []
        self.legal_wait_windows: list[dict[str, Any]] = []
        # Merge-yield condition: object detections come from the planner's
        # accepted perception cycle, never from a simulator truth channel.
        self._detections: tuple[Any, ...] = ()
        self._range_scan: Any = None
        #: Per-lane persistent isolated-return evidence, keyed by the merge lane id.
        self._merge_isolated: dict[str, dict[str, Any]] = {}
        self._observation_stamp: float | None = None
        self._observation_fresh = False
        self._legal_wait_last_cycle = False
        self._hold_reasons_last_cycle: tuple[str, ...] = ()
        self._clock_previous_s: float | None = None
        self._clock_delta_s: float = 0.0
        self.merge_wait_started_s: float | None = None
        self.merge_wait_total_s: float = 0.0
        self.merge_conflict_wait_s: float = 0.0
        self.merge_unknown_wait_s: float = 0.0
        self.merge_hold: dict[str, Any] | None = None
        self.merge_state: dict[str, Any] | None = None
        self.stationary_wait_started_s: float | None = None
        self.traverse_legal_wait_s: float = 0.0
        self.traverse_unknown_wait_s: float = 0.0
        self.traverse_merge_wait_s: float = 0.0

    def set_drive_context(self, *, detections, range_scan, stamp, is_fresh,
                          legal_wait: bool = False, hold_reasons=()) -> None:
        """Receive one accepted perception cycle for the junction decision.

        The merge gate is a three-state decision (clear / conflict / unknown).
        An empty detection tuple is only clear when a fresh scan demonstrably
        covers the sibling lane; a missing, stale or uncovered observation is
        unknown and must not be treated as clear.
        """
        self._detections = tuple(detections or ())
        self._range_scan = range_scan
        try:
            self._observation_stamp = None if stamp is None else float(stamp)
        except (TypeError, ValueError):
            self._observation_stamp = None
        self._observation_fresh = bool(is_fresh)
        self._legal_wait_last_cycle = bool(legal_wait)
        self._hold_reasons_last_cycle = tuple(str(reason) for reason in hold_reasons)

    def set_detections(self, detections) -> None:
        """Legacy helper: set detections without a scan (the merge gate is unknown)."""
        self._detections = tuple(detections or ())
        self._range_scan = None
        self._observation_stamp = None
        self._observation_fresh = False

    def _merge_lane_ids(self, segment: Any) -> tuple[str, ...]:
        conditions = getattr(segment, "conditions", None) or {}
        if not conditions.get("merge_yield"):
            return ()
        connectors = tuple(conditions.get("yield_connectors")
                           or conditions.get("same_approach_merge_connectors") or ())
        if connectors:
            return tuple("merge:" + identity for identity in connectors)
        return tuple(conditions.get("crossed_lanes")
                     or conditions.get("same_approach_merge_entry_lanes") or ())

    def _scan_covers_lane(self, local, scan) -> tuple[bool, float, str | None]:
        """Whether a fresh scan's beams cover the sibling lane sector."""
        if scan is None:
            return False, 0.0, "no_range_scan"
        ranges = getattr(scan, "ranges_m", ())
        if not ranges:
            return False, 0.0, "empty_range_scan"
        try:
            angles = scan.angles_rad()
            max_range = float(scan.max_range_m)
            mount_forward = float(scan.mount_forward_m)
            mount_left = float(scan.mount_left_m)
        except (AttributeError, TypeError, ValueError):
            return False, 0.0, "invalid_range_scan"
        limit = min(MERGE_LOOKAHEAD_M, max_range - 1.0)
        need = 0
        hit = 0
        forward = 6.0
        while forward <= limit:
            lateral = lateral_at_forward(local, forward)
            if lateral is not None:
                relative_forward = forward - mount_forward
                if relative_forward > 1.0:
                    near = math.atan2(lateral - MERGE_LANE_HALF_M - mount_left,
                                      relative_forward)
                    far = math.atan2(lateral + MERGE_LANE_HALF_M - mount_left,
                                     relative_forward)
                    low, high = sorted((near, far))
                    need += 1
                    if any(low - 1e-3 <= angle <= high + 1e-3 for angle in angles):
                        hit += 1
            forward += 2.0
        if need < MERGE_MIN_COVERAGE_SAMPLES:
            return False, 0.0, "merge_sector_too_short"
        fraction = hit / need
        if fraction < MERGE_MIN_COVERAGE_FRACTION:
            return False, fraction, "merge_sector_uncovered"
        return True, fraction, None

    def _scan_lane_returns(self, local, scan) -> list[dict[str, float]]:
        """Metric returns that lie inside the sibling lane band."""
        if scan is None:
            return []
        try:
            points = scan.points_vehicle_frame()
        except (AttributeError, TypeError, ValueError):
            return []
        hits = []
        for point in points:
            if point is None:
                continue
            forward, lateral = float(point[0]), float(point[1])
            if not (0.0 <= forward <= MERGE_LOOKAHEAD_M):
                continue
            lane_lateral = lateral_at_forward(local, forward)
            if lane_lateral is None:
                continue
            if abs(lateral - lane_lateral) <= MERGE_RETURN_HALF_M:
                hits.append({"forward_m": round(forward, 2),
                             "lateral_m": round(lateral, 2),
                             "lane_lateral_m": round(float(lane_lateral), 2)})
        return hits

    @staticmethod
    def _cluster_returns(returns: list[dict[str, float]]) -> list[list[dict[str, float]]]:
        """Group in-lane returns that are spatially related in the lane frame."""
        clusters: list[list[dict[str, float]]] = []
        for point in returns:
            for cluster in clusters:
                if any(
                        math.hypot(point["forward_m"] - other["forward_m"],
                                   point["lateral_m"] - other["lateral_m"])
                        <= MERGE_CLUSTER_LINK_M
                        for other in cluster):
                    cluster.append(point)
                    break
            else:
                clusters.append([point])
        return clusters

    def _isolated_return_decision(self, lane_id: str, returns, scan) -> dict[str, Any] | None:
        """Decide what one in-lane return (no cluster) means.

        A single point is not clear evidence: its physical width is unknown, and
        partial occlusion can leave a real vehicle with one echo.  It stays
        *unknown* until a NEW scan proves it absent; if the same point persists
        over several new scans it is a real sparse obstruction and conflicts.
        Reused scans add no evidence and do not reset the count.
        """
        if not hasattr(self, "_merge_isolated"):
            # Duck-typed callers (tests) may bypass __init__; the evidence map is
            # still safe to create lazily.
            self._merge_isolated = {}
        if not returns:
            self._merge_isolated.pop(lane_id, None)
            return None
        stamp = getattr(scan, "timestamp", None)
        state = self._merge_isolated.get(lane_id)
        if state is None:
            point = returns[0]
        else:
            point = min(
                returns,
                key=lambda item: math.hypot(item["forward_m"] - state["forward_m"],
                                            item["lateral_m"] - state["lateral_m"]))
        new_scan = state is None or stamp != state.get("stamp")
        if new_scan:
            if (state is not None
                    and math.hypot(point["forward_m"] - state["forward_m"],
                                   point["lateral_m"] - state["lateral_m"])
                    <= MERGE_ISOLATED_MATCH_M):
                count = int(state["count"]) + 1
            else:
                count = 1
            state = {"stamp": stamp, "forward_m": point["forward_m"],
                     "lateral_m": point["lateral_m"], "count": count}
            self._merge_isolated[lane_id] = state
        count = int(state["count"])
        if count >= MERGE_ISOLATED_CONFIRM_SCANS:
            return {"state": "conflict", "reason": "isolated_return_persistent",
                    "lane_id": lane_id, "isolated_returns": [point],
                    "new_scans": count}
        return {"state": "unknown", "reason": "isolated_return_unconfirmed",
                "lane_id": lane_id, "isolated_returns": [point],
                "new_scans": count}

    def _scan_covers_points(self, points, scan) -> tuple[bool, float, str | None]:
        """Whether the scan beams cover a general (not necessarily lane-aligned) path."""
        if scan is None:
            return False, 0.0, "no_range_scan"
        try:
            angles = scan.angles_rad()
            mount_forward = float(scan.mount_forward_m)
            mount_left = float(scan.mount_left_m)
            max_range = float(scan.max_range_m)
        except (AttributeError, TypeError, ValueError):
            return False, 0.0, "invalid_range_scan"
        need = hit = 0
        for forward, lateral in points[::2]:
            if forward < 6.0 or forward > min(MERGE_LOOKAHEAD_M, max_range - 1.0):
                continue
            relative_forward = forward - mount_forward
            if relative_forward <= 1.0:
                continue
            angle = math.atan2(lateral - mount_left, relative_forward)
            need += 1
            if any(abs(beam - angle) <= 0.035 for beam in angles):
                hit += 1
        if need < MERGE_MIN_COVERAGE_SAMPLES:
            return False, 0.0, "merge_sector_too_short"
        fraction = hit / need
        if fraction < MERGE_MIN_COVERAGE_FRACTION:
            return False, fraction, "merge_sector_uncovered"
        return True, fraction, None

    def _returns_near_points(self, points, scan) -> list[dict[str, float]]:
        if scan is None:
            return []
        try:
            scan_points = scan.points_vehicle_frame()
        except (AttributeError, TypeError, ValueError):
            return []
        hits = []
        for item in scan_points:
            if item is None:
                continue
            forward, lateral = float(item[0]), float(item[1])
            if not (0.0 <= forward <= MERGE_LOOKAHEAD_M):
                continue
            for path_forward, path_lateral in points:
                if math.hypot(forward - path_forward, lateral - path_lateral) <= 2.0:
                    hits.append({"forward_m": round(forward, 2),
                                 "lateral_m": round(lateral, 2)})
                    break
        return hits

    def _merge_state_points(self, state: Any, lane_ids: tuple[str, ...],
                            coverage: list[dict[str, Any]]) -> dict[str, Any]:
        """Merge gate for a left exit selection with a cross-direction shared exit."""
        for lane_id in lane_ids:
            world = self.lane_world.get(lane_id)
            if not world or len(world) < 2:
                return {"state": "unknown", "reason": "lane_geometry_missing",
                        "lane_id": lane_id}
            local = world_to_vehicle(state, world)
            if len(local) < 2:
                return {"state": "unknown", "reason": "lane_not_projectable",
                        "lane_id": lane_id}
            covered, fraction, reason = self._scan_covers_points(local, self._range_scan)
            coverage.append({"lane_id": lane_id, "fraction": round(fraction, 3),
                             "covered": covered, "reason": reason})
            if not covered:
                return {"state": "unknown", "reason": reason or "merge_sector_uncovered",
                        "lane_id": lane_id, "coverage": coverage}
            returns = self._returns_near_points(local, self._range_scan)
            if any(len(cluster) >= MERGE_MIN_RETURN_POINTS
                   for cluster in self._cluster_returns(returns)):
                return {"state": "conflict", "reason": "range_return_on_merge_path",
                        "lane_id": lane_id, "range_returns": returns[:5],
                        "coverage": coverage}
            isolated_decision = self._isolated_return_decision(
                lane_id, returns, self._range_scan)
            if (isolated_decision is not None
                    and isolated_decision["state"] == "conflict"):
                return {**isolated_decision, "coverage": coverage}
            isolated_returns = returns
            unlocated = []
            for detection in self._detections:
                distance = getattr(detection, "distance_m", None)
                bounds = getattr(detection, "lateral_bounds_m", None)
                if distance is None or bounds is None:
                    unlocated.append({
                        "class_name": getattr(detection, "class_name", None),
                        "observed_at": getattr(detection, "observed_at", None),
                    })
                    continue
                try:
                    distance = float(distance)
                    bounds = (float(bounds[0]), float(bounds[1]))
                except (TypeError, ValueError):
                    return {"state": "unknown", "reason": "detection_without_geometry",
                            "lane_id": lane_id, "coverage": coverage}
                if not math.isfinite(distance) or not (0.0 <= distance <= MERGE_LOOKAHEAD_M):
                    continue
                detection_point = (distance, (bounds[0] + bounds[1]) / 2.0)
                nearest = min(math.hypot(detection_point[0] - point[0],
                                         detection_point[1] - point[1])
                              for point in local)
                if nearest <= 2.5:
                    return {"state": "conflict", "lane_id": lane_id,
                            "distance_m": round(distance, 2),
                            "detection_lateral_bounds_m": [round(bounds[0], 2),
                                                           round(bounds[1], 2)],
                            "path_distance_m": round(nearest, 2),
                            "class_name": getattr(detection, "class_name", None),
                            "coverage": coverage}
            if isolated_decision is not None:
                return {**isolated_decision, "coverage": coverage,
                        "unlocated_detections": unlocated}
        return {"state": "clear", "lane_ids": list(lane_ids),
                "coverage": coverage,
                "unlocated_detections": unlocated,
                "isolated_returns": isolated_returns}

    def _merge_state(self, state: Any, segment: Any) -> dict[str, Any]:
        """Three-state merge decision: not_required / clear / conflict / unknown."""
        lane_ids = self._merge_lane_ids(segment)
        if not lane_ids:
            return {"state": "not_required"}
        stamp = self._observation_stamp
        now = float(getattr(state, "timestamp", 0.0))
        if stamp is None or not math.isfinite(stamp):
            return {"state": "unknown", "reason": "observation_stamp_missing",
                    "stamp": stamp, "stored_stamp": self._observation_stamp,
                    "now": now, "lane_ids": list(lane_ids)}
        age = now - stamp
        if age < -0.05 or age > MERGE_OBSERVATION_MAX_AGE_S:
            return {"state": "unknown", "reason": "observation_stale",
                    "age_s": round(age, 3), "lane_ids": list(lane_ids)}
        scan_stamp = getattr(self._range_scan, "timestamp", None)
        if scan_stamp is not None:
            try:
                scan_age = now - float(scan_stamp)
            except (TypeError, ValueError):
                scan_age = math.inf
            if scan_age < -0.05 or scan_age > MERGE_OBSERVATION_MAX_AGE_S:
                return {"state": "unknown", "reason": "range_scan_stale",
                        "scan_age_s": round(scan_age, 3),
                        "lane_ids": list(lane_ids)}
        coverage = []
        conditions = getattr(segment, "conditions", None) or {}
        if conditions.get("left_exit_selection"):
            return self._merge_state_points(state, lane_ids, coverage)
        for lane_id in lane_ids:
            world = self.lane_world.get(lane_id)
            if not world or len(world) < 2:
                return {"state": "unknown", "reason": "lane_geometry_missing",
                        "lane_id": lane_id}
            local = world_to_vehicle(state, world)
            if len(local) < 2:
                return {"state": "unknown", "reason": "lane_not_projectable",
                        "lane_id": lane_id}
            covered, fraction, reason = self._scan_covers_lane(local, self._range_scan)
            coverage.append({"lane_id": lane_id, "fraction": round(fraction, 3),
                             "covered": covered, "reason": reason})
            if not covered:
                return {"state": "unknown", "reason": reason or "merge_sector_uncovered",
                        "lane_id": lane_id, "coverage": coverage}
            returns = self._scan_lane_returns(local, self._range_scan)
            if any(len(cluster) >= MERGE_MIN_RETURN_POINTS
                   for cluster in self._cluster_returns(returns)):
                return {"state": "conflict", "reason": "range_return_in_lane",
                        "lane_id": lane_id, "range_returns": returns[:5],
                        "coverage": coverage}
            isolated_decision = self._isolated_return_decision(
                lane_id, returns, self._range_scan)
            if (isolated_decision is not None
                    and isolated_decision["state"] == "conflict"):
                return {**isolated_decision, "coverage": coverage}
            isolated_returns = returns
            unlocated = []
            for detection in self._detections:
                observed_at = getattr(detection, "observed_at", None)
                if observed_at is not None:
                    try:
                        detection_age = now - float(observed_at)
                    except (TypeError, ValueError):
                        detection_age = math.inf
                    if detection_age < -0.05 or detection_age > MERGE_OBSERVATION_MAX_AGE_S:
                        return {"state": "unknown", "reason": "detection_stale",
                                "detection_age_s": round(detection_age, 3),
                                "lane_id": lane_id, "coverage": coverage}
                distance = getattr(detection, "distance_m", None)
                bounds = getattr(detection, "lateral_bounds_m", None)
                if distance is None or bounds is None:
                    # The camera detection has no metric geometry.  The lidar
                    # return check above is the metric observation for this
                    # sector; a covered, return-free sector is therefore clear,
                    # and the unlocated camera box is reported, not silently
                    # promoted to a conflict it cannot localise.
                    unlocated.append({
                        "class_name": getattr(detection, "class_name", None),
                        "observed_at": getattr(detection, "observed_at", None),
                    })
                    continue
                try:
                    distance = float(distance)
                    bounds = (float(bounds[0]), float(bounds[1]))
                except (TypeError, ValueError):
                    return {"state": "unknown", "reason": "detection_without_geometry",
                            "lane_id": lane_id, "coverage": coverage}
                if not math.isfinite(distance) or not (0.0 <= distance <= MERGE_LOOKAHEAD_M):
                    continue
                lane_lateral = lateral_at_forward(local, distance)
                if lane_lateral is None:
                    return {"state": "unknown", "reason": "lane_not_projectable",
                            "lane_id": lane_id, "coverage": coverage}
                if (bounds[1] >= lane_lateral - MERGE_LANE_HALF_M
                        and bounds[0] <= lane_lateral + MERGE_LANE_HALF_M):
                    return {"state": "conflict", "lane_id": lane_id,
                            "distance_m": round(distance, 2),
                            "lane_lateral_m": round(float(lane_lateral), 2),
                            "detection_lateral_bounds_m": [round(bounds[0], 2),
                                                           round(bounds[1], 2)],
                            "class_name": getattr(detection, "class_name", None),
                            "coverage": coverage}
            if isolated_decision is not None:
                return {**isolated_decision, "coverage": coverage,
                        "unlocated_detections": unlocated,
                        "observation_age_s": round(age, 3)}
        return {"state": "clear", "lane_ids": list(lane_ids),
                "coverage": coverage,
                "unlocated_detections": unlocated,
                "isolated_returns": isolated_returns,
                "observation_age_s": round(age, 3)}

    def _merge_conflict(self, state: Any, segment: Any) -> dict[str, Any] | None:
        """Compatibility helper: return the decision only when it is a conflict."""
        decision = self._merge_state(state, segment)
        return decision if decision.get("state") == "conflict" else None

    def _merge_hold_decision(self, now, station, lane_id, region, calibration,
                             state, segment, decision, *, path, source,
                             speed_cap, extra=None) -> JunctionPathDecision:
        if self.merge_wait_started_s is None:
            self.merge_wait_started_s = now
            self._record("merge_yield_started", now_s=now,
                         connector_id=segment.connector_id, **decision)
        self.merge_wait_total_s += self._clock_delta_s
        is_unknown = decision.get("state") == "unknown"
        if is_unknown:
            self.merge_unknown_wait_s += self._clock_delta_s
            waited = self.merge_unknown_wait_s
            limit = MERGE_UNKNOWN_MAX_S
        else:
            self.merge_conflict_wait_s += self._clock_delta_s
            waited = self.merge_conflict_wait_s
            limit = MERGE_WAIT_MAX_S
        if waited > limit:
            reason = (STOP_MERGE_OBSERVATION_UNAVAILABLE if is_unknown
                      else STOP_MERGE_WAIT_TIMEOUT)
            return self._fail(now, station, lane_id, region, calibration, state,
                              reason, path,
                              detail={"merge_hold": decision,
                                      "waited_s": waited,
                                      "merge_wait_total_s": self.merge_wait_total_s})
        if self.phase_started_s is not None and self._clock_delta_s > 0.0:
            self.phase_started_s += self._clock_delta_s
        self.merge_hold = decision
        payload = {"merge_hold": decision}
        payload.update(extra or {})
        return self._finish(now, station, lane_id, region, calibration,
                            path=path, source=source, speed_cap=speed_cap,
                            stop=True, emergency=False,
                            stop_reason=("merge_observation_unavailable" if is_unknown
                                         else "merge_yield"),
                            extra=payload)

    # -- legal traffic waiting -----------------------------------------------------

    def note_legal_wait(self, *, held: bool, dt_s: float,
                        reasons: list[str] | tuple[str, ...] = (),
                        now_s: float | None = None) -> None:
        """Pause the driving-phase clock while a *legal* traffic constraint holds.

        A red light, an in-path obstacle or a confirmed stop sign can hold the
        vehicle for longer than the connector's declared execution budget. That
        wait is not a connector failure, so the phase start is shifted forward by
        the held interval. The paused phases are exactly JUNCTION_APPROACH and
        JUNCTION_TRAVERSE:

        * APPROACH has no deadline today, so the shift is a no-op there;
        * TRAVERSE would otherwise latch "traverse_timeout" after 20 s.

        LANE_REACQUIRE and STOP are deliberately NOT paused. A visual handover
        that cannot be completed must still fail at its declared bound, and a
        stop must stay latched; waiting may never extend a visual-failure
        handover. A stale perception or a vision failure is not a legal wait, so
        the caller passes held=False for those and the clock keeps running.

        The latched connector, exit lane and route epoch are untouched, so the
        original action continues after release.
        """
        dt = float(dt_s)
        if not math.isfinite(dt) or dt <= 0.0:
            return
        paused = self.phase in (PHASE_JUNCTION_APPROACH, PHASE_JUNCTION_TRAVERSE)
        if not (held and paused):
            if self.legal_wait_open:
                self._close_legal_wait(now_s)
            return
        if self.phase_started_s is None:
            return
        self.phase_started_s += dt
        self.legal_wait_total_s += dt
        self.legal_wait_last_reason = [str(reason) for reason in reasons]
        if not self.legal_wait_open:
            self.legal_wait_open = True
            window = {
                "phase": self.phase,
                "started_at_s": now_s,
                "reasons": list(self.legal_wait_last_reason),
            }
            self.legal_wait_windows.append(window)
            self._record("legal_wait_started", **window)
        elif reasons:
            current = self.legal_wait_windows[-1] if self.legal_wait_windows else None
            if current is not None:
                current["reasons"] = sorted(
                    set(current.get("reasons", [])) | {str(reason) for reason in reasons})

    def _close_legal_wait(self, now_s: float | None) -> None:
        self.legal_wait_open = False
        if self.legal_wait_windows:
            self.legal_wait_windows[-1]["ended_at_s"] = now_s
        self._record("legal_wait_ended", now_s=now_s,
                     total_s=round(self.legal_wait_total_s, 4),
                     phase=self.phase)

    # -- operator / route requests -------------------------------------------------

    def request_stop(self, reason: str, *, now_s: float | None = None,
                     emergency: bool = True) -> None:
        """Latch STOP. It is never cleared by a later navigate request."""
        if self.stop_latched:
            return
        self.stop_latched = True
        self.stop_emergency = bool(emergency)
        self.stop_reason = str(reason)
        self.stop_requested_at_s = now_s
        self.phase = PHASE_STOP
        self._record("stop_requested", now_s=now_s, reason=self.stop_reason,
                     emergency=bool(emergency))

    def suppress_vision(self) -> None:
        """Test hook: make the visual lane unavailable from the next cycle (default off)."""
        self.vision_suppressed = True

    def replace_plan(self, new_plan: Any, *, now_s: float | None = None) -> bool:
        """Replace the route with a higher-epoch plan if the vehicle is on its start lane.

        Returns True when the new plan is active. Every refusal is recorded and leaves the
        current plan untouched, so the executed path never jumps to a different connector.
        """
        if self.stop_latched:
            return self._refuse_replacement("stopped", new_plan)
        if new_plan is None:
            return self._refuse_replacement("missing_plan", new_plan)
        if new_plan.route_epoch <= self.plan.route_epoch:
            return self._refuse_replacement("stale_route_epoch", new_plan)
        lane_id, _region = self.expected_lane_for_state()
        if new_plan.start_lane_id != lane_id:
            return self._refuse_replacement("start_lane_mismatch", new_plan)
        station = self.last_station["station_m"] if self.last_station else 0.0
        if station >= new_plan.goal_station_m - junction_config.FRONT_EXTENT_M:
            return self._refuse_replacement("past_new_goal", new_plan)
        old = self.plan
        self.plan = new_plan
        self.next_index = next(
            (index for index, segment in enumerate(new_plan.segments)
             if segment.exit_station_m > station),
            len(new_plan.segments),
        )
        self.latched = None
        self.phase = PHASE_ROAD_LANE_KEEP
        self.phase_started_s = now_s
        self._reset_stability()
        self.handover = {}
        self.failure = None
        self.replacements.append({
            "at_s": now_s,
            "from_epoch": old.route_epoch,
            "to_epoch": new_plan.route_epoch,
            "from_route": old.route_id,
            "to_route": new_plan.route_id,
            "station_m": station,
        })
        self._record("route_replaced", **self.replacements[-1])
        return True

    def _refuse_replacement(self, reason: str, new_plan: Any) -> bool:
        record = {
            "reason": reason,
            "current_epoch": getattr(self.plan, "route_epoch", None),
            "requested_epoch": getattr(new_plan, "route_epoch", None),
            "current_route": getattr(self.plan, "route_id", None),
            "requested_route": getattr(new_plan, "route_id", None),
        }
        self.rejections.append(record)
        self._record("route_request_rejected", **record)
        return False

    # -- lane / calibration helpers ------------------------------------------------

    def expected_lane_for_state(self) -> tuple[str, str]:
        """Lane the route expects at the last projected station, and the region name."""
        segments = self.plan.segments
        if self.last_station is None:
            return segments[0].entry_lane_id, "entry"
        station = float(self.last_station["station_m"])
        for index, segment in enumerate(segments):
            if station < segment.entry_station_m:
                return segment.entry_lane_id, "entry"
            if station <= segment.exit_station_m:
                return segment.exit_lane_id, "connector"
            next_entry = (segments[index + 1].entry_station_m
                          if index + 1 < len(segments) else math.inf)
            if station < next_entry:
                return segment.exit_lane_id, "exit"
        return segments[-1].exit_lane_id, "exit"

    def calibration_profile_for_state(self) -> Any:
        lane_id, _region = self.expected_lane_for_state()
        return junction_config.calibration_for_lane(lane_id)

    # -- main decision -------------------------------------------------------------

    def update(
        self,
        *,
        vehicle_state: Any,
        lane: Any,
        vision_path: tuple[tuple[float, float], ...],
        vision_valid: bool,
        vision_reason: str,
        observation_stamp: float,
    ) -> JunctionPathDecision:
        now = float(vehicle_state.timestamp)
        previous_clock = self._clock_previous_s
        self._clock_previous_s = now
        self._clock_delta_s = (0.0 if previous_clock is None
                               else max(0.0, now - previous_clock))
        self._last_state = vehicle_state
        station = self._project(vehicle_state)
        self.last_station = station
        lane_id, region = self.expected_lane_for_state()
        calibration = junction_config.calibration_for_lane(lane_id)

        if self.stop_latched:
            return self._stop_decision(now, station, lane_id, region, calibration,
                                       vision_path, vision_valid)

        if (self.phase == PHASE_ROAD_LANE_KEEP
                and self.next_index < len(self.plan.segments)
                and station["station_m"] >= (
                    self.plan.segments[self.next_index].entry_station_m
                    - junction_config.APPROACH_START_M)):
            self._enter_approach(now)

        if self.phase == PHASE_JUNCTION_APPROACH:
            return self._approach(now, station, lane_id, region, calibration, vehicle_state,
                                  vision_path, vision_valid, vision_reason)
        if self.phase == PHASE_JUNCTION_TRAVERSE:
            return self._traverse(now, station, lane_id, region, calibration, vehicle_state,
                                  vision_path, vision_valid)
        if self.phase == PHASE_LANE_REACQUIRE:
            return self._reacquire(now, station, lane_id, region, calibration, vehicle_state,
                                   vision_path, vision_valid, vision_reason,
                                   observation_stamp)
        return self._road_keep(now, station, lane_id, region, calibration, vehicle_state,
                               vision_path, vision_valid)

    def _stop_decision(self, now, station, lane_id, region, calibration, vision_path,
                       vision_valid) -> JunctionPathDecision:
        path: tuple[tuple[float, float], ...] = ()
        source = SOURCE_NONE
        # A junction failure continues on the locked map geometry, never on a visual lane that
        # may be the wrong one. An operator STOP is an emergency stop and needs no path.
        if not self.stop_emergency and self.latched is not None and self._last_state is not None:
            path = self._map_path(self.latched, self._last_state, mode="reacquire")
            source = SOURCE_EXIT_LANE
        elif self.stop_emergency and vision_valid:
            path = tuple(vision_path)
            source = SOURCE_VISION
        if len(path) >= 2 and source == SOURCE_NONE:
            source = SOURCE_EXIT_LANE
        return self._finish(
            now, station, lane_id, region, calibration,
            path=path, source=source,
            speed_cap=0.0 if self.stop_emergency else None,
            stop=True, emergency=self.stop_emergency,
            stop_reason=self.stop_reason,
            extra={"failure": self.failure},
        )

    def _road_keep(self, now, station, lane_id, region, calibration, state, vision_path,
                   vision_valid) -> JunctionPathDecision:
        if vision_valid:
            return self._finish(now, station, lane_id, region, calibration,
                                path=vision_path, source=SOURCE_VISION,
                                speed_cap=None, stop=False, emergency=False, stop_reason=None)
        # Ordinary-road vision loss: the planner's own bounded stop along the last valid visual
        # geometry decides path and target. Never map-follow on the open road.
        return self._finish(now, station, lane_id, region, calibration,
                            path=(), source=SOURCE_NONE, speed_cap=None, stop=False,
                            emergency=False, stop_reason="vision_unavailable")

    def _approach(self, now, station, lane_id, region, calibration, state, vision_path,
                  vision_valid, vision_reason) -> JunctionPathDecision:
        segment = self.latched
        if segment is None or segment is not self.plan.segments[self.next_index]:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_STALE_GUIDANCE, vision_path)
        merge = self._merge_state(state, segment)
        self.merge_state = merge
        if merge.get("state") in ("conflict", "unknown") and station["station_m"] >= (
                segment.entry_station_m - 30.0):
            return self._merge_hold_decision(
                now, station, lane_id, region, calibration, state, segment, merge,
                path=vision_path, source=SOURCE_VISION, speed_cap=0.0)
        self.merge_wait_started_s = None
        self.merge_hold = None
        distance_to_handover = (segment.entry_station_m
                                - junction_config.HANDOVER_LEAD_M - station["station_m"])
        speed_cap = junction_config.approach_speed_cap_mps(
            distance_to_handover, segment.speed_cap_mps)
        at_handover = station["station_m"] >= (
            segment.entry_station_m - junction_config.HANDOVER_LEAD_M)
        # The map path may start inside a bounded window before the connector entry, but only
        # on the declared station boundary or when the visual lane has expired. A route
        # preview that merely contains a turn never moves this boundary.
        vision_expired = not vision_valid and station["station_m"] >= (
            segment.entry_station_m - junction_config.APPROACH_START_M)
        if not at_handover and not vision_expired:
            return self._finish(now, station, lane_id, region, calibration,
                                path=vision_path, source=SOURCE_VISION, speed_cap=speed_cap,
                                stop=False, emergency=False, stop_reason=None)
        lateral, heading = self._join_alignment(state, segment)
        aligned = (abs(lateral) <= junction_config.HANDOVER_MAX_LATERAL_M
                   and abs(heading) <= math.radians(
                       junction_config.HANDOVER_MAX_HEADING_DEG))
        if aligned:
            trigger = "station_boundary" if at_handover else "vision_expired_in_approach"
            self._enter_traverse(now, lateral, heading, vision_valid, vision_reason, trigger)
            return self._traverse(now, station, lane_id, region, calibration, state,
                                  vision_path, vision_valid)
        if station["station_m"] > (segment.entry_station_m
                                   + junction_config.HANDOVER_LATEST_M):
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_HANDOVER_FAILED, vision_path,
                              detail={"lateral_m": lateral,
                                      "heading_deg": math.degrees(heading)})
        if not vision_valid:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_VISION_BEFORE_HANDOVER, vision_path)
        return self._finish(now, station, lane_id, region, calibration,
                            path=vision_path, source=SOURCE_VISION, speed_cap=speed_cap,
                            stop=False, emergency=False, stop_reason=None)

    def _traverse(self, now, station, lane_id, region, calibration, state, vision_path,
                  vision_valid) -> JunctionPathDecision:
        segment = self.latched
        planned = (self.plan.segments[self.next_index]
                   if self.next_index < len(self.plan.segments) else None)
        if (segment is None or planned is None
                or segment.connector_id != planned.connector_id
                or segment.route_epoch != self.plan.route_epoch):
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_IDENTITY_MISMATCH, vision_path, detail={
                                  "latched": getattr(segment, "connector_id", None),
                                  "planned": getattr(planned, "connector_id", None),
                                  "latched_epoch": getattr(segment, "route_epoch", None),
                                  "plan_epoch": self.plan.route_epoch,
                              })
        # A confirmed legal wait (red light, in-path obstacle) and a merge
        # yield pause the traverse clock, but the budgets are cumulative per
        # connector and are never reset by a short creep.  An unexplained stop
        # is not a legal wait and gets a much shorter bound.
        speed = float(getattr(state, "speed_mps", 0.0))
        conditions = getattr(segment, "conditions", None) or {}
        commit_distance = (MERGE_LEFT_COMMIT_DISTANCE_M
                           if conditions.get("left_exit_selection")
                           else MERGE_COMMIT_DISTANCE_M)
        if station["station_m"] <= segment.entry_station_m + commit_distance:
            merge = self._merge_state(state, segment)
        else:
            merge = {"state": "not_required",
                     "reason": "past_merge_commit_distance"}
        self.merge_state = merge
        if merge.get("state") in ("conflict", "unknown"):
            return self._merge_hold_decision(
                now, station, lane_id, region, calibration, state, segment, merge,
                path=self._map_path(segment, state, mode="traverse"),
                source=SOURCE_CONNECTOR, speed_cap=0.0,
                extra={"connector_lateral_m": None})
        self.merge_wait_started_s = None
        self.merge_hold = None
        if speed <= TRAVERSE_STATIONARY_SPEED_MPS:
            if self.stationary_wait_started_s is None:
                self.stationary_wait_started_s = now
                self._record("traverse_stationary_wait_started", now_s=now,
                             connector_id=segment.connector_id)
            reasons = set(self._hold_reasons_last_cycle)
            legal = bool(self._legal_wait_last_cycle) or bool(
                reasons & {"traffic_light", "obstacle", "stop_sign"})
            if legal:
                self.traverse_legal_wait_s += self._clock_delta_s
                # note_legal_wait() performs the clock shift for a confirmed
                # legal hold; do not shift a second time here.
                if self.traverse_legal_wait_s > TRAVERSE_LEGAL_WAIT_MAX_S:
                    return self._fail(
                        now, station, lane_id, region, calibration, state,
                        STOP_TRAVERSE_TIMEOUT, vision_path,
                        detail={"legal_wait_s": self.traverse_legal_wait_s,
                                "speed_mps": speed,
                                "hold_reasons": sorted(reasons)})
            else:
                self.traverse_unknown_wait_s += self._clock_delta_s
                if self.phase_started_s is not None and self._clock_delta_s > 0.0:
                    self.phase_started_s += self._clock_delta_s
                if self.traverse_unknown_wait_s > TRAVERSE_UNKNOWN_WAIT_MAX_S:
                    return self._fail(
                        now, station, lane_id, region, calibration, state,
                        STOP_TRAVERSE_STALLED_UNKNOWN, vision_path,
                        detail={"unknown_wait_s": self.traverse_unknown_wait_s,
                                "speed_mps": speed,
                                "hold_reasons": sorted(reasons)})
        else:
            self.stationary_wait_started_s = None
        elapsed = now - (self.phase_started_s if self.phase_started_s is not None else now)
        projected = _project_world(segment.connector_world,
                                   float(state.position[0]), float(state.position[1]))
        lateral = projected[1] if projected is not None else math.inf
        if elapsed > junction_config.TRAVERSE_MAX_TIME_S:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_TRAVERSE_TIMEOUT, vision_path,
                              detail={"elapsed_s": elapsed})
        if abs(lateral) > junction_config.TRAVERSE_MAX_LATERAL_M:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_DEPARTED_CONNECTOR, vision_path,
                              detail={"lateral_m": lateral})
        if station["station_m"] >= segment.exit_station_m + junction_config.EXIT_CONFIRM_M:
            self._enter_reacquire(now, state)
            return self._reacquire(now, station, lane_id, region, calibration, state,
                                   vision_path, vision_valid, "reacquire_started",
                                   now)
        path = self._map_path(segment, state, mode="traverse")
        if len(path) < 2 or forward_length(path) < junction_config.VISION_MIN_FORWARD_M:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_CONNECTOR_GEOMETRY, vision_path)
        return self._finish(now, station, lane_id, region, calibration,
                            path=path, source=SOURCE_CONNECTOR,
                            speed_cap=segment.speed_cap_mps, stop=False,
                            emergency=False, stop_reason=None,
                            extra={"connector_lateral_m": lateral,
                                   "traverse_elapsed_s": elapsed})

    def _reacquire(self, now, station, lane_id, region, calibration, state, vision_path,
                   vision_valid, vision_reason, observation_stamp) -> JunctionPathDecision:
        segment = self.latched
        if segment is None:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_STALE_GUIDANCE, vision_path)
        elapsed = now - (self.phase_started_s if self.phase_started_s is not None else now)
        distance_past = station["station_m"] - segment.exit_station_m
        if elapsed > junction_config.REACQUIRE_MAX_TIME_S:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_REACQUIRE_TIMEOUT, vision_path,
                              detail={"elapsed_s": elapsed})
        if distance_past > junction_config.REACQUIRE_MAX_DISTANCE_M:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_REACQUIRE_DISTANCE, vision_path,
                              detail={"distance_past_m": distance_past})
        alignment = self._vision_matches_exit_lane(state, segment, vision_path, vision_valid)
        stable = self._update_stability(
            now, vision_valid, alignment["accepted"], observation_stamp)
        if stable:
            completed = segment.connector_id
            self._complete_reacquire(now)
            return self._finish(now, station, lane_id, region, calibration,
                                path=vision_path, source=SOURCE_VISION, speed_cap=None,
                                stop=False, emergency=False, stop_reason=None,
                                extra={"reacquire": alignment,
                                       "completed_connector_id": completed})
        path = self._map_path(segment, state, mode="reacquire")
        if len(path) < 2:
            return self._fail(now, station, lane_id, region, calibration, state,
                              STOP_EXIT_LANE_GEOMETRY, vision_path,
                              detail={"alignment": alignment})
        return self._finish(now, station, lane_id, region, calibration,
                            path=path, source=SOURCE_EXIT_LANE,
                            speed_cap=junction_config.REACQUIRE_SPEED_CAP_MPS,
                            stop=False, emergency=False, stop_reason=None,
                            extra={"reacquire": alignment,
                                   "reacquire_elapsed_s": elapsed,
                                   "reacquire_distance_past_m": distance_past,
                                   "completed_connector_id": None})

    # -- transitions ---------------------------------------------------------------

    def _enter_approach(self, now: float | None) -> None:
        self.phase = PHASE_JUNCTION_APPROACH
        self.phase_started_s = now
        self.merge_wait_started_s = None
        self.merge_wait_total_s = 0.0
        self.merge_conflict_wait_s = 0.0
        self.merge_unknown_wait_s = 0.0
        self.merge_hold = None
        self.latched = self.plan.segments[self.next_index]
        self._reset_stability()
        self._record("approach_entered", now_s=now,
                     junction_id=self.latched.junction_id,
                     connector_id=self.latched.connector_id,
                     action=self.latched.action,
                     entry_station_m=self.latched.entry_station_m,
                     route_epoch=self.plan.route_epoch)

    def _enter_traverse(self, now: float, lateral: float, heading: float,
                        vision_valid: bool, vision_reason: str, trigger: str) -> None:
        segment = self.latched
        self.phase = PHASE_JUNCTION_TRAVERSE
        self.phase_started_s = now
        self.merge_wait_started_s = None
        self.merge_hold = None
        self.stationary_wait_started_s = None
        self.traverse_legal_wait_s = 0.0
        self.traverse_unknown_wait_s = 0.0
        self.handover = {
            "at_s": now,
            "trigger": trigger,
            "lateral_m": round(float(lateral), 4),
            "heading_deg": round(math.degrees(float(heading)), 3),
            "vision_valid": bool(vision_valid),
            "vision_reason": vision_reason,
            "junction_id": segment.junction_id,
            "connector_id": segment.connector_id,
            "action": segment.action,
            "route_epoch": segment.route_epoch,
        }
        self._record("handover_to_connector", **self.handover)

    def _enter_reacquire(self, now: float, state: Any) -> None:
        segment = self.latched
        self.phase = PHASE_LANE_REACQUIRE
        self.phase_started_s = now
        self._reset_stability()
        if self.suppress_vision_on_first_reacquire:
            self.suppress_vision()
        self._record("reacquire_entered", now_s=now,
                     junction_id=segment.junction_id,
                     connector_id=segment.connector_id,
                     exit_lane_id=segment.exit_lane_id,
                     exit_station_m=segment.exit_station_m)

    def _complete_reacquire(self, now: float) -> None:
        segment = self.latched
        self._record("handover_to_vision", now_s=now,
                     junction_id=segment.junction_id,
                     connector_id=segment.connector_id,
                     exit_lane_id=segment.exit_lane_id,
                     stable_frames=self.stability_count)
        self.phase = PHASE_ROAD_LANE_KEEP
        self.phase_started_s = now
        self.latched = None
        self.next_index = min(self.next_index + 1, len(self.plan.segments))
        self._reset_stability()

    def _fail(self, now, station, lane_id, region, calibration, state, reason, path,
              detail: dict[str, Any] | None = None) -> JunctionPathDecision:
        phase_before = self.phase
        self.phase = PHASE_STOP
        self.phase_started_s = now
        self.stop_latched = True
        self.stop_emergency = False
        self.stop_reason = str(reason)
        self.failure = {
            "at_s": now,
            "reason": str(reason),
            "station_m": station["station_m"],
            "lateral_m": station["lateral_m"],
            "phase_before": phase_before,
            "junction_id": getattr(self.latched, "junction_id", None),
            "connector_id": getattr(self.latched, "connector_id", None),
            "detail": detail or {},
        }
        self._record("failure_stop", **self.failure)
        executed = tuple(path)
        if len(executed) < 2 and self.latched is not None and state is not None:
            executed = self._map_path(self.latched, state, mode="reacquire")
        return self._finish(now, station, lane_id, region, calibration,
                            path=executed,
                            source=SOURCE_NONE if len(executed) < 2 else SOURCE_EXIT_LANE,
                            speed_cap=None, stop=True, emergency=False,
                            stop_reason=str(reason),
                            extra={"failure": self.failure})

    # -- helpers -------------------------------------------------------------------

    def _join_alignment(self, state: Any, segment: Any) -> tuple[float, float]:
        """Ego alignment with the entry lane that feeds the locked connector.

        The connector's own first segment is angled into the turn; extrapolating it backwards
        over a 12 m approach window would overstate the lateral error. The entry lane is the
        geometry the vehicle is actually on, and the connector's start is endpoint-checked
        against that lane when the plan is built.
        """
        projected = _project_world(self.lane_world[segment.entry_lane_id],
                                   float(state.position[0]), float(state.position[1]))
        if projected is None:
            return math.inf, math.inf
        return projected[1], _wrap(float(state.heading_rad) - projected[2])

    def _map_path(self, segment: Any, state: Any, *, mode: str) -> tuple[tuple[float, float], ...]:
        """World map geometry ahead of the ego, in the vehicle frame.

        Traverse uses the locked connector plus the exit lane; reacquire uses the exit lane
        only. No other connector is ever appended.
        """
        continuation = junction_config.REACQUIRE_MAX_DISTANCE_M + 10.0
        world: list[tuple[float, float]] = []
        if mode == "traverse":
            # Continuous join: the remaining declared entry lane, then the locked connector,
            # then the declared exit lane. The pre-connector part is the lane the vehicle is
            # already on, so a bounded early handover cannot cut the corner.
            entry_ahead = _cut_lane_ahead(self.lane_world[segment.entry_lane_id],
                                          float(state.position[0]),
                                          float(state.position[1]), 400.0)
            world.extend(entry_ahead)
            for point in segment.connector_world:
                if world and math.hypot(point[0] - world[-1][0],
                                        point[1] - world[-1][1]) < 1e-6:
                    continue
                world.append(point)
            lane_ahead = _cut_lane_ahead(self.lane_world[segment.exit_lane_id],
                                         world[-1][0], world[-1][1], continuation)
        else:
            lane_ahead = _cut_lane_ahead(self.lane_world[segment.exit_lane_id],
                                         float(state.position[0]),
                                         float(state.position[1]), continuation)
        for point in lane_ahead:
            if world and math.hypot(point[0] - world[-1][0], point[1] - world[-1][1]) < 1e-6:
                continue
            world.append(point)
        return world_to_vehicle(state, tuple(world))

    def _vision_matches_exit_lane(self, state, segment, vision_path, vision_valid) -> dict:
        result = {"accepted": False, "reason": None, "near_m": None, "far_m": None,
                  "heading_deg": None}
        if not vision_valid or len(vision_path) < 2:
            result["reason"] = "vision_invalid"
            return result
        extent = forward_length(vision_path)
        if extent < junction_config.VISION_MIN_FORWARD_M:
            result["reason"] = "vision_short"
            return result
        lane_ahead = _cut_lane_ahead(self.lane_world[segment.exit_lane_id],
                                     float(state.position[0]), float(state.position[1]),
                                     junction_config.REACQUIRE_MAX_DISTANCE_M + 5.0)
        lane_local = world_to_vehicle(state, lane_ahead)
        if len(lane_local) < 2:
            result["reason"] = "exit_lane_unavailable"
            return result
        lane_extent = forward_length(lane_local)
        # The model's nearest metric centre point is about 7 m ahead, not 0 m, so a fixed
        # 5 m sample is outside its own geometry. Sample inside the observed range: the near
        # sample is the first available point plus a small margin, the far sample is at least
        # 3 m beyond it and at most the 10 m reference distance.
        first_forward = float(vision_path[0][0])
        last_forward = float(vision_path[-1][0])
        near_forward = max(first_forward + 0.5, 5.0)
        far_forward = min(last_forward - 0.5, max(near_forward + 3.0, 10.0))
        if (far_forward - near_forward < 2.0
                or far_forward > lane_extent - 0.2
                or near_forward > lane_extent - 0.2):
            result["reason"] = "vision_or_lane_short"
            return result
        near_model = lateral_at_forward(vision_path, near_forward)
        near_lane = lateral_at_forward(lane_local, near_forward)
        far_model = lateral_at_forward(vision_path, far_forward)
        far_lane = lateral_at_forward(lane_local, far_forward)
        model_heading = heading_between(vision_path, near_forward, far_forward)
        lane_heading = heading_between(lane_local, near_forward, far_forward)
        if None in (near_model, near_lane, far_model, far_lane, model_heading, lane_heading):
            result["reason"] = "geometry_not_bracketed"
            return result
        near = near_model - near_lane
        far = far_model - far_lane
        heading = _wrap(model_heading - lane_heading)
        result.update({"near_m": near, "far_m": far, "heading_deg": math.degrees(heading),
                       "near_forward_m": near_forward, "far_forward_m": far_forward})
        if abs(near) > junction_config.REACQUIRE_MAX_LATERAL_NEAR_M:
            result["reason"] = "vision_off_exit_lane_near"
            return result
        if abs(far) > junction_config.REACQUIRE_MAX_LATERAL_FAR_M:
            result["reason"] = "vision_off_exit_lane_far"
            return result
        if abs(heading) > math.radians(junction_config.REACQUIRE_MAX_HEADING_DEG):
            result["reason"] = "vision_heading_mismatch"
            return result
        result["accepted"] = True
        result["reason"] = "aligned"
        return result

    def _update_stability(self, now: float, vision_valid: bool, aligned: bool,
                          observation_stamp: float) -> bool:
        if not vision_valid or not aligned:
            self._reset_stability()
            return False
        if observation_stamp == self.last_stable_observation:
            return self._stable_enough(now)
        if self.stability_count == 0:
            self.stability_started_s = now
        self.stability_count += 1
        self.last_stable_observation = float(observation_stamp)
        return self._stable_enough(now)

    def _stable_enough(self, now: float) -> bool:
        started = self.stability_started_s if self.stability_started_s is not None else now
        return (self.stability_count >= junction_config.REACQUIRE_STABLE_FRAMES_MIN
                and now - started >= junction_config.REACQUIRE_STABLE_HOLD_S)

    def _reset_stability(self) -> None:
        self.stability_count = 0
        self.stability_started_s = None
        self.last_stable_observation = None

    @staticmethod
    def _nearest_segment(points, stations, x: float, y: float,
                         window_start: float, window_end: float):
        """Nearest route segment whose station range intersects the window."""
        best = None
        for index, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(points)):
            segment_start = stations[index]
            segment_end = stations[index + 1]
            if segment_end < window_start or segment_start > window_end:
                continue
            dx, dy = bx - ax, by - ay
            length_sq = dx * dx + dy * dy
            if length_sq <= 1e-12:
                continue
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
            px, py = ax + t * dx, ay + t * dy
            distance = math.hypot(x - px, y - py)
            if best is None or distance < best[0]:
                station = segment_start + t * math.sqrt(length_sq)
                lateral = (dx * (y - py) - dy * (x - px)) / math.sqrt(length_sq)
                best = (distance, station, lateral)
        return best

    def _project(self, state: Any) -> dict[str, Any]:
        points = self.plan.route_world
        stations = self.plan.route_stations_m
        x, y = float(state.position[0]), float(state.position[1])
        # A route that passes the same junction or the same block twice comes close
        # to itself in world coordinates. A global nearest-segment search can then
        # jump from the first lap to the second one and make the phase machine think
        # the vehicle already crossed a junction it has not reached. Restrict the
        # search to a window around the last station so progress along the route is
        # monotonic; the first cycle (no previous station) keeps the global search.
        previous = (float(self.last_station["station_m"])
                    if self.last_station is not None else None)
        window_start = 0.0
        window_end = float("inf")
        if previous is not None:
            window_start = max(0.0, previous - PROJECTION_BACK_M)
            window_end = previous + PROJECTION_AHEAD_M
        best = self._nearest_segment(points, stations, x, y,
                                     window_start, window_end)
        if best is None and previous is not None:
            # A recovery/teleport that leaves the window still needs a projection;
            # fall back to the global search rather than failing the phase machine.
            best = self._nearest_segment(points, stations, x, y, 0.0, float("inf"))
        if best is None:
            raise JunctionPolicyError("route polyline has no usable segment")
        return {
            "station_m": best[1],
            "lateral_m": best[2],
            "distance_m": best[0],
            "off_route_m": best[0] > 8.0,
        }

    def project_state(self, state: Any) -> dict[str, Any]:
        """Public projection of a vehicle state onto the current plan (for start checks)."""
        return self._project(state)

    def boundary_cap(self, state: Any, planner_target_mps: float) -> dict[str, Any]:
        """Route-end speed cap; it can only lower the planner target.

        The distance is measured from the vehicle reference point to the route end and the
        front extent is applied exactly once, the same contract as the accepted road-only
        boundary. It never clears an emergency stop.
        """
        try:
            station = self._project(state)
        except JunctionPolicyError:
            return {"cap_mps": 0.0, "reason": "route_projection_unavailable"}
        reference_remaining = self.plan.goal_station_m - station["station_m"]
        front_remaining = reference_remaining - junction_config.FRONT_EXTENT_M
        cap = junction_config.speed_cap_for_front_remaining(
            front_remaining, ceiling_mps=self.road_speed_cap_mps)
        ceiling = (junction_config.ABSOLUTE_SPEED_CEILING_MPS
                   if self.road_speed_cap_mps is None else self.road_speed_cap_mps)
        if front_remaining <= 0.0:
            reason = "front_at_or_past_route_end"
        elif cap <= 0.0:
            reason = "route_end_stop"
        elif cap >= max(float(planner_target_mps), 0.0) - 1e-9:
            # "clear" means this boundary did not lower the planner target.  A capped
            # profile that pins the target at its ceiling is a binding cap, and says so.
            reason = "route_end_clear"
        else:
            reason = "route_end_curve"
        return {
            "cap_mps": cap,
            "reason": reason,
            "road_speed_cap_mps": self.road_speed_cap_mps,
            "ceiling_mps": ceiling,
            "reference_remaining_m": reference_remaining,
            "front_remaining_m": front_remaining,
            "goal_station_m": self.plan.goal_station_m,
            "station_m": station["station_m"],
            "planner_target_mps": float(planner_target_mps),
            "front_extent_m": junction_config.FRONT_EXTENT_M,
            "stop_margin_m": junction_config.STOP_MARGIN_M,
            "decel_mps2": junction_config.COMFORT_DECEL_MPS2,
            "control_delay_s": junction_config.CONTROL_DELAY_S,
            "route_epoch": self.plan.route_epoch,
            "phase": self.phase,
        }

    def _finish(self, now, station, lane_id, region, calibration, *, path, source,
                speed_cap, stop, emergency, stop_reason, extra=None) -> JunctionPathDecision:
        latched = self.latched
        diagnostics = {
            "phase": self.phase,
            "phase_started_s": self.phase_started_s,
            "route_id": self.plan.route_id,
            "route_epoch": self.plan.route_epoch,
            "next_index": self.next_index,
            "station_m": station["station_m"],
            "route_lateral_m": station["lateral_m"],
            "off_route_m": station["off_route_m"],
            "expected_lane_id": lane_id,
            "region": region,
            "latched_junction_id": getattr(latched, "junction_id", None),
            "latched_connector_id": getattr(latched, "connector_id", None),
            "latched_action": getattr(latched, "action", None),
            "latched_entry_lane_id": getattr(latched, "entry_lane_id", None),
            "latched_exit_lane_id": getattr(latched, "exit_lane_id", None),
            "latched_entry_station_m": getattr(latched, "entry_station_m", None),
            "latched_exit_station_m": getattr(latched, "exit_station_m", None),
            "latched_route_epoch": getattr(latched, "route_epoch", None),
            "calibration_profile": getattr(calibration, "name", None),
            "calibration_bias_m": getattr(calibration, "bias_m", None),
            "stability_count": self.stability_count,
            "stop_latched": self.stop_latched,
            "stop_reason": self.stop_reason,
            "speed_cap_mps": speed_cap,
            "executed_path_length_m": forward_length(path),
            "stop_requested": bool(stop),
            "merge_state": self.merge_state,
            "merge_wait_total_s": round(self.merge_wait_total_s, 3),
            "merge_conflict_wait_s": round(self.merge_conflict_wait_s, 3),
            "merge_unknown_wait_s": round(self.merge_unknown_wait_s, 3),
            "traverse_legal_wait_s": round(self.traverse_legal_wait_s, 3),
            "traverse_unknown_wait_s": round(self.traverse_unknown_wait_s, 3),
            "event_count": len(self.events),
            "last_event": self.events[-1] if self.events else None,
        }
        diagnostics.update(extra or {})
        self.last_diagnostics = diagnostics
        decision = JunctionPathDecision(
            path=tuple(path),
            path_source=source,
            speed_cap_mps=speed_cap,
            stop=bool(stop),
            emergency=bool(emergency),
            stop_reason=stop_reason,
            phase=self.phase,
            diagnostics=diagnostics,
        )
        self.last_decision = decision
        return decision

    def _record(self, event: str, **fields: Any) -> None:
        if len(self.events) < 512:
            self.events.append({"event": event,
                                "phase": self.phase,
                                "route_epoch": self.plan.route_epoch,
                                **fields})

    @property
    def map_region(self) -> dict[str, Any]:
        """Documented map-controlled region of the current/next connector."""
        if self.latched is not None:
            segment = self.latched
        elif self.next_index < len(self.plan.segments):
            segment = self.plan.segments[self.next_index]
        else:
            return {}
        return {
            "junction_id": segment.junction_id,
            "connector_id": segment.connector_id,
            "map_from_station_m": segment.entry_station_m - junction_config.APPROACH_START_M,
            "map_to_station_m": segment.exit_station_m
            + max(junction_config.EXIT_CONFIRM_M, junction_config.REACQUIRE_MAX_DISTANCE_M),
        }
