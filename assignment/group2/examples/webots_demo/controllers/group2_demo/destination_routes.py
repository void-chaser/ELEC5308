"""Destination -> legal lane-level route -> executable junction plan.

The normal demo entry selects a destination instead of a frozen route. This
module turns that request into the same accepted pieces the item-4/item-5 runs
used:

* the start is the lane the vehicle actually occupies. A pose between two
  lanes is refused as ambiguous instead of snapping to a neighbour;
* lane-change edges and junction connectors that fail the accepted connector
  policy are removed BEFORE the search, so A* can return a legal detour when a
  shorter illegal route exists;
* the search cost is approximate travel time (distance / edge speed), the same
  cost the existing A* already uses;
* the returned route is re-checked, its connector chain becomes an explicit
  RouteSpec, and junction_plan.build_plan builds and geometrically verifies the
  executable segments.

The module plans geometry only. It never drives, selects a speed, or reads a
traffic light or obstacle.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from typing import Any

try:
    from . import junction_config, junction_plan, parking_destinations, vision_road_route
except ImportError:  # pragma: no cover - direct-import test path
    import junction_config
    import junction_plan
    import parking_destinations
    import vision_road_route

from plan_waypoint_route import astar
from route_cost_model import RouteCostModel

#: Half of a 3.5 m lane. The start-lane test uses this plus a small margin and
#: stays well below the 3.5 m lane spacing, so a neighbouring lane can never be
#: accepted as the current lane.
LANE_HALF_WIDTH_M = 1.75
START_LANE_TOLERANCE_M = 1.9
START_LANE_MAX_LATERAL_M = 1.2
START_HEADING_TOLERANCE_RAD = math.radians(30.0)

#: The road-destination catalogue. Goals are in-lane waypoints on the real graph.
#: Parking bays are a separate, explicitly validated catalogue (parking_destinations);
#: lane changes and arbitrary city destinations remain out of scope.
DESTINATIONS: tuple[dict[str, Any], ...] = (
    {
        "id": "C2_STRAIGHT",
        "label": "Straight through G_C2, stop on the exit lane",
        "goal_waypoint_id": "G_V_C_2_3:F0:00020",
        "description": "One junction, straight connector G_C2:C00073.",
    },
    {
        "id": "C2_RIGHT",
        "label": "Right at G_C2 onto G_H_2_C_D",
        "goal_waypoint_id": "G_H_2_C_D:F0:00026",
        "description": "One junction, right connector G_C2:C00074.",
    },
    {
        "id": "C3_RIGHT",
        "label": "G_C2 straight then G_C3 right",
        "goal_waypoint_id": "G_H_3_C_D:F0:00026",
        "description": "Two consecutive junctions; the first exit lane is the second entry lane.",
    },
    {
        "id": "LEFT_EXIT_DETOUR",
        "label": "Left exit B2 via the legal C2->C3->D3->D2->C2 detour",
        "goal_waypoint_id": "G_H_2_B_C:B2:00026",
        "description": (
            "The current lane cannot turn left at G_C2. The shorter route needs a lane "
            "change, so the planner must return the longer legal loop and pass G_C2 twice."
        ),
    },
)

#: Recognised but intentionally unsupported destination prefixes. They are
#: rejected with a specific reason instead of being reported as "map unreachable".
UNSUPPORTED_DESTINATIONS: dict[str, str] = {
    "PARK": "this parking bay is not in the validated parking set",
}


class DestinationError(ValueError):
    """Raised when a destination request cannot become an executable plan."""

    def __init__(self, reason: str, detail: str | None = None) -> None:
        super().__init__(detail or reason)
        self.reason = reason
        self.detail = detail


GROUP_ROAD = "road"
GROUP_NEW_PARKING = "new_parking"
GROUP_ORIGINAL_EXIT = "original_exit"
PARKING_EXIT_POLICY = "junction_exit_select_v1"
#: When the shortest legal route contains a connector whose real geometry fails
#: the execution checks, the search is repeated without that connector instead of
#: declaring the destination unsupported.  Bounded so a pathological graph cannot
#: loop: at most this many alternative routes are tried.
MAX_ROUTE_REPAIRS = 3

#: Main user destinations this round: fixed start S -> one of these 11.
#: EXIT_G_V_C_1_2 is retained in the underlying catalogue as a regression item
#: but is not part of the main 11-destination menu.
MAIN_EXIT_IDS: tuple[str, ...] = (
    "EXIT_G_V_B_1_2",
    "EXIT_G_V_B_4_5",
    "EXIT_G_V_C_4_5",
    "EXIT_G_V_D_1_2",
    "EXIT_G_V_D_4_5",
    "EXIT_G_H_2_A_B",
    "EXIT_G_H_2_D_E",
    "EXIT_G_H_3_A_B",
    "EXIT_G_H_3_D_E",
    "EXIT_G_H_4_A_B",
    "EXIT_G_H_4_D_E",
)


def original_exits() -> tuple[dict[str, Any], ...]:
    """The 12 original EXIT_* records with explicit bay semantics.

    The catalogue order is retained as exit numbers 1-12.  An EXIT is an alias
    for its associated PARK bay, not a separate road stop: it carries the same
    bay id, stop waypoint and validity checks as the bay.
    """
    bays = parking_destinations.grid_catalog()
    rows = []
    for index, record in enumerate(parking_destinations.grid_exits()):
        bay_id = record.get("parking_space_id")
        bay = bays.get(bay_id, {})
        side = "right" if int(bay.get("side", 1)) < 0 else "left"
        slot = bay.get("slot_index")
        road = record.get("road_id")
        label = f"Exit {index + 1}: {road} {side} kerb, bay {slot}"
        rows.append({
            "id": str(record["id"]),
            "label": label,
            "kind": "parking",
            "group": GROUP_ORIGINAL_EXIT,
            "exit_number": index + 1,
            "goal_waypoint_id": bay.get("waypoint_id") or record.get("waypoint_id"),
            "parking_space_id": bay_id,
            "bay_status": bay.get("status"),
            "bay_x": bay.get("x"),
            "bay_y": bay.get("y"),
            "description": (
                f"Original EXIT {index + 1} ({record['id']}); it maps to "
                f"{bay_id} on {road}, approach lane {record.get('lane_id')}."),
        })
    return tuple(rows)


def main_exits() -> tuple[dict[str, Any], ...]:
    """The 11 main destinations, with a stable D1-D11 label.

    The old 12-way exit number is kept in the label and in exit_number; the
    stable EXIT_G_* id remains the request id.  The excluded C12 entry remains
    available through original_exits() for regression tests.
    """
    by_id = {record["id"]: record for record in original_exits()}
    rows = []
    for index, exit_id in enumerate(MAIN_EXIT_IDS, start=1):
        record = dict(by_id[exit_id])
        record["main_index"] = index
        record["main_label"] = (
            f"D{index} · {exit_id} (old Exit {record['exit_number']})")
        rows.append(record)
    return tuple(rows)


def destination_catalog(parking_bays: dict[str, Any] | None = None) -> dict[str, dict[str, Any]]:
    """Every destination this runtime may accept, keyed by id.

    Road goals keep their accepted definitions.  The 12 original EXIT ids are
    aliases for their PARK bays; a bay that failed its geometry check leaves the
    alias present but without a parking object, so a request is refused with the
    bay's reason instead of planned.
    """
    catalog = {item["id"]: {**item, "kind": "road", "group": GROUP_ROAD}
               for item in DESTINATIONS}
    for record in original_exits():
        bay = (parking_bays or {}).get(record["parking_space_id"])
        catalog[record["id"]] = {**record, "parking": bay}
    for record in main_exits():
        if record["id"] in catalog:
            catalog[record["id"]].update({
                "main_index": record["main_index"],
                "main_label": record["main_label"],
            })
    for bay_id in parking_destinations.BASE_VALIDATED_BAY_IDS:
        bay = (parking_bays or {}).get(bay_id)
        if bay is None:
            continue
        catalog[bay_id] = {
            "id": bay_id,
            "label": bay.label,
            "kind": "parking",
            "group": GROUP_NEW_PARKING,
            "goal_waypoint_id": bay.stop_waypoint_id,
            "description": bay.description,
            "parking": bay,
        }
    return catalog


def _coverage_of(coverage: dict[str, Any] | None, destination_id: str):
    if not coverage:
        return None
    entry = coverage.get(destination_id)
    return entry if isinstance(entry, dict) else None


def _coverage_fields(entry: dict[str, Any] | None, *, fallback_available: bool,
                     fallback_reason: str):
    if entry is None:
        return bool(fallback_available), "available" if fallback_available else "unavailable", \
            fallback_reason, "unknown"
    status = str(entry.get("status") or "unknown")
    available = bool(entry.get("available", status == "drive_verified"))
    reason = str(entry.get("reason") or status)
    return available, status, reason, status


def ui_catalog(graph: dict[str, Any],
               parking_bays: dict[str, Any] | None = None,
               coverage: dict[str, Any] | None = None,
               profile: Any = None) -> dict[str, Any]:
    """Robot Window destination list: road goals, the new bay and 12 EXITs.

    Every entry carries the same fields the bridge and the window consume:
    `id`, `label`, `kind`, `group`, `available`, `status`, `reason`, `x`, `y`.
    Availability is the drive-verified matrix result when one is supplied;
    plan-only, unreachable, occupied, blocked and unvalidated entries stay
    visible with their distinct reason and cannot be selected.
    """
    bays = (parking_destinations.load_bays(graph)
            if parking_bays is None else parking_bays)
    exits = []
    for item in DESTINATIONS:
        node = graph["waypoints"].get(item["goal_waypoint_id"])
        if node is None:
            continue
        entry = _coverage_of(coverage, item["id"])
        available, status, reason, _verification = _coverage_fields(
            entry, fallback_available=True, fallback_reason="legacy_route_verified")
        exits.append({
            "id": item["id"],
            "label": item["label"],
            "kind": "road",
            "group": GROUP_ROAD,
            "x": float(node["x"]),
            "y": float(node["y"]),
            "available": available,
            "status": status,
            "reason": reason,
        })
    parking = []
    for item in parking_destinations.ui_entries(graph, bays):
        item = dict(item)
        item["group"] = GROUP_NEW_PARKING
        entry = _coverage_of(coverage, item["id"])
        if entry is not None:
            available, status, reason, _verification = _coverage_fields(
                entry, fallback_available=bool(item.get("available")),
                fallback_reason=str(item.get("reason")))
            item["available"] = available
            item["status"] = status
            item["reason"] = reason
        parking.append(item)
    original = []
    for record in main_exits():
        bay = bays.get(record["parking_space_id"])
        item = {
            "id": record["id"],
            "label": record["main_label"],
            "kind": "parking",
            "group": GROUP_ORIGINAL_EXIT,
            "exit_number": record["exit_number"],
            "main_index": record["main_index"],
            "parking_space_id": record["parking_space_id"],
            "x": float(record["bay_x"]) if record["bay_x"] is not None else 0.0,
            "y": float(record["bay_y"]) if record["bay_y"] is not None else 0.0,
            "available": False,
            "status": "unavailable",
            "reason": "unsupported_bay",
        }
        if bay is None:
            item["reason"] = "unsupported_bay"
        else:
            item["x"] = float(bay.bay_center[0])
            item["y"] = float(bay.bay_center[1])
            entry = _coverage_of(coverage, record["id"])
            available, status, reason, _verification = _coverage_fields(
                entry, fallback_available=False,
                fallback_reason="coverage_matrix_missing")
            item["available"] = bool(available and bay.grid_status == "available")
            item["status"] = status
            item["reason"] = reason
        original.append(item)
    profile_record = None
    if profile is not None:
        profile_record = {
            "id": getattr(profile, "id", None),
            "label": getattr(profile, "label", None),
            "pose": list(getattr(profile, "pose", ()) or ()),
            "lane_id": getattr(profile, "lane_id", None),
            "world": getattr(profile, "world", None),
        }
    return {
        "profile": profile_record,
        "exits": exits,
        "parking_spaces": parking,
        "original_exits": original,
        "destinations": exits + parking + original,
    }


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def project_on_polyline(points: tuple[tuple[float, float], ...], x: float, y: float):
    """Nearest point on a world polyline: (distance, signed lateral, heading, t_segment)."""
    best = None
    for index, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(points)):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + t * dx, ay + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            lateral = (dx * (y - py) - dy * (x - px)) / math.sqrt(length_sq)
            best = (distance, lateral, math.atan2(dy, dx), index, t)
    return best


def lane_identity(graph: dict[str, Any], pose: tuple[float, float, float]) -> dict[str, Any]:
    """Return the lane the vehicle occupies, or refuse an ambiguous/off-lane pose.

    A pose is accepted only when exactly one travel lane is within
    START_LANE_TOLERANCE_M of its centreline with a heading within 30 degrees and
    the vehicle is close to that centreline. Two candidates means the pose sits
    between lanes; the caller must not pick one.
    """
    x, y, yaw = (float(value) for value in pose)
    candidates = []
    for lane_id, lane in graph["lanes"].items():
        points = junction_plan.lane_world_points(graph, lane_id)
        if len(points) < 2:
            continue
        projected = project_on_polyline(points, x, y)
        if projected is None:
            continue
        distance, lateral, heading, index, t = projected
        if distance > START_LANE_TOLERANCE_M:
            continue
        if abs(_wrap(heading - yaw)) > START_HEADING_TOLERANCE_RAD:
            continue
        candidates.append({
            "lane_id": lane_id,
            "distance_m": distance,
            "lateral_m": lateral,
            "heading_error_rad": _wrap(heading - yaw),
            "segment_index": index,
            "segment_t": t,
            "direction": lane.get("direction"),
        })
    if not candidates:
        raise DestinationError(
            "start_off_lane",
            "the vehicle is not within 1.9 m of a travel lane centreline")
    if len(candidates) > 1:
        raise DestinationError(
            "start_lane_ambiguous",
            "the vehicle is between lanes: " + ", ".join(sorted(
                item["lane_id"] for item in candidates)))
    lane = candidates[0]
    if abs(lane["lateral_m"]) > START_LANE_MAX_LATERAL_M:
        raise DestinationError(
            "start_lane_offset",
            f"lateral offset {lane['lateral_m']:.2f} m exceeds the in-lane limit")
    # Nearest waypoint ON the accepted lane, never on a neighbour.
    lane_waypoints = graph["lanes"][lane["lane_id"]]["waypoint_ids"]
    best = min(
        lane_waypoints,
        key=lambda wid: math.hypot(graph["waypoints"][wid]["x"] - x,
                                   graph["waypoints"][wid]["y"] - y),
    )
    lane["start_waypoint_id"] = best
    lane["waypoint_distance_m"] = math.hypot(
        graph["waypoints"][best]["x"] - x, graph["waypoints"][best]["y"] - y)
    return lane


@dataclass(frozen=True)
class DestinationPlan:
    """One accepted destination request: classification, route and executable plan."""

    destination_id: str
    classification: str
    route_epoch: int
    spec: Any
    plan: Any
    route: dict[str, Any]
    start: dict[str, Any]
    shorter_illegal: dict[str, Any] | None
    occurrences: tuple[dict[str, Any], ...]
    kind: str = "road"
    parking: Any = None

    def as_record(self) -> dict[str, Any]:
        return {
            "destination_id": self.destination_id,
            "kind": self.kind,
            "classification": self.classification,
            "route_epoch": self.route_epoch,
            "start": self.start,
            "parking": None if self.parking is None else self.parking.as_record(),
            "connector_occurrences": list(self.occurrences),
            "shorter_illegal": self.shorter_illegal,
            "plan": self.plan.as_record(),
            "estimated_travel_time_s": self.route.get("estimated_travel_time_s"),
        }


class DestinationRouter:
    """Plan a legal lane-level route from the current lane to a demo destination."""

    def __init__(self, graph: dict[str, Any], *, graph_source: str = "",
                 graph_sha256: str = "", allowlist: list[dict[str, Any]] | None = None) -> None:
        self.graph = graph
        self.graph_source = graph_source
        self.graph_sha256 = graph_sha256
        self.allowlist = list(allowlist or [])
        self.parking_bays = parking_destinations.load_bays(graph)
        self.catalog = destination_catalog(self.parking_bays)
        self._cost_model: RouteCostModel | None = None

    @property
    def cost_model(self) -> RouteCostModel:
        """The versioned time model and connector geometry, built once per graph."""
        if self._cost_model is None:
            self._cost_model = RouteCostModel.from_graph(self.graph)
        return self._cost_model

    # -- helpers -------------------------------------------------------------------

    def _goal(self, destination_id: str) -> dict[str, Any]:
        if isinstance(destination_id, str) and destination_id.startswith("PROBE:"):
            probe_id = destination_id.split(":", 1)[1]
            probes = (self.graph.get("junction_connections") or {}).get("probes") or {}
            probe = probes.get(probe_id)
            if probe is None:
                raise DestinationError(
                    "unknown_destination",
                    f"{destination_id!r} is not a generated exit-selection probe")
            return {
                "id": destination_id,
                "label": f"Exit-selection probe {probe_id}",
                "kind": "road",
                "goal_waypoint_id": probe["goal_waypoint_id"],
                "goal_lane_id": probe["goal_lane_id"],
                "probe_connector_id": probe["connector_id"],
                "probe_start_lane_id": probe["start_lane_id"],
                "probe_id": probe_id,
            }
        if destination_id in self.catalog:
            item = self.catalog[destination_id]
            if item.get("kind") == "parking" and item.get("parking") is None:
                bay_id = str(item.get("parking_space_id") or destination_id)
                bay = parking_destinations.grid_catalog().get(bay_id, {})
                status = str(bay.get("status") or "")
                if status == "occupied":
                    raise DestinationError(
                        "parking_occupied",
                        f"{bay_id} is occupied in the authored parking catalogue")
                if status == "blocked_approach":
                    raise DestinationError(
                        "parking_blocked_approach",
                        f"{bay_id} has a blocked approach in the authored parking catalogue")
                raise DestinationError(
                    "unsupported_destination",
                    f"{destination_id} is recognised, but {bay_id} failed its "
                    "parking geometry validation")
            return item
        if isinstance(destination_id, str) and destination_id.startswith("PARK_"):
            bay = parking_destinations.grid_catalog().get(destination_id)
            if bay is None:
                raise DestinationError(
                    "unsupported_destination",
                    f"{destination_id!r} is not a bay in the authored parking catalogue")
            status = str(bay.get("status"))
            if status == "occupied":
                raise DestinationError(
                    "parking_occupied",
                    f"{destination_id} is occupied in the authored parking catalogue")
            if status == "blocked_approach":
                raise DestinationError(
                    "parking_blocked_approach",
                    f"{destination_id} has a blocked approach in the authored parking catalogue")
            raise DestinationError(
                "unsupported_destination",
                f"{destination_id} is a recognised bay but is not in the validated "
                "parking set for this delivery")
        for prefix, reason in UNSUPPORTED_DESTINATIONS.items():
            if destination_id.startswith(prefix):
                raise DestinationError("unsupported_destination", reason)
        raise DestinationError("unknown_destination", f"unknown destination {destination_id!r}")

    def _unfiltered(self, start_id: str, goal_id: str) -> dict[str, Any] | None:
        """Topological optimum on the raw graph, costed with the same time model."""
        try:
            ids, edges, seconds = astar(self.graph, start_id, goal_id,
                                        cost_model=self.cost_model)
        except (ValueError, KeyError):
            return None
        forbidden = [edge for edge in edges
                     if edge.get("type", "").startswith("change_")
                     or (edge.get("type") in vision_road_route.CONNECTOR_TYPES
                         and not vision_road_route.connector_applicability(
                             self.graph, edge, self.allowlist)["accepted"])]
        return {
            "start_id": ids[0],
            "goal_id": ids[-1],
            "waypoint_count": len(ids),
            "estimated_travel_time_s": round(seconds, 2),
            "edge_types": sorted({str(edge.get("type")) for edge in edges}),
            "forbidden_edge_count": len(forbidden),
            "forbidden_types": sorted({str(edge.get("type")) for edge in forbidden}),
        }

    def _occurrences(self, plan: Any) -> tuple[dict[str, Any], ...]:
        counts: dict[str, int] = {}
        records = []
        for index, segment in enumerate(plan.segments):
            counts[segment.junction_id] = counts.get(segment.junction_id, 0) + 1
            records.append({
                "index": index,
                "junction_id": segment.junction_id,
                "occurrence": counts[segment.junction_id],
                "connector_id": segment.connector_id,
                "action": segment.action,
                "entry_lane_id": segment.entry_lane_id,
                "exit_lane_id": segment.exit_lane_id,
                "entry_station_m": segment.entry_station_m,
                "exit_station_m": segment.exit_station_m,
            })
        return tuple(records)

    # -- main entry ------------------------------------------------------------------

    def plan(self, pose: tuple[float, float, float], destination_id: str,
             route_epoch: int = 1) -> DestinationPlan:
        if isinstance(route_epoch, bool) or not isinstance(route_epoch, int) or route_epoch < 1:
            raise DestinationError("invalid_epoch", "route_epoch must be an integer >= 1")
        goal = self._goal(destination_id)
        kind = str(goal.get("kind", "road"))
        parking = goal.get("parking") if kind == "parking" else None
        goal_id = goal["goal_waypoint_id"]
        if goal_id not in self.graph["waypoints"]:
            raise DestinationError("unsupported_goal", "goal waypoint is absent from the graph")
        start = lane_identity(self.graph, pose)
        start_id = start["start_waypoint_id"]

        # Road and parking routes share the same junction exit rule.  Entry
        # lanes stay restricted by maneuver; the generator's selectable exit
        # lanes are allowed (and each chosen connector is geometry-checked before
        # the search, then again when the plan is built).  No road lane-change
        # edge is ever allowed.
        connector_filter = vision_road_route.junction_exit_connector
        model = self.cost_model
        banned: list[str] = []
        repairs: list[dict[str, Any]] = []
        while True:
            try:
                route = vision_road_route.create_vision_road_route(
                    self.graph, pose, goal_id, self.allowlist,
                    connector_filter=connector_filter,
                    banned_connectors=banned, cost_model=model,
                    lane_preference=True)
                classification = ("parking_junction_exit_select"
                                  if kind == "parking" else "direct_legal")
            except vision_road_route.VisionRoutePolicyError as error:
                unfiltered = self._unfiltered(start_id, goal_id)
                if unfiltered is None:
                    raise DestinationError(
                        "unreachable",
                        f"no legal and no topological route from {start['lane_id']} to {goal_id}",
                    ) from error
                if kind == "parking":
                    raise DestinationError(
                        "parking_approach_unreachable",
                        "the parking approach lane cannot be reached by lane-continuous "
                        f"junction exits from {start['lane_id']}",
                    ) from error
                raise DestinationError(
                    "not_executable",
                    "topologically reachable, but the only routes need edges the accepted "
                    f"policy forbids (types {unfiltered['forbidden_types']}); "
                    f"start lane {start['lane_id']}",
                ) from error

            if route["start_id"] != start_id:
                raise DestinationError(
                    "start_mismatch",
                    f"route started at {route['start_id']}, not {start_id}")
            probe_connector = goal.get("probe_connector_id")
            if probe_connector is not None:
                if start["lane_id"] != goal.get("probe_start_lane_id"):
                    raise DestinationError(
                        "probe_start_lane_mismatch",
                        f"probe starts on {goal.get('probe_start_lane_id')}, "
                        f"but the vehicle is on {start['lane_id']}")
                used = [record["connector_id"] for record in route["connectors"]]
                if probe_connector not in used:
                    raise DestinationError(
                        "probe_connector_not_used",
                        f"the route does not use the probe connector {probe_connector}")
            route["destination_id"] = destination_id
            route["destination_label"] = goal["label"]

            if kind == "parking" and parking is not None:
                # The route must reach the bay by passing through the declared entry
                # waypoint on the declared approach lane, and end at the bay stop.
                route_ids = [item["id"] for item in route["waypoints"]]
                entry = self.graph["waypoints"].get(parking.entry_waypoint_id)
                if goal_id != parking.stop_waypoint_id:
                    raise DestinationError(
                        "parking_approach_lane_mismatch",
                        f"route ends at {goal_id}, not the bay stop {parking.stop_waypoint_id}")
                if parking.entry_waypoint_id not in route_ids or entry is None:
                    raise DestinationError(
                        "parking_approach_lane_mismatch",
                        f"route does not pass {parking.entry_waypoint_id} on "
                        f"{parking.approach_lane_id}")
                if str(entry.get("lane_id")) != parking.approach_lane_id:
                    raise DestinationError(
                        "parking_approach_lane_mismatch",
                        f"entry waypoint is on {entry.get('lane_id')}, not {parking.approach_lane_id}")
                entry_index = route_ids.index(parking.entry_waypoint_id)
                if entry_index == 0 or route_ids[entry_index - 1] == parking.stop_waypoint_id:
                    raise DestinationError(
                        "parking_approach_lane_mismatch",
                        "the bay entry does not follow the approach lane on the route")

            if not route["connectors"]:
                raise DestinationError(
                    "unsupported_goal", "the destination needs no junction but this demo "
                    "entry only accepts junction routes")

            expected = tuple(
                (record["junction_id"], record["connector_id"], record["maneuver"],
                 record["from_lane_id"], record["to_lane_id"])
                for record in route["connectors"]
            )
            spec = junction_config.RouteSpec(
                route_id=f"destination:{destination_id}",
                description=goal["label"],
                start_lane_id=start["lane_id"],
                start_waypoint_id=start_id,
                goal_waypoint_id=goal_id,
                goal_lane_id=self.graph["waypoints"][goal_id]["lane_id"],
                expected_connectors=expected,
                requires_lane=start["lane_id"],
                scenario="vision_destination",
            )
            try:
                plan = junction_plan.build_plan(
                    self.graph, spec, route_epoch=route_epoch, allowlist=self.allowlist,
                    graph_source=self.graph_source, graph_sha256=self.graph_sha256,
                    connector_filter=connector_filter,
                    banned_connectors=banned, cost_model=model,
                    lane_preference=True)
            except junction_plan.JunctionPlanError as error:
                failure = getattr(error, "connector_id", None)
                if (failure and failure not in banned
                        and len(repairs) < MAX_ROUTE_REPAIRS):
                    # Do not declare the destination unsupported on the first
                    # candidate: exclude the unexecutable connector and search again.
                    repairs.append({"connector_id": failure, "reason": str(error)})
                    banned.append(failure)
                    continue
                raise DestinationError(
                    "parking_maneuver_invalid" if kind == "parking"
                    else "unsupported_geometry",
                    "legal route found, but the connector cannot be executed: "
                    f"{error} (repaired {len(repairs)} time(s))") from error
            break
        route["route_repairs"] = list(repairs)

        unfiltered = self._unfiltered(start_id, goal_id)
        shorter_illegal = None
        if kind == "road" and (
                unfiltered is not None and unfiltered["forbidden_edge_count"] > 0
                and unfiltered["estimated_travel_time_s"]
                < route["estimated_travel_time_s"]):
            classification = "legal_detour"
            shorter_illegal = unfiltered

        return DestinationPlan(
            destination_id=destination_id,
            classification=classification,
            route_epoch=route_epoch,
            spec=spec,
            plan=plan,
            route=route,
            start=start,
            shorter_illegal=shorter_illegal,
            occurrences=self._occurrences(plan),
            kind=kind,
            parking=parking,
        )
