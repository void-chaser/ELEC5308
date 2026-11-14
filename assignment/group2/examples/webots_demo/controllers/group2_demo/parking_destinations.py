"""Validated parking destinations: bay geometry, swept-body checks and UI entries.

This module is the single source of truth for the parking part of the normal
vision-navigation entry.  It reads the checked-in city parking catalogue and the
authored parking-lane waypoints, then

* builds one explicit, bounded parking manoeuvre for each *validated* bay;
* checks the authored trajectory itself: continuity, forward-only motion,
  curvature/steering, the final body inside the bay, and the swept body against
  the real parked cars recorded in the same catalogue;
* publishes the recognised-but-unvalidated bays with a distinct reason so the
  Robot Window can never present "occupied", "blocked approach", "not
  validated" and "available" as the same thing.

It plans geometry only.  It never drives, selects a speed, reads a sensor, or
decides that a bay is dynamically clear.  `available` in the catalogue is a
static authoring fact, not a runtime guarantee.
"""
from __future__ import annotations

import itertools
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

WEBOTS = Path(__file__).resolve().parents[2]
GRAPH_PATH = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
GRID_PATH = WEBOTS / "waypoints" / "grid_destinations.json"

#: Authored parking-lane speed (the city parking connectors are authored for it).
PARKING_SPEED_MPS = 1.6
#: Map control is handed to the parking phase this far before the bay lane starts.
PARKING_TAKEOVER_LEAD_M = 18.0
#: The manoeuvre may not be started after this point past the bay-lane entry:
#: the authored trajectory is forward-only, so a passed entry is a refusal.
PARKING_TAKEOVER_LATEST_M = 1.0
#: The bay and its entry are confirmed inside this window before execution.
PARKING_CONFIRM_LEAD_M = 2.5
PARKING_CONFIRM_SPEED_MPS = 2.0
#: Handover / approach tolerances.
PARKING_APPROACH_MAX_LATERAL_M = 0.75
PARKING_APPROACH_MAX_HEADING_DEG = 10.0
#: Execution bounds.
PARKING_MAX_DEVIATION_M = 0.70
PARKING_MAX_HEADING_ERROR_DEG = 30.0
PARKING_MAX_TIME_S = 60.0
PARKING_STALL_TIME_S = 6.0
PARKING_STALL_DISTANCE_M = 0.20
#: Completion bounds (frozen before the acceptance run).
PARKING_COMPLETE_HOLD_S = 0.8
PARKING_FINAL_POSITION_TOL_M = 0.40
PARKING_FINAL_HEADING_TOL_DEG = 5.0
PARKING_BODY_CLEARANCE_M = 0.30
PARKING_ENVELOPE_CLEARANCE_M = 0.25
#: Terminal stop margin used by the parking phase.  The bay reference point must
#: reach the authored stop point; the road rule ("front bumper 2 m before the
#: goal") must never be applied to a parking reference point.
PARKING_TERMINAL_MARGIN_M = 0.05

#: BmwX5 extents used by the accepted junction geometry checks.
VEHICLE_FRONT_M = 3.6775
VEHICLE_REAR_M = 0.8775
VEHICLE_WIDTH_M = 1.73
VEHICLE_WHEELBASE_M = 3.0
VEHICLE_MAX_STEERING_RAD = 0.5
#: Parked model envelope used by the authored static collision check.
PARKED_LENGTH_M = 5.1
PARKED_WIDTH_M = 2.15
#: Parallel bay width: the authored parking lane is one lane offset (3.5 m).
BAY_WIDTH_M = 3.5

#: The new mid-block bay validated in the previous round.
BASE_VALIDATED_BAY_IDS: tuple[str, ...] = ("PARK_G_V_D_3_4_L_03",)

#: The road/side whose recognised bays are shown in the Robot Window.  Every
#: entry on this list is real; only the geometry-validated set may be planned.
UI_ROAD_ID = "G_V_D_3_4"
UI_SIDE = 1


@dataclass(frozen=True)
class ParkedVehicle:
    """One authored stationary vehicle next to the bay (world pose, fixed box)."""

    slot_index: int
    side: int
    model: str
    x: float
    y: float
    yaw: float
    length_m: float = PARKED_LENGTH_M
    width_m: float = PARKED_WIDTH_M

    def corners(self) -> list[tuple[float, float]]:
        return oriented_box(self.x, self.y, self.yaw, self.length_m, self.width_m)


@dataclass(frozen=True)
class ParkingBay:
    """One validated, forward-only parallel-parking manoeuvre."""

    destination_id: str
    parking_space_id: str
    label: str
    description: str
    road_id: str
    side: int
    slot_index: int
    road_direction: str
    approach_lane_id: str
    approach_lane_index: int
    entry_waypoint_index: int
    entry_waypoint_id: str
    stop_waypoint_id: str
    trajectory: tuple[tuple[float, float, float], ...]
    bay_center: tuple[float, float]
    bay_heading_rad: float
    bay_length_m: float
    bay_width_m: float
    grid_status: str
    parked_vehicles: tuple[ParkedVehicle, ...]
    validation: dict[str, Any]
    static_source: str

    # -- geometry -------------------------------------------------------------

    @property
    def bay_polygon(self) -> list[tuple[float, float]]:
        return oriented_box(self.bay_center[0], self.bay_center[1],
                            self.bay_heading_rad, self.bay_length_m, self.bay_width_m)

    @property
    def entry_point(self) -> tuple[float, float]:
        return (self.trajectory[0][0], self.trajectory[0][1])

    @property
    def final_point(self) -> tuple[float, float]:
        return (self.trajectory[-1][0], self.trajectory[-1][1])

    def final_body(self) -> list[tuple[float, float]]:
        return body_corners(self.trajectory[-1][0], self.trajectory[-1][1],
                            self.trajectory[-1][2])

    def swept_body(self, step_m: float = 0.20) -> list[tuple[tuple[float, float], ...]]:
        return swept_body_polygons(self.trajectory, step_m=step_m)

    def as_record(self) -> dict[str, Any]:
        return {
            "destination_id": self.destination_id,
            "parking_space_id": self.parking_space_id,
            "label": self.label,
            "road_id": self.road_id,
            "side": self.side,
            "slot_index": self.slot_index,
            "road_direction": self.road_direction,
            "approach_lane_id": self.approach_lane_id,
            "approach_lane_index": self.approach_lane_index,
            "entry_waypoint_id": self.entry_waypoint_id,
            "stop_waypoint_id": self.stop_waypoint_id,
            "bay_center": [round(self.bay_center[0], 4), round(self.bay_center[1], 4)],
            "bay_heading_rad": round(self.bay_heading_rad, 6),
            "bay_length_m": self.bay_length_m,
            "bay_width_m": self.bay_width_m,
            "grid_status": self.grid_status,
            "trajectory_points": len(self.trajectory),
            "parked_vehicles": [
                {"slot_index": v.slot_index, "model": v.model, "x": v.x, "y": v.y,
                 "yaw": v.yaw, "length_m": v.length_m, "width_m": v.width_m}
                for v in self.parked_vehicles
            ],
            "validation": self.validation,
            "static_source": self.static_source,
        }


# ---------------------------------------------------------------------------
# Small pure-Python planar geometry (unit-testable, no numpy).
# ---------------------------------------------------------------------------


def rotate(x: float, y: float, yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def oriented_box(cx: float, cy: float, yaw: float,
                 length: float, width: float) -> list[tuple[float, float]]:
    """Rectangle centred on (cx, cy), long axis along yaw."""
    half_l, half_w = 0.5 * float(length), 0.5 * float(width)
    local = ((half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w))
    corners = []
    for lx, ly in local:
        dx, dy = rotate(lx, ly, yaw)
        corners.append((cx + dx, cy + dy))
    return corners


def body_corners(x: float, y: float, yaw: float,
                 front: float = VEHICLE_FRONT_M, rear: float = VEHICLE_REAR_M,
                 width: float = VEHICLE_WIDTH_M) -> list[tuple[float, float]]:
    """Ego body rectangle from the reference point (front and rear extents)."""
    half_w = 0.5 * float(width)
    local = ((front, half_w), (-rear, half_w), (-rear, -half_w), (front, -half_w))
    corners = []
    for lx, ly in local:
        dx, dy = rotate(lx, ly, yaw)
        corners.append((x + dx, y + dy))
    return corners


def _edges(poly: list[tuple[float, float]]):
    yield from itertools.pairwise(poly)
    yield poly[-1], poly[0]


def _normals(poly: list[tuple[float, float]]) -> list[tuple[float, float]]:
    result = []
    for (ax, ay), (bx, by) in _edges(poly):
        nx, ny = -(by - ay), bx - ax
        length = math.hypot(nx, ny)
        if length > 1e-12:
            result.append((nx / length, ny / length))
    return result


def polygons_overlap(a: list[tuple[float, float]], b: list[tuple[float, float]]) -> bool:
    """Separating-axis test for two convex polygons."""
    for axis in _normals(a) + _normals(b):
        ax, ay = axis
        pa = [ax * px + ay * py for px, py in a]
        pb = [ax * px + ay * py for px, py in b]
        if max(pa) < min(pb) - 1e-9 or max(pb) < min(pa) - 1e-9:
            return False
    return True


def _point_segment_distance(p: tuple[float, float],
                            a: tuple[float, float], b: tuple[float, float]) -> float:
    px, py = p
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def polygon_distance(a: list[tuple[float, float]], b: list[tuple[float, float]]) -> float:
    """Minimum boundary distance between two convex polygons (0 if overlapping)."""
    if polygons_overlap(a, b):
        return 0.0
    best = math.inf
    for p in a:
        for u, v in _edges(b):
            best = min(best, _point_segment_distance(p, u, v))
    for p in b:
        for u, v in _edges(a):
            best = min(best, _point_segment_distance(p, u, v))
    return best


def point_in_polygon(p: tuple[float, float], poly: list[tuple[float, float]]) -> bool:
    x, y = p
    inside = False
    for (ax, ay), (bx, by) in _edges(poly):
        if (ay > y) != (by > y):
            cross = ax + (y - ay) * (bx - ax) / (by - ay)
            if cross > x:
                inside = not inside
    return inside


def polygon_inside(inner: list[tuple[float, float]],
                   outer: list[tuple[float, float]], tolerance_m: float = 0.0) -> bool:
    """Whether every inner vertex is inside outer, with a small tolerance."""
    expanded = _offset_polygon(outer, tolerance_m) if tolerance_m > 0 else outer
    return all(point_in_polygon(p, expanded) for p in inner)


def _offset_polygon(poly: list[tuple[float, float]], distance: float) -> list[tuple[float, float]]:
    """Approximate outward offset of a convex polygon from its centroid."""
    cx = sum(p[0] for p in poly) / len(poly)
    cy = sum(p[1] for p in poly) / len(poly)
    result = []
    for x, y in poly:
        dx, dy = x - cx, y - cy
        length = math.hypot(dx, dy)
        if length <= 1e-12:
            result.append((x, y))
        else:
            result.append((x + dx / length * distance, y + dy / length * distance))
    return result


def _densify(points, step_m: float):
    """Yield (x, y, heading) samples no farther apart than step_m along the path."""
    for index, (a, b) in enumerate(itertools.pairwise(points)):
        ax, ay, _ = a
        bx, by, bh = b
        length = math.hypot(bx - ax, by - ay)
        count = max(1, math.ceil(length / step_m)) if step_m > 0 else 1
        for k in range(count):
            if index > 0 and k == 0:
                continue
            fraction = k / count
            yield (ax + fraction * (bx - ax), ay + fraction * (by - ay), bh)
    if points:
        yield points[-1]


def swept_body_polygons(points, step_m: float = 0.20) -> list[tuple[tuple[float, float], ...]]:
    return [tuple(body_corners(x, y, heading)) for x, y, heading in _densify(points, step_m)]


def min_clearance(envelope, other: list[tuple[float, float]]) -> float:
    if not envelope:
        return math.inf
    return min(polygon_distance(poly, other) for poly in envelope)


def _circumradius(a, b, c) -> float | None:
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    n1 = math.hypot(*v1)
    n2 = math.hypot(*v2)
    ac = math.hypot(c[0] - a[0], c[1] - a[1])
    cross = abs(v1[0] * v2[1] - v1[1] * v2[0])
    if n1 < 1e-9 or n2 < 1e-9 or cross < 1e-9:
        return None
    return n1 * n2 * ac / (2.0 * cross)


def min_radius(points) -> float | None:
    xy = [(p[0], p[1]) for p in points]
    radii = [r for r in (_circumradius(a, b, c) for a, b, c in zip(xy, xy[1:], xy[2:]))
             if r is not None and math.isfinite(r)]
    return min(radii) if radii else None


def project_on_polyline(points: tuple[tuple[float, float], ...], x: float, y: float):
    """Nearest point: (distance, signed lateral, station, tangent heading)."""
    best = None
    station = 0.0
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        segment = math.sqrt(length_sq)
        if segment <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + t * dx, ay + t * dy
        distance = math.hypot(x - px, y - py)
        if best is None or distance < best[0]:
            lateral = (dx * (y - py) - dy * (x - px)) / segment
            best = (distance, lateral, station + t * segment, math.atan2(dy, dx))
        station += segment
    return best


# ---------------------------------------------------------------------------
# Catalogue loading and validation.
# ---------------------------------------------------------------------------


class ParkingCatalogError(ValueError):
    """Raised when a validated bay cannot be built from the checked-in data."""


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def grid_catalog() -> dict[str, dict[str, Any]]:
    """The checked-in parking catalogue, keyed by bay id."""
    return {p["id"]: p for p in _read_json(GRID_PATH)["parking_spaces"]}


def grid_exits() -> list[dict[str, Any]]:
    """The 12 original EXIT_* records, in their catalogue order."""
    return list(_read_json(GRID_PATH).get("exits", ()))


def recognized_bay_ids() -> set[str]:
    return set(grid_catalog())


def _lane_centerline(graph: dict[str, Any], lane_id: str) -> tuple[tuple[float, float], ...]:
    lane = graph["lanes"][lane_id]
    nodes = graph["waypoints"]
    return tuple((float(nodes[wid]["x"]), float(nodes[wid]["y"]))
                 for wid in lane["waypoint_ids"])


def _trajectory_from_waypoints(graph: dict[str, Any], parking_id: str):
    nodes = graph["waypoints"]
    ids = sorted(wid for wid in nodes if wid.startswith(parking_id + ":"))
    if not ids:
        raise ParkingCatalogError(f"parking lane waypoints are missing for {parking_id}")
    result = []
    for wid in ids:
        node = nodes[wid]
        result.append((float(node["x"]), float(node["y"]), float(node["heading_rad"])))
    return tuple(result), ids


def _build_bay(graph: dict[str, Any], grid: dict[str, Any],
               parking: dict[str, Any]) -> ParkingBay:
    parking_id = parking["id"]
    road = graph["roads"][parking["road_id"]]
    approach_lane_id = parking["entry_waypoint_id"].rsplit(":", 1)[0]
    approach = graph["lanes"][approach_lane_id]
    lane_waypoint_ids = list(approach["waypoint_ids"])
    if parking["entry_waypoint_id"] not in lane_waypoint_ids:
        raise ParkingCatalogError(
            f"{parking_id}: entry waypoint is not on the approach lane")
    entry_waypoint_index = lane_waypoint_ids.index(parking["entry_waypoint_id"])
    trajectory, _ids = _trajectory_from_waypoints(graph, parking_id)
    if len(trajectory) < 8:
        raise ParkingCatalogError(f"{parking_id}: trajectory is too short")
    final = trajectory[-1]
    heading_error = math.atan2(math.sin(final[2] - float(parking["heading_rad"])),
                               math.cos(final[2] - float(parking["heading_rad"])))
    if (abs(final[0] - float(parking["x"])) > 0.05
            or abs(final[1] - float(parking["y"])) > 0.05
            or abs(heading_error) > 0.01):
        raise ParkingCatalogError(f"{parking_id}: trajectory does not end at the bay pose")

    same = sorted((p for p in grid["parking_spaces"]
                   if p["road_id"] == parking["road_id"] and p["side"] == parking["side"]),
                  key=lambda p: int(p["slot_index"]))
    neighbours = [p for p in same if p["slot_index"] != parking["slot_index"]]
    # Slot pitch is measured along the bay heading, not along Y: horizontal
    # roads have neighbours that differ in X only.
    heading = float(parking["heading_rad"])
    cos_heading, sin_heading = math.cos(heading), math.sin(heading)
    pitches = []
    for neighbour in neighbours:
        dx = float(neighbour["x"]) - float(parking["x"])
        dy = float(neighbour["y"]) - float(parking["y"])
        along = abs(dx * cos_heading + dy * sin_heading)
        if along > 0.5:
            pitches.append(along)
    pitch = min(pitches) if pitches else 9.0
    same_slots = {int(p["slot_index"]) for p in same}
    vehicles = tuple(
        ParkedVehicle(int(v["slot"]), int(v["side"]), str(v["model"]),
                      float(v["x"]), float(v["y"]), float(v["yaw"]))
        for v in grid["stationary_vehicles"]
        if v["road_id"] == parking["road_id"] and v["side"] == parking["side"]
        and int(v["slot"]) in same_slots
    )
    # The flanking cars within two slots of the target bay are the rows the
    # manoeuvre has to clear, not just the immediate neighbour.
    relevant = tuple(v for v in vehicles
                     if abs(v.slot_index - int(parking["slot_index"])) <= 2)

    bay_center = (float(parking["x"]), float(parking["y"]))
    bay = ParkingBay(
        destination_id=parking_id,
        parking_space_id=parking_id,
        label=f"Park: {road['id']} left kerb, bay {parking['slot_index']}",
        description=(
            f"Forward-in parallel park in {parking_id} on {road['id']} "
            f"({road['number_of_lanes']} lanes); approach lane "
            f"{approach_lane_id} is the left-hand lane of the travel direction."
        ),
        road_id=parking["road_id"],
        side=int(parking["side"]),
        slot_index=int(parking["slot_index"]),
        road_direction=str(approach.get("direction")),
        approach_lane_id=approach_lane_id,
        approach_lane_index=int(approach["lane_index"]),
        entry_waypoint_index=entry_waypoint_index,
        entry_waypoint_id=str(parking["entry_waypoint_id"]),
        stop_waypoint_id=str(parking["waypoint_id"]),
        trajectory=trajectory,
        bay_center=bay_center,
        bay_heading_rad=float(parking["heading_rad"]),
        bay_length_m=float(pitch),
        bay_width_m=BAY_WIDTH_M,
        grid_status=str(parking["status"]),
        parked_vehicles=relevant,
        validation={},
        static_source=(f"grid_destinations.json:{parking_id} + "
                       f"group2_city_navigation_waypoints.json:{parking_id}:*"),
    )
    return ParkingBay(**{**bay.__dict__, "validation": validate_bay(graph, bay)})


def validate_bay(graph: dict[str, Any], bay: ParkingBay) -> dict[str, Any]:
    """Check the authored manoeuvre.  Any failure makes the bay unsupported."""
    problems: list[str] = []
    steps = [math.hypot(b[0] - a[0], b[1] - a[1])
             for a, b in itertools.pairwise(bay.trajectory)]
    if not steps or max(steps) > 1.5:
        problems.append("trajectory_step_too_long")
    if any(step <= 1e-6 for step in steps):
        problems.append("trajectory_duplicate_point")

    h0 = bay.trajectory[0][2]
    forward = (math.cos(h0), math.sin(h0))
    forward_only = True
    for a, b in itertools.pairwise(bay.trajectory):
        dx, dy = b[0] - a[0], b[1] - a[1]
        if dx * forward[0] + dy * forward[1] <= 1e-6:
            forward_only = False
            break
    if not forward_only:
        problems.append("trajectory_not_forward_only")

    radius = min_radius(bay.trajectory)
    kappa = 0.0 if not radius else 1.0 / radius
    steering = math.atan(VEHICLE_WHEELBASE_M * kappa)
    if steering > VEHICLE_MAX_STEERING_RAD:
        problems.append("steering_limit_exceeded")

    # The approach lane must be the physical left-hand lane of the travel
    # direction and the bay must lie on that side (never lane_index alone).
    lane_points = _lane_centerline(graph, bay.approach_lane_id)
    road = graph["roads"][bay.road_id]
    if bay.road_direction == "F":
        lane_count = int(road["number_of_forward_lanes"])
    else:
        lane_count = int(road["number_of_lanes"]) - int(road["number_of_forward_lanes"])
    if bay.approach_lane_index != lane_count - 1:
        problems.append("approach_lane_is_not_the_left_hand_lane")
    lane_projection = project_on_polyline(lane_points, bay.bay_center[0], bay.bay_center[1])
    if lane_projection is None:
        problems.append("approach_lane_geometry_missing")
        entry_lateral = math.inf
    else:
        entry_lateral = lane_projection[1]
    if entry_lateral < BAY_WIDTH_M - 1.0:
        problems.append("bay_is_not_on_the_left_of_the_approach_lane")

    entry_node = graph["waypoints"][bay.entry_waypoint_id]
    entry_gap = math.hypot(bay.trajectory[0][0] - float(entry_node["x"]),
                           bay.trajectory[0][1] - float(entry_node["y"]))
    if entry_gap > 2.0:
        problems.append("trajectory_does_not_continue_the_entry_lane")

    bay_poly = bay.bay_polygon
    body = bay.final_body()
    final_inside = polygon_inside(body, bay_poly, tolerance_m=0.02)
    if not final_inside:
        problems.append("final_body_outside_bay")

    envelope = bay.swept_body()
    clearances = {}
    for vehicle in bay.parked_vehicles:
        clearances[f"slot_{vehicle.slot_index}"] = round(
            min_clearance(envelope, vehicle.corners()), 4)
    min_vehicle_clearance = min(clearances.values()) if clearances else math.inf
    if min_vehicle_clearance < PARKING_ENVELOPE_CLEARANCE_M:
        problems.append("swept_body_conflicts_with_a_parked_vehicle")

    final_clearances = {}
    for vehicle in bay.parked_vehicles:
        final_clearances[f"slot_{vehicle.slot_index}"] = round(
            polygon_distance(body, vehicle.corners()), 4)
    final_min = min(final_clearances.values()) if final_clearances else math.inf
    if final_min < PARKING_BODY_CLEARANCE_M:
        problems.append("final_body_clearance_too_small")

    edge_clearance = _body_to_polygon_edge_clearance(body, bay_poly)
    if edge_clearance < PARKING_BODY_CLEARANCE_M:
        problems.append("final_body_too_close_to_bay_boundary")

    return {
        "passed": not problems,
        "problems": problems,
        "trajectory_points": len(bay.trajectory),
        "trajectory_length_m": round(sum(steps), 3),
        "max_step_m": round(max(steps), 3) if steps else None,
        "forward_only": forward_only,
        "min_radius_m": round(radius, 3) if radius else None,
        "steering_needed_rad": round(steering, 6),
        "steering_limit_rad": VEHICLE_MAX_STEERING_RAD,
        "approach_lane_left_offset_m": round(entry_lateral, 3)
        if math.isfinite(entry_lateral) else None,
        "entry_gap_m": round(entry_gap, 3),
        "final_body_inside_bay": final_inside,
        "final_body_bay_edge_clearance_m": round(edge_clearance, 4),
        "swept_vehicle_clearance_m": clearances,
        "final_vehicle_clearance_m": final_clearances,
        "swept_body_clearance_m": round(min_vehicle_clearance, 4)
        if math.isfinite(min_vehicle_clearance) else None,
        "final_body_clearance_m": round(final_min, 4) if math.isfinite(final_min) else None,
    }


def _body_to_polygon_edge_clearance(body, bay_poly) -> float:
    """Inward clearance of the final body from the bay boundary."""
    best = math.inf
    for p in body:
        for u, v in _edges(bay_poly):
            best = min(best, _point_segment_distance(p, u, v))
    return best


def exit_bay_ids() -> tuple[str, ...]:
    """The 12 bays the original EXIT_* catalogue points at (not all 219)."""
    grid = _read_json(GRID_PATH)
    ids = []
    for exit_record in grid.get("exits", ()):
        bay_id = exit_record.get("parking_space_id")
        if isinstance(bay_id, str) and bay_id.startswith("PARK_"):
            ids.append(bay_id)
    return tuple(dict.fromkeys(ids))


def validated_bay_ids() -> tuple[str, ...]:
    return BASE_VALIDATED_BAY_IDS + exit_bay_ids()


def load_bays(graph: dict[str, Any],
              bay_ids: tuple[str, ...] | list[str] | None = None) -> dict[str, ParkingBay]:
    """Build the validated bays; a validation failure removes it from the set.

    The default set is the new bay plus the 12 bays the original EXIT_* records
    point at.  It is deliberately not every PARK_* record in the 219-bay
    catalogue.
    """
    grid = _read_json(GRID_PATH)
    parking = {p["id"]: p for p in grid["parking_spaces"]}
    result: dict[str, ParkingBay] = {}
    for bay_id in (validated_bay_ids() if bay_ids is None else tuple(bay_ids)):
        record = parking.get(bay_id)
        if record is None:
            raise ParkingCatalogError(f"{bay_id} is absent from grid_destinations.json")
        if record["status"] != "available" or not record.get("waypoint_id"):
            continue
        bay = _build_bay(graph, grid, record)
        if bay.validation.get("passed"):
            result[bay_id] = bay
    return result


def ui_entries(graph: dict[str, Any], bays: dict[str, ParkingBay] | None = None) -> list[dict[str, Any]]:
    """Robot Window parking entries with a distinct reason for every category."""
    bays = load_bays(graph) if bays is None else bays
    grid = _read_json(GRID_PATH)
    rows = []
    for record in sorted((p for p in grid["parking_spaces"]
                          if p["road_id"] == UI_ROAD_ID and p["side"] == UI_SIDE),
                         key=lambda p: int(p["slot_index"])):
        bay_id = record["id"]
        validated = bay_id in bays
        status = str(record["status"])
        available = bool(validated and status == "available")
        if available:
            reason = "available"
        elif status == "occupied":
            reason = "occupied"
        elif status == "blocked_approach":
            reason = "blocked_approach"
        elif not validated:
            reason = "unsupported_bay"
        else:
            reason = "unavailable"
        label = (bays[bay_id].label if validated
                 else f"Park: {UI_ROAD_ID} left kerb, bay {record['slot_index']}")
        rows.append({
            "id": bay_id,
            "label": label,
            "kind": "parking",
            "x": float(record["x"]),
            "y": float(record["y"]),
            "available": available,
            "status": status,
            "reason": reason,
            "validated": validated,
            "slot_index": int(record["slot_index"]),
        })
    return rows
