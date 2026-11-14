"""Instruction-only route guidance for the Webots group2_demo.

Navigation emits LOCAL vehicle-frame points (forward, left), a next maneuver
and distance-to-destination. It NEVER actuates the vehicle, calculates
steering, sets speeds, or applies brakes. Planner owns all driving decisions.

Vehicle coordinate convention matches group2_autonomy.core.LaneResult:
  forward_m > 0 is ahead of the BMW; left_m > 0 is left of the BMW.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from itertools import pairwise
from typing import Any

# Experimental Webots 50 km/h straight-road integration setting. The old
# 35 m preview limits navigation speed to about 9 m/s regardless of road signs.
# 80 m provides enough preview for a nominal 50 km/h stop envelope, but is NOT
# proof of safe high-speed operation in intersections or lane changes.
LOCAL_ROUTE_HORIZON_M = 80.0
MIN_EXPERIMENTAL_HORIZON_M = 35.0
MAX_EXPERIMENTAL_HORIZON_M = 80.0


def _configured_horizon_m() -> float:
    """Read optional simulator horizon override; default to 80 m test mode."""
    raw = os.environ.get('GROUP2_NAV_HORIZON_M')
    if raw is None:
        return LOCAL_ROUTE_HORIZON_M
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return LOCAL_ROUTE_HORIZON_M
    if not math.isfinite(value) or not MIN_EXPERIMENTAL_HORIZON_M <= value <= MAX_EXPERIMENTAL_HORIZON_M:
        return LOCAL_ROUTE_HORIZON_M
    return value


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def to_vehicle_frame(x: float, y: float, vehicle_x: float, vehicle_y: float, yaw: float) -> tuple[float, float]:
    """ENU world -> local BMW (forward_m, left_m)."""
    dx, dy = x - vehicle_x, y - vehicle_y
    return (math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy)


@dataclass(frozen=True)
class RouteEdgeInstruction:
    """Typed A* route edge retained through the local guidance horizon."""
    from_waypoint_id: str
    to_waypoint_id: str
    edge_type: str
    distance_to_m: float
    from_lane_id: str | None = None
    to_lane_id: str | None = None
    crossing_side: str | None = None
    junction_id: str | None = None
    source_path_index: int = 1
    route_epoch: int | None = None
    edge_key: str | None = None
    boundary_permission_key: str | None = None
    permission_range_m: tuple[float, float] | None = None
    direction: str | None = None
    source_road_s_m: float | None = None
    crossing_range_m: tuple[float, float] | None = None


@dataclass(frozen=True)
class NavigationInstruction:
    """Read-only planner input, NOT an actuator command.

    status: WAITING_FOR_DESTINATION, NAVIGATING, ARRIVAL_APPROACH, ARRIVED,
            STOP_REQUESTED, OFF_ROUTE, or ERROR.
    next_*: the next road waypoint after the closest route waypoint.
    lookahead_*: a forward-looking navigation target for local planning.
    local_path_m: sequential route points in the same frame as lane centreline.
    """
    status: str
    destination_id: str | None = None
    next_waypoint_id: str | None = None
    next_forward_m: float | None = None
    next_left_m: float | None = None
    next_bearing_rad: float | None = None
    next_heading_error_rad: float | None = None
    lookahead_forward_m: float | None = None
    lookahead_left_m: float | None = None
    next_maneuver: str | None = None
    distance_to_maneuver_m: float | None = None
    distance_to_destination_m: float | None = None
    local_path_m: tuple[tuple[float, float], ...] = ()
    local_edges: tuple[RouteEdgeInstruction, ...] = ()
    destination_stop_required: bool = False
    route_epoch: int | None = None
    progress_barrier_edge_key: str | None = None

    def to_navigation_goal(self):
        """Return only validated route geometry before the first lane-change edge.

        A change edge is only a candidate. This compatibility conversion cannot
        convey a map permit or a planner handover, so its returned geometry
        always ends at the edge's source waypoint.
        """
        if not self.local_path_m or self.status not in ('NAVIGATING', 'ARRIVAL_APPROACH'):
            return None
        path = tuple(self.local_path_m)
        if any(not isinstance(point, (tuple, list)) or len(point) != 2
               or not all(isinstance(value, (int, float)) and math.isfinite(float(value))
                          for value in point) for point in path):
            return None
        if not self.local_edges:
            if self.next_maneuver in ('change_left', 'change_right'):
                distance = self.distance_to_maneuver_m
                if (distance is None or not math.isfinite(float(distance))
                        or float(distance) <= max(MIN_EXPERIMENTAL_HORIZON_M,
                            sum(math.hypot(b[0] - a[0], b[1] - a[1])
                                for a, b in pairwise(path)))):
                    return None
                # The declared change must still lie beyond the geometry being
                # handed to the ordinary-goal path. A stale or malformed
                # instruction cannot label already-included lateral geometry
                # as a future manoeuvre and bypass the typed-edge barrier.
                path_length = sum(
                    math.hypot(b[0] - a[0], b[1] - a[1])
                    for a, b in pairwise(path)
                )
                if path_length >= float(distance):
                    return None
            from group2_autonomy.core import NavigationGoal
            return NavigationGoal(waypoints=path)

        if len(self.local_edges) != len(path) - 2:
            return None
        previous_to = None
        first_change = None
        known_types = {'follow', 'left', 'right', 'straight', 'change_left', 'change_right', 'curbside_pull_over', 'park'}
        for offset, edge in enumerate(self.local_edges):
            expected_source = offset + 1
            if (edge.edge_type not in known_types
                    or not isinstance(edge.source_path_index, int)
                    or isinstance(edge.source_path_index, bool)
                    or edge.source_path_index != expected_source
                    or edge.source_path_index + 1 >= len(path)
                    or not edge.from_waypoint_id or not edge.to_waypoint_id
                    or not isinstance(edge.distance_to_m, (int, float))
                    or not math.isfinite(float(edge.distance_to_m))
                    or edge.distance_to_m < 0):
                return None
            source_path_distance = sum(
                math.hypot(path[index][0] - path[index - 1][0],
                           path[index][1] - path[index - 1][1])
                for index in range(1, expected_source + 1)
            )
            # Guidance starts at the current pose and may include the nearest
            # route waypoint behind it. Allow that bounded snap, but reject an
            # index/distance pair that identifies a different route position.
            if abs(source_path_distance - float(edge.distance_to_m)) > 5.5:
                return None
            if previous_to is not None and edge.from_waypoint_id != previous_to:
                return None
            previous_to = edge.to_waypoint_id
            if (edge.edge_type == 'follow'
                    and edge.from_lane_id is not None and edge.to_lane_id is not None
                    and edge.from_lane_id != edge.to_lane_id):
                return None
            if edge.edge_type in ('change_left', 'change_right'):
                expected_side = 'left' if edge.edge_type == 'change_left' else 'right'
                if (not edge.from_lane_id or not edge.to_lane_id
                        or edge.from_lane_id == edge.to_lane_id
                        or edge.crossing_side != expected_side):
                    return None
                if first_change is None:
                    first_change = edge

        if first_change is not None:
            path = path[:first_change.source_path_index + 1]
        from group2_autonomy.core import NavigationGoal
        return NavigationGoal(waypoints=path)


def _arc_lengths(points: list[dict]) -> list[float]:
    arcs = [0.0]
    for a, b in pairwise(points):
        arcs.append(arcs[-1] + math.hypot(float(b['x']) - float(a['x']), float(b['y']) - float(a['y'])))
    return arcs


def _project_route_station(points: list[dict], arcs: list[float], x: float, y: float) -> tuple[float, float]:
    """Project the ego continuously onto the closest route segment."""
    best = None
    for index, (a, b) in enumerate(pairwise(points)):
        ax, ay = float(a['x']), float(a['y'])
        dx, dy = float(b['x']) - ax, float(b['y']) - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-10:
            continue
        fraction = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px, py = ax + fraction * dx, ay + fraction * dy
        distance = math.hypot(x - px, y - py)
        station = arcs[index] + fraction * (arcs[index + 1] - arcs[index])
        candidate = (distance, station)
        if best is None or candidate < best:
            best = candidate
    return best if best is not None else (math.inf, 0.0)


def make_instruction(route: dict, state: Any, previous_index: int = 0,
                     lookahead_m: float = 8.0, horizon_m: float | None = None,
                     completed_edge_keys: set[str] | frozenset[str] = frozenset(),
                     active_edge_keys: set[str] | frozenset[str] = frozenset()) -> tuple[NavigationInstruction, int]:
    """Advance along route and describe its next points relative to the car.

    Note: only geometry and maneuver intent are computed. No speed or steering.
    """
    if horizon_m is None:
        horizon_m = _configured_horizon_m()
    pts = route['waypoints']
    if not pts:
        raise ValueError('Navigation route must contain at least one waypoint')
    if (not math.isfinite(float(lookahead_m)) or lookahead_m <= 0
            or not math.isfinite(float(horizon_m)) or horizon_m <= 0):
        raise ValueError('lookahead and horizon must be finite and positive')
    car_x, car_y = float(state.position[0]), float(state.position[1])
    yaw = float(state.heading_rad)
    if not all(math.isfinite(v) for v in (car_x, car_y, yaw)):
        raise ValueError('Non-finite GPS/heading')

    if len(pts) == 1:
        # A* legitimately returns one node when start and goal snap to the
        # same waypoint. Snapping is NOT proof that the vehicle has arrived.
        point = pts[0]
        target_x, target_y = float(point['x']), float(point['y'])
        distance_m = math.hypot(target_x - car_x, target_y - car_y)
        tolerance_m = float(route.get('arrival_tolerance_m', 0.85))
        if not math.isfinite(tolerance_m) or tolerance_m < 0:
            raise ValueError('Invalid route arrival tolerance')

        if distance_m > 5.0:
            return NavigationInstruction(
                status='OFF_ROUTE',
                destination_id=route.get('destination_id'),
                distance_to_destination_m=distance_m,
            ), 0

        local_target = to_vehicle_frame(target_x, target_y, car_x, car_y, yaw)
        at_goal = (
            distance_m <= tolerance_m
            and abs(float(state.speed_mps)) <= 0.35
        )
        status = 'ARRIVED' if at_goal else 'ARRIVAL_APPROACH'
        # For a not-yet-reached single-node route, supply a two-point local
        # approach rather than claiming success from the waypoint ID alone.
        return NavigationInstruction(
            status=status,
            destination_id=route.get('destination_id'),
            next_waypoint_id=point.get('id'),
            next_forward_m=local_target[0],
            next_left_m=local_target[1],
            next_bearing_rad=math.atan2(local_target[1], local_target[0]),
            next_heading_error_rad=wrap_angle(float(point['heading_rad']) - yaw),
            lookahead_forward_m=local_target[0],
            lookahead_left_m=local_target[1],
            distance_to_destination_m=distance_m,
            local_path_m=() if at_goal else ((0.0, 0.0), local_target),
            destination_stop_required=True,
        ), 0
    arcs = _arc_lengths(pts)
    route_edges = route.get('edges', [])
    if not isinstance(route_edges, list) or len(route_edges) != len(pts) - 1:
        return NavigationInstruction(status='ERROR', route_epoch=route.get('route_epoch')), 0

    route_epoch = route.get('route_epoch', 0)
    if isinstance(route_epoch, bool) or not isinstance(route_epoch, int) or route_epoch < 0:
        return NavigationInstruction(status='ERROR'), 0

    # Group2 curbside exit suffix validation (Assignment 2)
    # The graph contains a staged curbside approach to each perimeter EXIT.
    # Admit only the contiguous final approach to the declared EXIT goal.
    curbside_indices = [i for i, edge in enumerate(route_edges)
                        if isinstance(edge, dict) and edge.get('type') == 'curbside_pull_over']
    if curbside_indices:
        destination = route.get('destination_id')
        if (not isinstance(destination, str) or not destination.startswith('EXIT_')
                or route.get('goal_id') != destination
                or curbside_indices != list(range(curbside_indices[0], len(route_edges)))):
            return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0
        first_curbside = curbside_indices[0]
        for i in curbside_indices:
            edge = route_edges[i]
            expected_to = destination if i == len(route_edges) - 1 else None
            if (i == len(route_edges) - 1 and edge.get('to') != expected_to
                    or i < len(route_edges) - 1
                    and (not isinstance(edge.get('to'), str)
                         or not edge['to'].startswith(destination + ':APPROACH_'))
                    or i > first_curbside
                    and (not isinstance(edge.get('from'), str)
                         or not edge['from'].startswith(destination + ':APPROACH_'))):
                return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0

    # Parking edges must be a terminal, contiguous connector to the selected
    # bay. Only an explicitly mapped EXIT may use a different display ID.
    park_indices = [i for i, edge in enumerate(route_edges)
                    if isinstance(edge, dict) and edge.get('type') == 'park']
    if park_indices:
        destination = route.get('destination_id')
        parking_id = route.get('parking_space_id') or (
            destination if isinstance(destination, str) and destination.startswith('PARK_')
            else None
        )
        parking_prefix = parking_id + ':' if isinstance(parking_id, str) else ''
        if (not parking_prefix.startswith('PARK_')
                or (destination != parking_id
                    and not (isinstance(destination, str) and destination.startswith('EXIT_')))
                or route.get('goal_id') != pts[-1].get('id')
                or not str(route.get('goal_id')).startswith(parking_prefix)
                or pts[-1].get('kind') != 'parking_stop'
                or park_indices != list(range(park_indices[0], len(route_edges)))):
            return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0
        first_park = park_indices[0]
        entry_id = route.get('parking_entry_waypoint_id')
        if entry_id is not None and route_edges[first_park].get('from') != entry_id:
            return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0
        for i in park_indices:
            edge = route_edges[i]
            if (not isinstance(edge.get('to'), str)
                    or not edge['to'].startswith(parking_prefix)
                    or (i > first_park
                        and (not isinstance(edge.get('from'), str)
                             or not edge['from'].startswith(parking_prefix)))):
                return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0

    # Validate the full ordered A* edge chain before using any of its geometry.
    for edge_index, edge in enumerate(route_edges):
        if (not isinstance(edge, dict)
                or edge.get('from') != pts[edge_index].get('id')
                or edge.get('to') != pts[edge_index + 1].get('id')
                or edge.get('type') not in {'follow', 'left', 'right', 'straight', 'change_left', 'change_right', 'curbside_pull_over', 'park'}):
            return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0
        if edge['type'] in ('change_left', 'change_right'):
            side = 'left' if edge['type'] == 'change_left' else 'right'
            from_lane = edge.get('from_lane_id') or pts[edge_index].get('lane_id')
            to_lane = edge.get('to_lane_id') or pts[edge_index + 1].get('lane_id')
            if (not from_lane or not to_lane or from_lane == to_lane
                    or (pts[edge_index].get('lane_id') is not None
                        and pts[edge_index].get('lane_id') != from_lane)
                    or (pts[edge_index + 1].get('lane_id') is not None
                        and pts[edge_index + 1].get('lane_id') != to_lane)
                    or edge.get('crossing_side') != side):
                return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0
        elif edge['type'] == 'follow':
            from_lane = edge.get('from_lane_id') or pts[edge_index].get('lane_id')
            to_lane = edge.get('to_lane_id') or pts[edge_index + 1].get('lane_id')
            if from_lane is not None and to_lane is not None and from_lane != to_lane:
                return NavigationInstruction(status='ERROR', route_epoch=route_epoch), 0

    previous_index = max(0, min(int(previous_index), len(pts) - 1))
    pending_change_index = None
    for edge_index, edge in enumerate(route_edges):
        if edge['type'] in ('change_left', 'change_right'):
            key = edge.get('edge_key') or f"{route_epoch}:{edge_index}:{edge['from']}->{edge['to']}:{edge['type']}"
            if key not in completed_edge_keys and key not in active_edge_keys:
                pending_change_index = edge_index
                break

    # Monotonic progress; nearby parallel roads cannot cause a large index jump.
    search_start = min(previous_index, pending_change_index) if pending_change_index is not None else previous_index
    search_to = min(len(pts), previous_index + 20)
    if pending_change_index is not None:
        search_to = min(search_to, pending_change_index + 1)
    index = min(range(search_start, max(search_start + 1, search_to)), key=lambda j:
                (float(pts[j]['x']) - car_x)**2 + (float(pts[j]['y']) - car_y)**2)
    closest_error = math.hypot(float(pts[index]['x']) - car_x, float(pts[index]['y']) - car_y)
    if closest_error > 5.0:
        barrier_key = None
        if pending_change_index is not None:
            pending = route_edges[pending_change_index]
            barrier_key = pending.get('edge_key') or (
                f"{route_epoch}:{pending_change_index}:{pending['from']}->"
                f"{pending['to']}:{pending['type']}"
            )
        return NavigationInstruction(status='OFF_ROUTE', destination_id=route.get('destination_id'),
                                     route_epoch=route_epoch,
                                     progress_barrier_edge_key=barrier_key), index

    projection_error, ego_station = _project_route_station(pts, arcs, car_x, car_y)
    if projection_error > 5.0:
        barrier_key = None
        if pending_change_index is not None:
            pending = route_edges[pending_change_index]
            barrier_key = pending.get('edge_key') or (
                f"{route_epoch}:{pending_change_index}:{pending['from']}->"
                f"{pending['to']}:{pending['type']}"
            )
        return NavigationInstruction(status='OFF_ROUTE', destination_id=route.get('destination_id'),
                                     route_epoch=route_epoch,
                                     progress_barrier_edge_key=barrier_key), index
    if (pending_change_index is not None
            and ego_station > arcs[pending_change_index] + 0.5):
        return NavigationInstruction(status='OFF_ROUTE', destination_id=route.get('destination_id'),
                                     route_epoch=route_epoch,
                                     progress_barrier_edge_key=(route_edges[pending_change_index].get('edge_key')
                                        or f"{route_epoch}:{pending_change_index}:"
                                           f"{route_edges[pending_change_index]['from']}->"
                                           f"{route_edges[pending_change_index]['to']}:"
                                           f"{route_edges[pending_change_index]['type']}")), pending_change_index
    nxt = min(index + 1, len(pts) - 1)
    waypoint = pts[nxt]
    next_forward, next_left = to_vehicle_frame(float(waypoint['x']), float(waypoint['y']), car_x, car_y, yaw)
    target_arclength = arcs[index] + lookahead_m
    lookahead_idx = next((j for j in range(index + 1, len(pts)) if arcs[j] >= target_arclength), len(pts) - 1)
    lookahead = pts[lookahead_idx]
    lookahead_forward, lookahead_left = to_vehicle_frame(float(lookahead['x']), float(lookahead['y']), car_x, car_y, yaw)

    local = []
    local_route_indices = []
    # Use cumulative road distance, not Euclidean distance from the vehicle.
    # This prevents a U-turn/loop from accidentally exposing more than the
    # requested horizon. Keep the legacy 20-waypoint window for 35 m callers;
    # explicitly longer horizons may consume additional validated route edges.
    max_index = (min(len(pts), lookahead_idx + 20)
                 if horizon_m <= MIN_EXPERIMENTAL_HORIZON_M else len(pts))
    for route_index in range(index, max_index):
        p = pts[route_index]
        route_distance = arcs[route_index] - ego_station
        if local and route_distance > horizon_m:
            break
        local.append(to_vehicle_frame(float(p['x']), float(p['y']), car_x, car_y, yaw))
        local_route_indices.append(route_index)
    # Keep a change edge typed as soon as its source waypoint enters the local
    # horizon. Its target may lie just outside the horizon; carrying that one
    # point lets the conversion validate and clip at the source waypoint.
    if (pending_change_index is not None
            and pending_change_index in local_route_indices
            and pending_change_index + 1 < len(pts)
            and local_route_indices[-1] == pending_change_index):
        target = pts[pending_change_index + 1]
        local.append(to_vehicle_frame(float(target['x']), float(target['y']), car_x, car_y, yaw))
        local_route_indices.append(pending_change_index + 1)
    # A route waypoint the car has already passed is behind the ego once it is
    # expressed in the vehicle frame. Starting the source path there makes it
    # run origin -> behind -> ahead, a 180 degree reversal that the curvature
    # rule reads as a severe bend and caps at the minimum speed. Drop the
    # leading behind-ego points so the first point after the origin is ahead.
    # Two exceptions keep the previous behaviour: the source waypoint of a
    # pending lane change must stay (the gate reads it), and a run that would
    # drop every point is left untouched.
    leading_behind = 0
    for point in local:
        # Strictly behind, with a tolerance for numeric noise: a waypoint that
        # projects exactly onto the origin is harmless and kept, so a car sitting
        # on (or before) its nearest waypoint keeps the previous output.
        if point[0] >= -1e-9:
            break
        if (pending_change_index is not None
                and local_route_indices[leading_behind] == pending_change_index):
            break
        leading_behind += 1
    kept_index = index
    if 0 < leading_behind < len(local):
        local = local[leading_behind:]
        local_route_indices = local_route_indices[leading_behind:]
        # source_path_index counts positions in the path that is returned, so
        # the dropped prefix must not shift it; keep the route index of the
        # first kept point for the edge builder below.
        kept_index = index + leading_behind
    # Include the vehicle origin, so the planner can form a continuous path.
    local.insert(0, (0.0, 0.0))

    local_edges = []
    for source_index in local_route_indices[:-1]:
        edge = route_edges[source_index]
        source_point = pts[source_index]
        target_point = pts[source_index + 1]
        edge_key = edge.get('edge_key') or (
            f"{route_epoch}:{source_index}:{edge['from']}->{edge['to']}:{edge['type']}"
        )
        permission_range = edge.get('permission_range_m')
        if isinstance(permission_range, list):
            permission_range = tuple(permission_range)
        crossing_range = edge.get('crossing_range_m')
        if isinstance(crossing_range, list):
            crossing_range = tuple(crossing_range)
        local_edges.append(RouteEdgeInstruction(
            from_waypoint_id=str(edge['from']),
            to_waypoint_id=str(edge['to']),
            edge_type=str(edge['type']),
            distance_to_m=max(0.0, float(arcs[source_index] - ego_station)),
            from_lane_id=edge.get('from_lane_id', source_point.get('lane_id')),
            to_lane_id=edge.get('to_lane_id', target_point.get('lane_id')),
            crossing_side=edge.get('crossing_side'),
            junction_id=edge.get('junction_id'),
            source_path_index=1 + source_index - kept_index,
            route_epoch=route_epoch,
            edge_key=edge_key,
            boundary_permission_key=edge.get('boundary_permission_key'),
            permission_range_m=permission_range,
            direction=edge.get('direction', source_point.get('direction')),
            source_road_s_m=edge.get('source_road_s_m', source_point.get('road_s_m')),
            crossing_range_m=crossing_range,
        ))

    remaining = max(0.0, arcs[-1] - ego_station)
    euclidean_goal_dist = math.hypot(float(pts[-1]['x'])-car_x, float(pts[-1]['y'])-car_y)
    # A parking arrival requires both bay-centre position and alignment.
    # A vehicle paused beside the bay must not be reported as parked.
    is_parking_goal = any(edge.get('type') == 'park' for edge in route_edges)
    heading_aligned = (not is_parking_goal
                       or abs(wrap_angle(float(pts[-1]['heading_rad']) - yaw)) <= 0.35)
    if (euclidean_goal_dist <= 0.9 and abs(float(state.speed_mps)) <= 0.35
            and heading_aligned):
        status = 'ARRIVED'
    elif remaining <= 30.0:
        status = 'ARRIVAL_APPROACH'
    else:
        status = 'NAVIGATING'
    turn_kind, turn_dist = None, None
    for k, edge in enumerate(route_edges[index:], start=index):
        if k >= len(arcs):
            break
        kind = edge.get('type')
        if kind in ('left', 'right', 'straight', 'change_left', 'change_right'):
            turn_kind, turn_dist = kind, max(0.0, arcs[k] - ego_station)
            break

    result = NavigationInstruction(
        status=status,
        destination_id=route.get('destination_id'),
        next_waypoint_id=waypoint.get('id'),
        next_forward_m=next_forward, next_left_m=next_left,
        next_bearing_rad=math.atan2(next_left, next_forward),
        next_heading_error_rad=wrap_angle(float(waypoint['heading_rad']) - yaw),
        lookahead_forward_m=lookahead_forward,
        lookahead_left_m=lookahead_left,
        next_maneuver=turn_kind,
        distance_to_maneuver_m=turn_dist,
        distance_to_destination_m=remaining,
        local_path_m=tuple(local),
        local_edges=tuple(local_edges),
        destination_stop_required=True,
        route_epoch=route_epoch,
    )
    return result, index
