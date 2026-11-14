"""Independent offset oracle for issue #24 (no business-code imports).

Definitions
-----------
lane_normal_offset(ego, target_centreline)
    Signed perpendicular distance from the ego origin to the target-lane
    centreline. Positive means the target lies to the ego's left in the lane's
    own travel frame (the same sign convention the controller uses).
vehicle_frame_offset(ego, ego_heading, target_centreline)
    Signed lateral coordinate (left positive) of the point where the target
    centreline crosses the ego's transverse axis (x_vehicle = 0).
"""
from __future__ import annotations

import math


def lane_normal_offset(points, stations, ego_x, ego_y):
    """Return (station, signed_left, tangent_heading, distance) or None.

    Implemented from scratch: per-segment analytic projection plus a
    cross-product side test. Callers must not assume it shares code with the
    controller's projection helper.
    """
    if len(points) < 2 or len(stations) != len(points):
        return None
    best = None
    for index in range(len(points) - 1):
        ax, ay = points[index]
        bx, by = points[index + 1]
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        length = math.sqrt(length_sq)
        t = ((ego_x - ax) * dx + (ego_y - ay) * dy) / length_sq
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        delta_x, delta_y = ego_x - px, ego_y - py
        distance = math.hypot(delta_x, delta_y)
        # cross(tangent, ego - projection) > 0 <=> ego is left of the tangent
        cross = dx * delta_y - dy * delta_x
        signed_left = cross / length
        station = stations[index] + t * (stations[index + 1] - stations[index])
        heading = math.atan2(dy, dx)
        candidate = (distance, station, signed_left, heading)
        if best is None or candidate[0] < best[0]:
            best = candidate
    if best is None:
        return None
    return best[1], best[2], best[3], best[0]


def _to_vehicle_frame(points, ego_x, ego_y, ego_heading):
    c, s = math.cos(ego_heading), math.sin(ego_heading)
    frame = []
    for x, y in points:
        dx, dy = x - ego_x, y - ego_y
        frame.append((c * dx + s * dy, -s * dx + c * dy))
    return frame


def vehicle_frame_offset(points, ego_x, ego_y, ego_heading):
    """Return the signed left-positive y where the centreline crosses x=0.

    Falls back to the analytic value d / cos(delta) when the finite polyline
    does not bracket the vehicle transverse axis.
    """
    frame = _to_vehicle_frame(points, ego_x, ego_y, ego_heading)
    crossings = []
    for index in range(len(frame) - 1):
        x0, y0 = frame[index]
        x1, y1 = frame[index + 1]
        if x0 == 0.0:
            crossings.append(y0)
            continue
        if x1 == 0.0:
            crossings.append(y1)
            continue
        if x0 * x1 < 0.0:
            t = x0 / (x0 - x1)
            crossings.append(y0 + t * (y1 - y0))
    if crossings:
        return min(crossings, key=abs)
    projection = lane_normal_offset(points, [0.0] * len(points), ego_x, ego_y)
    if projection is None:
        return None
    _station, signed_left, heading, _distance = projection
    delta = math.cos(heading - ego_heading)
    if abs(delta) < 1e-9:
        return None
    return -signed_left / delta


def project_station(points, stations, ego_x, ego_y):
    """Return only the road station of the nearest centreline point."""
    projection = lane_normal_offset(points, stations, ego_x, ego_y)
    return None if projection is None else projection[0]
