"""Associate a detected speed-limit sign with the ego's current road.

The rule under test is not "does the classifier read a number" but "may this
observation change the limit of the road the ego is on".  A recognition alone
is not enough: the same frame can contain a sign for the opposite carriageway,
a parallel road, or a sign that is already behind the vehicle.

The association uses the map only for *direction and position*:

* the sign's range comes from the perception result (apparent size), never from
  the map or the scene configuration;
* its bearing comes from the bounding-box column and the camera intrinsics;
* the resulting world point must lie inside a lateral band around the lane the
  route expects at the last projected station, and ahead of the ego.

The module is pure Python (no Webots import) so the rule can be unit-tested.
"""
from __future__ import annotations

import itertools
import math

#: A sign farther away than this cannot be confirmed on the current road: the
#: apparent-size range is unreliable and a parallel-road sign may be included.
MAX_ASSOCIATION_DISTANCE_M = 60.0
#: Lateral band around the expected lane centreline.  The ego's own shoulder
#: signs sit inside it (about 7-15 m from the lane centre on this city grid);
#: the opposite carriageway of a four-or-more-lane road sits outside it.
LANE_BAND_M = 12.0
#: A sign whose projected longitudinal station is behind this point is ignored.
MIN_FORWARD_M = 1.0


def focal_px(image_width_px: int, horizontal_fov_rad: float) -> float:
    """Pinhole focal length in pixels from the horizontal field of view."""
    if image_width_px <= 0:
        raise ValueError("image width must be positive")
    if not math.isfinite(horizontal_fov_rad) or not 0.0 < horizontal_fov_rad < math.pi:
        raise ValueError("horizontal field of view must be in (0, pi)")
    return (float(image_width_px) / 2.0) / math.tan(float(horizontal_fov_rad) / 2.0)


def bearing_rad(bbox, image_width_px: int, horizontal_fov_rad: float) -> float:
    """Signed bearing of a bounding-box centre (+ = right of the optical axis)."""
    if bbox is None:
        raise ValueError("bounding box is required")
    x_min, _y_min, x_max, _y_max = (float(value) for value in bbox)
    centre_x = 0.5 * (x_min + x_max)
    focal = focal_px(image_width_px, horizontal_fov_rad)
    return math.atan2(centre_x - float(image_width_px) / 2.0, focal)


def _unit(angle: float) -> tuple[float, float]:
    return math.cos(angle), math.sin(angle)


def world_point(ego_xy, heading_rad: float, distance_m: float,
                sign_bearing_rad: float) -> tuple[float, float]:
    """World point of a sign at a range and bearing from the ego reference point.

    `distance_m` is the perception range (forward ground distance along the
    optical axis); `sign_bearing_rad` rotates it to the right of the ego
    heading.  The result is an estimate used only for association, never as a
    control input or as a speed-limit value.
    """
    forward = (float(distance_m) * math.cos(float(sign_bearing_rad)))
    lateral = (float(distance_m) * math.sin(float(sign_bearing_rad)))
    fx, fy = _unit(float(heading_rad))
    rx, ry = (math.sin(float(heading_rad)), -math.cos(float(heading_rad)))
    return (
        float(ego_xy[0]) + forward * fx + lateral * rx,
        float(ego_xy[1]) + forward * fy + lateral * ry,
    )


def _segment_projection(point, start, end):
    """Return (distance from point to segment, t in [0, 1])."""
    px, py = float(point[0]), float(point[1])
    ax, ay = float(start[0]), float(start[1])
    bx, by = float(end[0]), float(end[1])
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(px - ax, py - ay), 0.0
    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = min(1.0, max(0.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(px - cx, py - cy), t


def project_to_polyline(point, polyline) -> tuple[float, float, int]:
    """Nearest lateral distance, station along the polyline, and segment index."""
    if polyline is None or len(polyline) < 2:
        raise ValueError("a polyline with at least two points is required")
    best = (math.inf, 0.0, 0)
    station = 0.0
    for index, (start, end) in enumerate(itertools.pairwise(polyline)):
        distance, t = _segment_projection(point, start, end)
        length = math.hypot(float(end[0]) - float(start[0]),
                            float(end[1]) - float(start[1]))
        candidate = (distance, station + t * length, index)
        if candidate[0] < best[0]:
            best = candidate
        station += length
    return best


def associate_speed_limit(condition, *, ego_xy, heading_rad, camera_info,
                          lane_points, max_distance_m=MAX_ASSOCIATION_DISTANCE_M,
                          lane_band_m=LANE_BAND_M, min_forward_m=MIN_FORWARD_M):
    """Return (accepted, record) for one speed-limit observation.

    `record["reason"]` is a stable token: `on_current_lane`, `no_range`,
    `no_camera_geometry`, `too_far`, `lane_unknown`, `off_current_lane`,
    `behind_ego`.  Nothing here reads a speed value from the map.
    """
    record = {
        "state": getattr(condition, "state", None),
        "confidence": (None if getattr(condition, "confidence", None) is None
                       else round(float(condition.confidence), 4)),
        "distance_m": (None if getattr(condition, "distance_m", None) is None
                       else round(float(condition.distance_m), 3)),
        "observed_at": getattr(condition, "observed_at", None),
        "bounding_box": (None if getattr(condition, "bounding_box", None) is None
                         else [round(float(value), 2)
                               for value in condition.bounding_box]),
    }
    distance = getattr(condition, "distance_m", None)
    if distance is None or not math.isfinite(float(distance)) or float(distance) <= 0.0:
        record["reason"] = "no_range"
        return False, record
    if float(distance) > float(max_distance_m):
        record["reason"] = "too_far"
        return False, record
    info = camera_info or {}
    width = info.get("width")
    h_fov = info.get("horizontal_fov_rad")
    if not width or h_fov is None:
        record["reason"] = "no_camera_geometry"
        return False, record
    try:
        bearing = bearing_rad(condition.bounding_box, int(width), float(h_fov))
    except (TypeError, ValueError):
        record["reason"] = "no_camera_geometry"
        return False, record
    if lane_points is None or len(lane_points) < 2:
        record["reason"] = "lane_unknown"
        return False, record
    point = world_point(ego_xy, heading_rad, float(distance), bearing)
    lateral, station, index = project_to_polyline(point, lane_points)
    # Forward means forward *of the ego*, not of the lane polyline: the lane may start
    # behind the vehicle, and a sign already passed must not set the next limit.
    _, ego_station, _ = project_to_polyline(ego_xy, lane_points)
    record.update({
        "bearing_rad": round(bearing, 4),
        "sign_world_xy": [round(point[0], 3), round(point[1], 3)],
        "lane_lateral_m": round(lateral, 3),
        "lane_station_m": round(station, 3),
        "ego_station_m": round(ego_station, 3),
        "lane_segment": index,
    })
    if station < ego_station + float(min_forward_m):
        record["reason"] = "behind_ego"
        return False, record
    if lateral > float(lane_band_m):
        record["reason"] = "off_current_lane"
        return False, record
    record["reason"] = "on_current_lane"
    return True, record
