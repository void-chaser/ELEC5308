"""Bounded parking observation: is the bay really observed, and is it clear?

The parking controller must never treat "no data" as "empty".  This module turns
one perception result into an explicit observation contract:

* which sensor produced the evidence (LiDAR range scan, with camera detections
  only as supporting evidence);
* the acquisition timestamp of *that scan* (not the wrapper result's timestamp);
* the vehicle pose used for the world transform;
* whether the declared bay is inside the scan's angular/range coverage;
* whether a return or detection lies inside the bay;
* one of `clear`, `occupied`, `no_observation`, `invalid`, `stale`,
  `uncovered`.

Only `clear` may release a parking manoeuvre.  A valid empty scan (beams with no
return) can prove clear; a missing scan, an invalid scan, an old scan reused in a
new result, or a bay outside the scan cannot.
"""
from __future__ import annotations

import math
from typing import Any

STATUS_CLEAR = "clear"
STATUS_OCCUPIED = "occupied"
STATUS_NO_OBSERVATION = "no_observation"
STATUS_INVALID = "invalid"
STATUS_STALE = "stale"
STATUS_UNCOVERED = "uncovered"

#: Maximum age of the *scan* used for a parking decision.
MAX_AGE_S = 0.60
#: A timestamp slightly ahead of the control clock is tolerated; a real future
#: stamp is not evidence.
FUTURE_TOLERANCE_S = 0.05
#: Fraction of the inner bay samples that must be covered by the scan.
MIN_COVERAGE_FRACTION = 0.80
#: Returns closer than a sample by this margin occlude that sample.
OCCLUSION_MARGIN_M = 0.30
#: Keep the coverage sample grid modest: 5 x 3 over the inner bay.
COVERAGE_COLUMNS = 5
COVERAGE_ROWS = 3
#: Beam count below this is not a usable scan.
MIN_BEAMS = 16


def _finite(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _inner_bay(bay: Any) -> list[tuple[float, float]]:
    return __import__("parking_destinations").oriented_box(
        bay.bay_center[0], bay.bay_center[1], bay.bay_heading_rad,
        max(0.5, bay.bay_length_m - 0.80),
        max(0.5, bay.bay_width_m - 0.80))


def _bay_grid(bay: Any) -> list[tuple[float, float]]:
    """World sample points over the inner bay (a 5 x 3 grid)."""
    import parking_destinations as pd

    half_l = 0.5 * max(0.5, bay.bay_length_m - 0.80)
    half_w = 0.5 * max(0.5, bay.bay_width_m - 0.80)
    samples = []
    for row in range(COVERAGE_ROWS):
        lx = -half_l + (2.0 * half_l) * row / max(1, COVERAGE_ROWS - 1)
        for column in range(COVERAGE_COLUMNS):
            ly = -half_w + (2.0 * half_w) * column / max(1, COVERAGE_COLUMNS - 1)
            dx, dy = pd.rotate(lx, ly, bay.bay_heading_rad)
            samples.append((bay.bay_center[0] + dx, bay.bay_center[1] + dy))
    return samples


def _vehicle_frame(pose, points):
    x0, y0, heading = pose
    c, s = math.cos(heading), math.sin(heading)
    result = []
    for x, y in points:
        dx, dy = x - x0, y - y0
        result.append((c * dx + s * dy, -s * dx + c * dy))
    return result


def _sensor_frame(scan, point):
    """(range, bearing) of a vehicle-frame point in the scan's own frame."""
    forward, lateral = point
    mount_forward = float(getattr(scan, "mount_forward_m", 0.0) or 0.0)
    mount_left = float(getattr(scan, "mount_left_m", 0.0) or 0.0)
    mount_yaw = float(getattr(scan, "mount_yaw_rad", 0.0) or 0.0)
    dx, dy = forward - mount_forward, lateral - mount_left
    c, s = math.cos(mount_yaw), math.sin(mount_yaw)
    return math.hypot(dx, dy), math.atan2(c * dy - s * dx, c * dx + s * dy)


def _scan_valid(scan: Any) -> tuple[bool, str]:
    if scan is None:
        return False, "range_scan_missing"
    angle_min = _finite(getattr(scan, "angle_min_rad", None))
    increment = _finite(getattr(scan, "angle_increment_rad", None))
    max_range = _finite(getattr(scan, "max_range_m", None))
    ranges = getattr(scan, "ranges_m", None)
    if angle_min is None:
        return False, "scan_angle_min_invalid"
    if increment is None or increment == 0.0:
        return False, "scan_angle_increment_invalid"
    if max_range is None or max_range <= 0.0:
        return False, "scan_max_range_invalid"
    if ranges is None:
        return False, "scan_ranges_missing"
    try:
        values = [float(value) for value in ranges]
    except (TypeError, ValueError):
        return False, "scan_ranges_invalid"
    if len(values) < MIN_BEAMS:
        return False, "scan_too_short"
    usable = 0
    zeros = 0
    for value in values:
        if math.isnan(value) or value < 0.0:
            return False, "scan_range_value_invalid"
        if value == 0.0:
            zeros += 1
            continue
        usable += 1
    if usable < MIN_BEAMS:
        return False, "scan_no_usable_beams"
    if zeros > len(values) // 2:
        return False, "scan_range_values_mostly_zero"
    return True, "valid"


def _beam_range(scan, bearing: float) -> float | None:
    angle_min = float(scan.angle_min_rad)
    increment = float(scan.angle_increment_rad)
    index = round((bearing - angle_min) / increment)
    if index < 0 or index >= len(scan.ranges_m):
        return None
    return float(scan.ranges_m[index])


def build_snapshot(state: Any, result: Any, bay: Any, *, now: float | None = None,
                   fault: str | None = None, max_age_s: float = MAX_AGE_S) -> dict[str, Any]:
    """Build one observation snapshot.  Never invents a fresh timestamp."""
    now = _finite(now)
    if now is None:
        now = _finite(getattr(state, "timestamp", None))
    if now is None:
        now = _finite(getattr(result, "timestamp", None))
    if now is None:
        return {"status": STATUS_INVALID, "reason": "control_clock_missing",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": None, "pose": None, "coverage": None,
                "source": "none", "fault": fault or "none"}

    try:
        x0, y0 = float(state.position[0]), float(state.position[1])
        heading = float(state.heading_rad)
    except (TypeError, ValueError, IndexError):
        return {"status": STATUS_INVALID, "reason": "pose_invalid",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": None, "pose": None, "coverage": None,
                "source": "none", "fault": fault or "none"}
    if not all(math.isfinite(value) for value in (x0, y0, heading)):
        return {"status": STATUS_INVALID, "reason": "pose_invalid",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": None, "pose": None, "coverage": None,
                "source": "none", "fault": fault or "none"}
    pose = (x0, y0, heading)

    if result is None:
        return {"status": STATUS_NO_OBSERVATION, "reason": "perception_missing",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": None, "pose": pose, "coverage": None,
                "source": "none", "fault": fault or "none"}
    result_stamp = _finite(getattr(result, "timestamp", None))
    if result_stamp is None:
        return {"status": STATUS_INVALID, "reason": "result_timestamp_missing",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": None, "pose": pose, "coverage": None,
                "source": "none", "fault": fault or "none"}
    if result_stamp > now + FUTURE_TOLERANCE_S:
        return {"status": STATUS_INVALID, "reason": "result_timestamp_future",
                "points": [], "detections": [], "scan_stamp": None,
                "result_stamp": result_stamp, "pose": pose, "coverage": None,
                "source": "none", "fault": fault or "none"}

    scan = getattr(result, "range_scan", None)
    if fault == "no_scan":
        scan = None
    if scan is None:
        return {"status": STATUS_NO_OBSERVATION, "reason": "range_scan_missing",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": None, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "camera_only",
                "fault": fault or "none"}

    scan_stamp = _finite(getattr(scan, "timestamp", None))
    if scan_stamp is None:
        return {"status": STATUS_INVALID, "reason": "scan_timestamp_missing",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": None, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}
    if fault == "stale":
        scan_stamp = now - max_age_s - 1.0
    if scan_stamp < 0.0:
        return {"status": STATUS_INVALID, "reason": "scan_timestamp_negative",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}
    if scan_stamp > now + FUTURE_TOLERANCE_S:
        return {"status": STATUS_INVALID, "reason": "scan_timestamp_future",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}
    if scan_stamp > result_stamp + FUTURE_TOLERANCE_S:
        return {"status": STATUS_INVALID, "reason": "scan_newer_than_result",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}
    age = now - scan_stamp
    if age > max_age_s:
        return {"status": STATUS_STALE, "reason": "scan_older_than_limit",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}

    valid, reason = _scan_valid(scan)
    if not valid:
        return {"status": STATUS_INVALID, "reason": reason,
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}

    points = []
    try:
        for point in scan.points_vehicle_frame():
            if point is None:
                continue
            forward, lateral = float(point[0]), float(point[1])
            if not (math.isfinite(forward) and math.isfinite(lateral)):
                continue
            points.append((x0 + math.cos(heading) * forward
                           - math.sin(heading) * lateral,
                           y0 + math.sin(heading) * forward
                           + math.cos(heading) * lateral))
            if len(points) >= 720:
                break
    except (AttributeError, TypeError, ValueError):
        return {"status": STATUS_INVALID, "reason": "scan_points_unavailable",
                "points": [], "detections": _detection_world(state, result),
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}

    detections = _detection_world(state, result)
    if bay is None:
        return {"status": STATUS_UNCOVERED, "reason": "no_declared_bay",
                "points": points, "detections": detections,
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": None, "source": "lidar", "fault": fault or "none"}

    import parking_destinations as pd
    inner = _inner_bay(bay)
    occupied = any(pd.point_in_polygon(point, inner) for point in points)
    occupied = occupied or any(pd.point_in_polygon(point, inner)
                               for point in detections)
    if occupied:
        return {"status": STATUS_OCCUPIED, "reason": "return_or_detection_in_bay",
                "points": points, "detections": detections,
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": {"fraction": 1.0, "samples": 0, "covered": 0},
                "source": "lidar+camera", "fault": fault or "none"}

    samples = _bay_grid(bay)
    covered = 0
    occluded = 0
    for sample in samples:
        vehicle = _vehicle_frame(pose, [sample])[0]
        distance, bearing = _sensor_frame(scan, vehicle)
        angle_min = float(scan.angle_min_rad)
        angle_end = angle_min + float(scan.angle_increment_rad) * (
            len(scan.ranges_m) - 1)
        low, high = sorted((angle_min, angle_end))
        if not (low - 1e-9 <= bearing <= high + 1e-9):
            continue
        if distance > float(scan.max_range_m) - 0.5:
            continue
        nearest = _beam_range(scan, bearing)
        if nearest is not None and math.isfinite(nearest) and nearest > 0.0 \
                and nearest + OCCLUSION_MARGIN_M < distance:
            occluded += 1
            continue
        covered += 1
    fraction = covered / max(1, len(samples))
    coverage = {"fraction": round(fraction, 4), "samples": len(samples),
                "covered": covered, "occluded": occluded}
    if fault == "uncovered":
        return {"status": STATUS_UNCOVERED, "reason": "forced_uncovered",
                "points": points, "detections": detections,
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": coverage, "source": "lidar", "fault": fault}
    if fraction < MIN_COVERAGE_FRACTION:
        return {"status": STATUS_UNCOVERED, "reason": "bay_not_covered",
                "points": points, "detections": detections,
                "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
                "coverage": coverage, "source": "lidar", "fault": fault or "none"}
    return {"status": STATUS_CLEAR, "reason": "covered_empty_bay",
            "points": points, "detections": detections,
            "scan_stamp": scan_stamp, "result_stamp": result_stamp, "pose": pose,
            "coverage": coverage, "source": "lidar+camera",
            "fault": fault or "none"}


def _detection_world(state: Any, result: Any) -> list[tuple[float, float]]:
    try:
        x0, y0 = float(state.position[0]), float(state.position[1])
        heading = float(state.heading_rad)
    except (TypeError, ValueError, IndexError):
        return []
    c, s = math.cos(heading), math.sin(heading)
    points = []
    for detection in getattr(result, "detections", ()) or ():
        distance = getattr(detection, "distance_m", None)
        bounds = getattr(detection, "lateral_bounds_m", None)
        if distance is None or bounds is None:
            continue
        forward = _finite(distance)
        if forward is None:
            continue
        try:
            lateral = 0.5 * (float(bounds[0]) + float(bounds[1]))
        except (TypeError, ValueError, IndexError):
            continue
        if not math.isfinite(lateral):
            continue
        points.append((x0 + c * forward - s * lateral,
                       y0 + s * forward + c * lateral))
    return points


def probe(snapshot: dict[str, Any] | None, bay: Any, *, now: float,
          max_age_s: float = MAX_AGE_S) -> dict[str, Any]:
    """Re-evaluate a snapshot at the control clock; age is the scan's age."""
    if snapshot is None:
        return {"clear": False, "status": STATUS_NO_OBSERVATION,
                "reason": "no_snapshot", "stamp": None, "age_s": None,
                "source": "none", "coverage": None}
    status = str(snapshot.get("status") or STATUS_NO_OBSERVATION)
    reason = str(snapshot.get("reason") or status)
    stamp = _finite(snapshot.get("scan_stamp"))
    age = None if stamp is None else now - stamp
    if status == STATUS_CLEAR:
        if stamp is None:
            status, reason = STATUS_INVALID, "scan_timestamp_missing"
        elif age is not None and age < -FUTURE_TOLERANCE_S:
            status, reason = STATUS_INVALID, "scan_timestamp_future"
        elif age is not None and age > max_age_s:
            status, reason = STATUS_STALE, "scan_older_than_limit"
    return {
        "clear": status == STATUS_CLEAR,
        "status": status,
        "reason": reason,
        "stamp": stamp,
        "age_s": None if age is None else round(age, 4),
        "source": snapshot.get("source"),
        "coverage": snapshot.get("coverage"),
        "points": len(snapshot.get("points") or ()),
        "detections": len(snapshot.get("detections") or ()),
        "fault": snapshot.get("fault", "none"),
        "pose": snapshot.get("pose"),
    }
