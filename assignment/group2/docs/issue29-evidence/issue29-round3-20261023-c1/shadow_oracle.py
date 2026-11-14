"""Offline oracle for the issue #29 round-3 lidar shadow runs.

The shadow runs recorded the raw lidar scan per cycle and nothing consumed it.
This script compares that scan with Supervisor ground truth (an oracle only):

1. Extrinsics: cast every beam against the true collision boxes of the named
   registered actor, restricted to the boxes that intersect the lidar plane
   (the lidar is a single horizontal layer at 0.7888 m above the road, so on a
   Tesla only the cabin box is in its plane and on a Lincoln the lower box top
   is 9 mm above it). Report the unsigned distance from the measured nearest
   return to the true surface, per cycle.
2. Clutter: count the cycles whose in-corridor returns cannot be attributed to
   any registered actor, cluster them, and report where they are.

The actor poses come from shadow_actor_poses_s1.json, a small extract of the
run's own Supervisor truth stream (publisher_packets.jsonl stays on the
workstation). The ego pose and the planned path come from the trace.

Usage (repo root, elec5308 interpreter):

    python shadow_oracle.py --trace <run>/ego_trace.jsonl \
        --actor-poses shadow_actor_poses_s1.json \
        --actor GRID_PARKED_006 --label s1 --out shadow_oracle_s1.json
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import pathlib
import sys

# Collision boxes of the five parked-vehicle protos, copied from the Webots
# R2025a protos. Each entry is (size_xyz, pose_translation, axis, angle).
PROTO_BOXES = {
    "ToyotaPriusSimple": [
        ((1.8, 1.4, 4.2), (1.4, 0.0, 0.6), (0.57735, 0.57735, 0.57735), 2.094395),
    ],
    "TeslaModel3Simple": [
        ((4.5, 0.7, 1.8), (1.37, 0.0, 0.21), (1.0, 0.0, 0.0), 1.570796),
        ((2.9, 0.7, 1.5), (0.68, 0.0, 0.76), (1.0, 0.0, 0.0), 1.570796),
    ],
    "LincolnMKZSimple": [
        ((1.8, 0.8, 4.9), (1.44, 0.0, 0.3), (-0.569496, 0.569497, 0.592745), -2.071459),
        ((1.6, 0.5, 2.0), (1.44, 0.0, 0.85), (-0.577349, 0.577351, 0.577351), -2.094397),
    ],
    "RangeRoverSportSVRSimple": [
        ((1.8, 0.8, 4.5), (1.25, 0.0, 0.35), (-0.581161, -0.581161, -0.569652), -2.10598),
        ((2.7, 1.5, 0.75), (0.6, 0.0, 0.85), (0.0, 0.0, 1.0), 0.0),
    ],
    "CitroenCZeroSimple": [
        ((3.3, 1.4, 1.5), (1.25, 0.0, 0.5), (0.0, 0.0, 1.0), 0.0),
    ],
}

LIDAR_HEIGHT_M = 0.3388 + 0.45
CORRIDOR_HALF_WIDTH_M = 1.75 + 0.35
MAX_RANGE_M = 25.0
NEAR_ACTOR_RANGE_M = 30.0
ATTRIBUTION_TOLERANCE_M = 0.30
CONFIRMED_TOLERANCE_M = 0.15
TANGENT_EXTENSION_M = 10.0 + 3.6775


def rotation_matrix(axis, angle):
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    return (
        (x * x * one_c + c, x * y * one_c - z * s, x * z * one_c + y * s),
        (y * x * one_c + z * s, y * y * one_c + c, y * z * one_c - x * s),
        (z * x * one_c - y * s, z * y * one_c + x * s, z * z * one_c + c),
    )


def box_aabb(size, translation, axis, angle):
    half = [value / 2.0 for value in size]
    matrix = rotation_matrix(axis, angle) if angle else ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    corners = []
    for sx, sy, sz in itertools.product((-1, 1), repeat=3):
        local = (sx * half[0], sy * half[1], sz * half[2])
        corners.append(tuple(
            sum(matrix[row][column] * local[column] for column in range(3))
            + translation[row]
            for row in range(3)
        ))
    low = [min(corner[index] for corner in corners) for index in range(3)]
    high = [max(corner[index] for corner in corners) for index in range(3)]
    return low, high


def footprints(proto):
    """Rectangles (rear, front, half_width) of the boxes at the lidar plane."""
    rectangles = []
    for size, translation, axis, angle in PROTO_BOXES[proto]:
        low, high = box_aabb(size, translation, axis, angle)
        if high[2] < LIDAR_HEIGHT_M or low[2] > LIDAR_HEIGHT_M:
            continue
        rectangles.append((low[0], high[0], max(abs(low[1]), abs(high[1]))))
    if not rectangles:
        raise SystemExit(f"{proto} has no collision box at the lidar height")
    return tuple(rectangles)


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return x * c - y * s, x * s + y * c


def polygons_vehicle_frame(actor, ego_xy, ego_heading):
    heading = actor["yaw_rad"] - ego_heading
    dx = actor["x_m"] - ego_xy[0]
    dy = actor["y_m"] - ego_xy[1]
    ax, ay = rotate(dx, dy, -ego_heading)
    polygons = []
    for rear, front, half_width in footprints(actor["proto"]):
        corners = []
        for local_x, local_y in ((rear, -half_width), (front, -half_width),
                                 (front, half_width), (rear, half_width)):
            px, py = rotate(local_x, local_y, heading)
            corners.append((ax + px, ay + py))
        polygons.append(tuple(corners))
    return polygons


def ray_polygon_range(origin, angle, polygon):
    """Distance from the lidar origin to the first polygon edge along the ray.

    Both the ray and the polygon live in the vehicle frame, and the beam angles
    are lidar-frame azimuths, so the ray starts at the mounting point, not at
    the origin of the vehicle frame.
    """
    ox, oy = origin
    dx, dy = math.cos(angle), math.sin(angle)
    best = None
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        ex, ey = x2 - x1, y2 - y1
        denominator = dx * ey - dy * ex
        if abs(denominator) < 1e-12:
            continue
        qx, qy = x1 - ox, y1 - oy
        t = (qx * ey - qy * ex) / denominator
        u = (qx * dy - qy * dx) / denominator
        if t > 1e-6 and -1e-9 <= u <= 1.0 + 1e-9 and (best is None or t < best):
            best = t
    return best


def distance_to_polygon(point, polygon):
    px, py = point
    best = None
    count = len(polygon)
    inside = True
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        ex, ey = x2 - x1, y2 - y1
        length_sq = ex * ex + ey * ey
        if length_sq > 0.0:
            t = max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / length_sq))
            qx, qy = x1 + t * ex, y1 + t * ey
            distance = math.hypot(px - qx, py - qy)
            if best is None or distance < best:
                best = distance
        if ex * (py - y1) - ey * (px - x1) < 0.0:
            inside = False
    if inside:
        return 0.0
    return best


def point_inside_polygon(point, polygon):
    px, py = point
    sign = 0
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        cross = (x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)
        if abs(cross) < 1e-12:
            continue
        current = 1 if cross > 0 else -1
        if sign == 0:
            sign = current
        elif current != sign:
            return False
    return True


def distance_to_surface(point, polygons):
    return min(distance_to_polygon(point, polygon) for polygon in polygons)


def path_polyline(path):
    points = [(float(p[0]), float(p[1])) for p in path or ()]
    if len(points) < 2:
        return ()
    (x1, y1), (x2, y2) = points[-2], points[-1]
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return tuple(points)
    ux, uy = dx / length, dy / length
    return tuple(points) + ((x2 + ux * TANGENT_EXTENSION_M, y2 + uy * TANGENT_EXTENSION_M),)


def point_to_polyline_distance(point, polyline):
    best = None
    for index in range(len(polyline) - 1):
        x1, y1 = polyline[index]
        x2, y2 = polyline[index + 1]
        ex, ey = x2 - x1, y2 - y1
        length_sq = ex * ex + ey * ey
        if length_sq <= 0.0:
            px, py = x1, y1
        else:
            t = max(0.0, min(1.0, ((point[0] - x1) * ex + (point[1] - y1) * ey) / length_sq))
            px, py = x1 + t * ex, y1 + t * ey
        distance = math.hypot(point[0] - px, point[1] - py)
        if best is None or distance < best:
            best = distance
    return best


def scan_points(scan):
    points = []
    for index, millimetres in enumerate(scan["range_mm"]):
        if millimetres is None:
            continue
        distance = millimetres / 1000.0
        if distance > MAX_RANGE_M:
            continue
        angle = scan["angle_min_rad"] + index * scan["angle_increment_rad"]
        points.append((
            index,
            scan["mount_forward_m"] + distance * math.cos(angle),
            distance * math.sin(angle),
            distance,
            angle,
        ))
    return points


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", required=True)
    parser.add_argument("--actor-poses", required=True)
    parser.add_argument("--actor", required=True)
    parser.add_argument("--label", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    rows = [json.loads(line) for line in pathlib.Path(args.trace).open(encoding="utf-8")
            if line.strip()]
    truth = json.loads(pathlib.Path(args.actor_poses).read_text(encoding="utf-8"))
    actors = truth["actors"]
    target = args.actor
    if target not in actors:
        raise SystemExit(f"{target} is not a registered actor")

    surface_errors = []
    signed_residuals = []
    counts = {"confirmed": 0, "occluded_by_actor": 0, "occluded_unexplained": 0,
              "missing_surface": 0}
    attribution_cycles = 0
    first_visible = None
    last_visible = None
    nearest_seen = None
    clutter_cycles = 0
    unexplained_total = 0
    unexplained_beams = 0
    penetration_cycles = 0
    positions = {}
    clutter_examples = []

    for row in rows:
        scan = row.get("lidar_scan")
        if not scan:
            continue
        ego_xy = row["ego_position_xy_m"]
        ego_heading = row["ego_heading_rad"]
        origin = (scan["mount_forward_m"], scan["mount_left_m"])
        points = scan_points(scan)
        if not points:
            continue

        near = {}
        for actor_id, actor in actors.items():
            distance = math.hypot(actor["x_m"] - ego_xy[0], actor["y_m"] - ego_xy[1])
            if distance <= NEAR_ACTOR_RANGE_M:
                near[actor_id] = polygons_vehicle_frame(actor, ego_xy, ego_heading)

        target_polygons = near.get(target)
        confirmed = []
        if target_polygons:
            for index, forward, lateral, measured, angle in points:
                predicted = min(
                    (value for value in
                     (ray_polygon_range(origin, angle, polygon) for polygon in target_polygons)
                     if value is not None),
                    default=None,
                )
                if predicted is None or predicted > MAX_RANGE_M:
                    continue
                residual = measured - predicted
                if residual < -CONFIRMED_TOLERANCE_M:
                    explained_by_actor = False
                    for other_id, other_polygons in near.items():
                        if other_id == target:
                            continue
                        for polygon in other_polygons:
                            other = ray_polygon_range(origin, angle, polygon)
                            if other is not None and abs(other - measured) <= CONFIRMED_TOLERANCE_M:
                                explained_by_actor = True
                                break
                        if explained_by_actor:
                            break
                    counts["occluded_by_actor" if explained_by_actor else "occluded_unexplained"] += 1
                    continue
                if residual > CONFIRMED_TOLERANCE_M:
                    counts["missing_surface"] += 1
                    continue
                counts["confirmed"] += 1
                signed_residuals.append(residual)
                confirmed.append((
                    predicted,
                    (forward, lateral),
                    (scan["mount_forward_m"] + predicted * math.cos(angle),
                     predicted * math.sin(angle)),
                ))
        if len(confirmed) >= 3:
            attribution_cycles += 1
            if first_visible is None:
                first_visible = float(scan["timestamp_s"])
            last_visible = float(scan["timestamp_s"])
            nearest = min(confirmed, key=lambda item: item[0])
            error = math.hypot(nearest[1][0] - nearest[2][0],
                               nearest[1][1] - nearest[2][1])
            surface_errors.append(error)
            nearest_seen = {
                "simulation_time_s": float(scan["timestamp_s"]),
                "measured_point_m": [nearest[1][0], nearest[1][1]],
                "predicted_point_m": [nearest[2][0], nearest[2][1]],
                "error_m": error,
                "predicted_range_m": nearest[0],
            }

        polyline = path_polyline(row.get("planned_local_path_m"))
        # A cycle in which the lidar origin is already inside an actor's
        # collision box is a penetration: the range image then shows the inside
        # of a body, which no ray model can attribute. Such cycles are counted
        # separately instead of being reported as clutter.
        if polyline and any(
            point_inside_polygon(origin, polygon)
            for polygons in near.values() for polygon in polygons
        ):
            penetration_cycles += 1
            polyline = ()
        if polyline:
            explained = [False] * len(scan["range_mm"])
            for index, forward, lateral, measured, angle in points:
                for polygons in near.values():
                    hit = False
                    for polygon in polygons:
                        predicted = ray_polygon_range(origin, angle, polygon)
                        if predicted is not None and abs(predicted - measured) <= CONFIRMED_TOLERANCE_M:
                            hit = True
                            break
                    if hit:
                        explained[index] = True
                        break
                if not explained[index]:
                    unexplained_beams += 1
                    bucket = (int(round(forward)), int(round(lateral)))
                    positions[bucket] = positions.get(bucket, 0) + 1
            clusters = []
            current = []
            for index, forward, lateral, measured, angle in points:
                if explained[index]:
                    if current:
                        clusters.append(current)
                        current = []
                    continue
                if point_to_polyline_distance((forward, lateral), polyline) <= CORRIDOR_HALF_WIDTH_M:
                    if current and index == current[-1][0] + 1:
                        current.append((index, forward, lateral, measured))
                    else:
                        if current:
                            clusters.append(current)
                        current = [(index, forward, lateral, measured)]
            if current:
                clusters.append(current)
            clusters = [cluster for cluster in clusters if len(cluster) >= 2]
            if clusters:
                clutter_cycles += 1
                unexplained_total += sum(len(cluster) for cluster in clusters)
                if len(clutter_examples) < 10:
                    clutter_examples.append({
                        "simulation_time_s": float(scan["timestamp_s"]),
                        "clusters": [
                            {
                                "beam_count": len(cluster),
                                "first_beam_m": [cluster[0][1], cluster[0][2]],
                                "nearest_range_m": min(item[3] for item in cluster),
                            }
                            for cluster in clusters[:4]
                        ],
                    })

    def percentile(values, fraction):
        if not values:
            return None
        ordered = sorted(values)
        index = min(len(ordered) - 1, max(0, int(round(fraction * (len(ordered) - 1)))))
        return ordered[index]

    report = {
        "label": args.label,
        "trace": args.trace,
        "actor": target,
        "proto": actors[target]["proto"],
        "footprints_at_lidar_height_m": [
            {"rear": rear, "front": front, "half_width": half}
            for rear, front, half in footprints(actors[target]["proto"])
        ],
        "scan_cycles": sum(1 for row in rows if row.get("lidar_scan")),
        "attribution_cycles": attribution_cycles,
        "first_visible_s": first_visible,
        "last_visible_s": last_visible,
        "nearest_point_error_m": {
            "count": len(surface_errors),
            "median": percentile(surface_errors, 0.5),
            "p90": percentile(surface_errors, 0.9),
            "max": max(surface_errors) if surface_errors else None,
            "mean": (sum(surface_errors) / len(surface_errors)) if surface_errors else None,
        },
        "range_residual_m": {
            "count": len(signed_residuals),
            "median": percentile(signed_residuals, 0.5),
            "p90": percentile(signed_residuals, 0.9),
            "min": min(signed_residuals) if signed_residuals else None,
            "max": max(signed_residuals) if signed_residuals else None,
        },
        "beam_confusion": counts,
        "penetration_cycles": penetration_cycles,
        "clutter_cycles": clutter_cycles,
        "clutter_points": unexplained_total,
        "unexplained_beams_total": unexplained_beams,
        "unexplained_beam_buckets": [
            {"forward_m": key[0], "lateral_m": key[1], "beams": value}
            for key, value in sorted(positions.items(), key=lambda item: -item[1])[:12]
        ],
        "clutter_examples": clutter_examples,
        "nearest_seen": nearest_seen,
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=2)[:4500])
    return 0


if __name__ == "__main__":
    sys.exit(main())