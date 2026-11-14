"""B2 offline preview: would the fail-closed near-field rule stop the ego for
the parked car GRID_PARKED_006 while it drives past it?

Uses the previous round's recorded ego poses (post-fix run, ego drives past the
car) plus the car's true collision box, projects it with the measured camera and
evaluates candidate rule variants. No Webots, no detector.

Usage: python b2_preview.py <trace.jsonl> <out.json>
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent

# Parked car (group2_city_demo.wbt:3259-3264, TeslaModel3Simple).
PARKED_POSITION = np.array([-158.75, -61.0, 0.4], dtype=float)
PARKED_YAW = 1.5708
# Collision box: Pose { translation 1.37 0 0.21 rotation 1 0 0 1.570796 }
# Box { size 4.5 0.7 1.8 }  ->  car frame x +-2.25 about 1.37, y +-0.9, z +-0.35
BOX_CENTRE = (1.37, 0.0, 0.21)
BOX_HALF = (2.25, 0.9, 0.35)

ROAD_Z = 0.021
CAMERA_HEIGHT_M = 1.7178
CAMERA_FORWARD_M = 1.72
HFOV_RAD = 1.0
IMAGE_W, IMAGE_H = 320, 180
FOCAL = IMAGE_W / (2.0 * math.tan(HFOV_RAD / 2.0))
VFOV = 2.0 * math.atan((IMAGE_H / IMAGE_W) * math.tan(HFOV_RAD / 2.0))

STOP_DISTANCE_M = 5.0
SLOW_DISTANCE_M = 10.0
HALF_WIDTH_M = 1.75
LANE_MARGIN_M = 0.35
BODY_HALF_WIDTH_M = 0.865
FRONT_BUMPER_M = 3.6775


def car_axes(yaw: float):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c, s, 0.0]), np.array([-s, c, 0.0]), np.array([0.0, 0.0, 1.0])


def box_corners() -> list[np.ndarray]:
    ex, ey, ez = car_axes(PARKED_YAW)
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for z_local in (0.26, 0.96):
                local = np.array([BOX_CENTRE[0] + sx * BOX_HALF[0],
                                  BOX_CENTRE[1] + sy * BOX_HALF[1], 0.0])
                world = PARKED_POSITION + local[0] * ex + local[1] * ey
                world[2] = z_local
                corners.append(world)
    # wheel contact patch on the road
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            local = np.array([BOX_CENTRE[0] + sx * BOX_HALF[0],
                              BOX_CENTRE[1] + sy * BOX_HALF[1], 0.0])
            world = PARKED_POSITION + local[0] * ex + local[1] * ey
            world[2] = ROAD_Z
            corners.append(world)
    return corners


CORNERS = box_corners()


def ego_frame(ego_xy, heading: float):
    fx, fy = math.cos(heading), math.sin(heading)
    lx, ly = -math.sin(heading), math.cos(heading)
    return np.array([ego_xy[0], ego_xy[1], 0.0]), np.array([fx, fy, 0.0]), np.array([lx, ly, 0.0])


def project_bbox(origin_camera, fx, fy, lx, ly):
    us, vs = [], []
    for corner in CORNERS:
        rel = corner - origin_camera
        depth = float(rel @ fx)
        if depth <= 1e-6:
            continue
        left = float(rel @ lx)
        up = float(rel[2])
        us.append(IMAGE_W / 2.0 - FOCAL * left / depth)
        vs.append(IMAGE_H / 2.0 - FOCAL * up / depth)
    if not us:
        return None
    return {"x_min": min(us), "x_max": max(us), "y_min": min(vs), "y_max": max(vs)}


def footprint_in_ego(ego_origin, fx, fy, lx, ly):
    points = []
    for corner in CORNERS:
        rel = corner - ego_origin
        points.append((float(rel @ fx), float(rel @ lx)))
    forwards = [p[0] for p in points]
    laterals = [p[1] for p in points]
    return min(forwards), max(forwards), min(laterals), max(laterals)


def corridor_at(path, station: float, half_width: float):
    """Lateral centre of the planned path at a forward station (extrapolated)."""
    if len(path) < 2:
        return None
    points = sorted((float(x), float(y)) for x, y in path)
    if station < points[0][0]:
        x0, y0 = points[0]
        x1, y1 = points[1]
        slope = (y1 - y0) / (x1 - x0) if x1 != x0 else 0.0
        return y0 + (station - x0) * slope
    if station > points[-1][0]:
        x0, y0 = points[-2]
        x1, y1 = points[-1]
        slope = (y1 - y0) / (x1 - x0) if x1 != x0 else 0.0
        return y1 + (station - x1) * slope
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x0 - 1e-9 <= station <= x1 + 1e-9:
            if x1 - x0 <= 1e-9:
                return y0
            ratio = (station - x0) / (x1 - x0)
            return y0 + ratio * (y1 - y0)
    return points[-1][1]


def wedge_overlap(path, k_min: float, k_max: float, stations, half_width: float):
    """Does the wedge [k_min*d, k_max*d] meet the corridor at any station?"""
    hits = []
    for station in stations:
        depth = station - CAMERA_FORWARD_M
        if depth <= 0.0:
            continue
        lo, hi = sorted((k_min * depth, k_max * depth))
        centre = corridor_at(path, station, half_width)
        if centre is None:
            return True, None
        if hi >= centre - (half_width + LANE_MARGIN_M) and lo <= centre + (half_width + LANE_MARGIN_M):
            hits.append({"station_m": round(station, 3), "object_lateral_m": [round(lo, 3), round(hi, 3)],
                         "corridor_m": [round(centre - half_width - LANE_MARGIN_M, 3),
                                        round(centre + half_width + LANE_MARGIN_M, 3)]})
    return bool(hits), hits


def main(argv: list[str]) -> int:
    trace = Path(argv[1])
    out_path = Path(argv[2])
    rows = [json.loads(line) for line in trace.open(encoding="utf-8")]
    result = {
        "trace": str(trace),
        "parked_car_world": PARKED_POSITION.tolist(),
        "parked_car_yaw_rad": PARKED_YAW,
        "collision_box": {"size": [4.5, 1.8, 0.7], "centre": list(BOX_CENTRE)},
        "camera": {"height_m": CAMERA_HEIGHT_M, "forward_m": CAMERA_FORWARD_M,
                   "hfov_rad": HFOV_RAD, "image_px": [IMAGE_W, IMAGE_H]},
        "cycles": [],
    }
    for index, row in enumerate(rows):
        stamp = float(row["simulation_time_s"])
        if not 27.0 <= stamp <= 37.0:
            continue
        ego_xy = row["ego_position_xy_m"]
        heading = float(row["ego_heading_rad"])
        origin, fx, fy = ego_frame(ego_xy, heading)
        lx, ly = fy, np.array([-math.sin(heading), math.cos(heading), 0.0])
        origin_camera = origin + CAMERA_FORWARD_M * fx + CAMERA_HEIGHT_M * np.array([0.0, 0.0, 1.0])
        bbox = project_bbox(origin_camera, fx, fy, lx, ly)
        nearest_f, far_f, near_l, far_l = footprint_in_ego(origin, fx, fy, lx, ly)
        entry = {
            "index": index,
            "simulation_time_s": round(stamp, 3),
            "ego_speed_mps": round(float(row["ego_speed_mps"]), 3),
            "planner_state": row.get("planner_state"),
            "true_footprint": {"forward_min_m": round(nearest_f, 3),
                               "forward_max_m": round(far_f, 3),
                               "lateral_span_m": [round(near_l, 3), round(far_l, 3)]},
            "path": [[round(float(p[0]), 3), round(float(p[1]), 3)]
                     for p in (row.get("planned_local_path_m") or [])],
        }
        if bbox is None:
            entry["visible"] = False
            entry["bbox_px"] = None
        else:
            clipped = [max(bbox["x_min"], 0.0), max(bbox["y_min"], 0.0),
                       min(bbox["x_max"], IMAGE_W - 1.0), min(bbox["y_max"], IMAGE_H - 1.0)]
            visible = clipped[2] > clipped[0] and clipped[3] > clipped[1]
            entry["bbox_px"] = [round(v, 2) for v in bbox.values()]
            entry["bbox_clipped_px"] = [round(v, 2) for v in clipped]
            entry["visible"] = bool(visible)
            entry["bottom_clipped"] = bool(bbox["y_max"] > IMAGE_H - 1)
            entry["left_clipped"] = bool(bbox["x_min"] < 0.0)
            entry["right_clipped"] = bool(bbox["x_max"] > IMAGE_W - 1)
            if visible:
                u_min, u_max = clipped[0], clipped[2]
                centre_px = IMAGE_W / 2.0
                k_max = (centre_px - u_min) / FOCAL
                k_min = (centre_px - u_max) / FOCAL
                depth_sat = CAMERA_HEIGHT_M / math.tan(VFOV / 2.0)
                distance_sat = depth_sat + CAMERA_FORWARD_M
                entry["wedge_k"] = [round(k_min, 4), round(k_max, 4)]
                entry["distance_upper_m"] = round(distance_sat, 3)
                waypoints = row.get("planned_local_path_m") or [[0.0, 0.0], [10.0, 0.0]]
                if entry["bottom_clipped"]:
                    stations = [i / 8.0 for i in range(0, 65)]
                    stations = [FRONT_BUMPER_M + (distance_sat - FRONT_BUMPER_M) * t
                                for t in (j / 16.0 for j in range(0, 17))]
                    hit, detail = wedge_overlap(waypoints, k_min, k_max, stations, HALF_WIDTH_M)
                    entry["rule_wedge_lane_corridor"] = {"stops": hit, "hits": detail[:3] if detail else None}
                    hit_body, detail_body = wedge_overlap(waypoints, k_min, k_max, stations,
                                                          BODY_HALF_WIDTH_M)
                    entry["rule_wedge_body_corridor"] = {"stops": hit_body,
                                                         "hits": detail_body[:3] if detail_body else None}
                    sat_lo = k_min * depth_sat
                    sat_hi = k_max * depth_sat
                    centre = corridor_at(waypoints, distance_sat, HALF_WIDTH_M)
                    stops_sat = (sat_hi >= centre - (HALF_WIDTH_M + LANE_MARGIN_M)
                                 and sat_lo <= centre + (HALF_WIDTH_M + LANE_MARGIN_M))
                    entry["rule_sat_bounds_lane_corridor"] = {"stops": bool(stops_sat),
                                                              "bounds_m": [round(sat_lo, 3), round(sat_hi, 3)],
                                                              "corridor_m": [round(centre - 2.1, 3), round(centre + 2.1, 3)]}
                else:
                    distance = CAMERA_HEIGHT_M * FOCAL / (clipped[3] - IMAGE_H / 2.0) + CAMERA_FORWARD_M
                    lo = k_min * (distance - CAMERA_FORWARD_M)
                    hi = k_max * (distance - CAMERA_FORWARD_M)
                    centre = corridor_at(waypoints, distance, HALF_WIDTH_M)
                    stops = (hi >= centre - (HALF_WIDTH_M + LANE_MARGIN_M)
                             and lo <= centre + (HALF_WIDTH_M + LANE_MARGIN_M))
                    entry["visible_distance_m"] = round(distance, 3)
                    entry["rule_visible_lane_corridor"] = {"stops": bool(stops),
                                                           "bounds_m": [round(lo, 3), round(hi, 3)],
                                                           "corridor_m": [round(centre - 2.1, 3), round(centre + 2.1, 3)]}
        result["cycles"].append(entry)

    counts = {}
    for cycle in result["cycles"]:
        for key in ("rule_wedge_lane_corridor", "rule_wedge_body_corridor",
                    "rule_sat_bounds_lane_corridor", "rule_visible_lane_corridor"):
            rule = cycle.get(key)
            if isinstance(rule, dict):
                counts.setdefault(key, {"stops": 0, "visible": 0})
                counts[key]["visible"] += 1
                counts[key]["stops"] += int(bool(rule["stops"]))
    result["summary"] = counts
    out_path.write_text(json.dumps(result, indent=2) + chr(10), encoding="utf-8")
    print(json.dumps(counts, indent=2))
    for cycle in result["cycles"]:
        flags = {key: cycle.get(key, {}).get("stops") if isinstance(cycle.get(key), dict) else None
                 for key in ("rule_wedge_lane_corridor", "rule_wedge_body_corridor",
                             "rule_sat_bounds_lane_corridor", "rule_visible_lane_corridor")}
        print(cycle["simulation_time_s"], cycle.get("visible"),
              "clip=" + str(cycle.get("bottom_clipped")),
              "fwd=" + str(cycle["true_footprint"]["forward_min_m"]),
              "lat=" + str(cycle["true_footprint"]["lateral_span_m"]),
              flags)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
