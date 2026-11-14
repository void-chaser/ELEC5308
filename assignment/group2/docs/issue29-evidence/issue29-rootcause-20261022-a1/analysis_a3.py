"""Phase A3: error decomposition for the issue #29 false obstacle stop.

Inputs
  probe/probe_record.json   measured camera extrinsics + ground-truth car pose
  probe/camera_frame.png    rendered frame at the r3c stop pose
  r3c ego_trace.jsonl       the recorded detection numbers under test

The script is offline and read-only. It answers, with numbers:
  1. which bbox does the production detector produce for the parked car;
  2. what does GroundPlaneDistanceEstimator report for it, first with the
     adapter defaults (1.40 m / 0.0 rad) and then with the measured extrinsics;
  3. where is the car's true footprint in the ego (planning) frame, and what
     does the corridor test say for each variant.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

from group2_autonomy.core.types import Detection, ImageFrame
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector

HERE = Path(__file__).resolve().parent
PROBE = HERE / "probe" / "probe_record.json"
FRAME = HERE / "probe" / "camera_frame.png"
TRACE = (HERE.parents[1] / "issue21-evidence" / "serial-round-20261022-r3a"
         / "run-normal-F-left-r3c" / "webots" / "ego_trace.jsonl")
REPO = next(p for p in HERE.parents if (p / "pyproject.toml").is_file())

# TeslaModel3Simple.proto (R2025a) boundingObject:
#   Group { children [ Pose { translation 1.37 0 0.21
#                             rotation 1 0 0 1.570796
#                             children [ Box { size 4.5 0.7 1.8 } ] } ] }
# Rotation about x by +90 deg maps local y to z and local z to -y, so in the
# car frame the collision box is 4.5 m (x) by 1.8 m (y) by 0.7 m (z) centred at
# (1.37, 0, 0.21).
CAR_BOX_SIZE = (4.5, 1.8, 0.7)
CAR_BOX_CENTER = (1.37, 0.0, 0.21)

STOP_DISTANCE_M = 5.0
SLOW_DISTANCE_M = 10.0
HALF_WIDTH_M = 1.75
LANE_MARGIN_M = 0.35


def rotation_rows(orientation):
    """Webots getOrientation is row-major; return the 3x3 matrix as rows."""
    return np.array(orientation, dtype=float).reshape(3, 3)


def axes(orientation):
    matrix = rotation_rows(orientation)
    return {"x": matrix[:, 0], "y": matrix[:, 1], "z": matrix[:, 2]}


def to_ego(point_world, ego):
    rel = np.asarray(point_world, dtype=float) - np.asarray(ego["position"], dtype=float)
    frame = axes(ego["orientation"])
    return np.array([rel @ frame["x"], rel @ frame["y"], rel @ frame["z"]])


def to_camera(point_world, camera):
    rel = np.asarray(point_world, dtype=float) - np.asarray(camera["position"], dtype=float)
    frame = axes(camera["orientation"])
    return np.array([rel @ frame["x"], rel @ frame["y"], rel @ frame["z"]])


def project(point_world, camera, focal_px, width, height):
    forward, left, up = to_camera(point_world, camera)
    if forward <= 1e-6:
        return None
    return (width / 2.0 - focal_px * left / forward, height / 2.0 - focal_px * up / forward)


def car_footprint_corners(parked, z_m):
    """World coordinates of the four corners of the car collision box at z_m."""
    position = np.asarray(parked["position"], dtype=float)
    frame = axes(parked["orientation"])
    half_x, half_y = CAR_BOX_SIZE[0] / 2.0, CAR_BOX_SIZE[1] / 2.0
    centre_x, centre_y = CAR_BOX_CENTER[0], CAR_BOX_CENTER[1]
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            local = np.array([centre_x + sx * half_x, centre_y + sy * half_y, 0.0])
            world = position + local[0] * frame["x"] + local[1] * frame["y"]
            world[2] = z_m
            corners.append(world)
    return corners


def bbox_of(points, camera, focal_px, width, height):
    us, vs = [], []
    for point in points:
        projected = project(point, camera, focal_px, width, height)
        if projected is None:
            continue
        us.append(projected[0])
        vs.append(projected[1])
    if not us:
        return None
    return {
        "x_min": min(us), "x_max": max(us), "y_min": min(vs), "y_max": max(vs),
        "clipped": bool(min(us) < 0.0 or max(us) > width or min(vs) < 0.0 or max(vs) > height),
    }


def estimator_for(height_m, pitch_rad, camera):
    horizontal = float(camera["fov_rad"])
    vertical = 2.0 * math.atan((camera["height"] / camera["width"]) * math.tan(horizontal / 2.0))
    return GroundPlaneDistanceEstimator(
        camera_height_m=height_m,
        vertical_fov_rad=vertical,
        horizontal_fov_rad=horizontal,
        camera_pitch_rad=pitch_rad,
    )


def inverse_row(distance_m, height_m, pitch_rad, camera):
    """Pixel row that a given production distance estimate came from."""
    horizontal = float(camera["fov_rad"])
    vertical = 2.0 * math.atan((camera["height"] / camera["width"]) * math.tan(horizontal / 2.0))
    focal_y = camera["height"] / (2.0 * math.tan(vertical / 2.0))
    ground_angle = math.atan(height_m / distance_m)
    return camera["height"] / 2.0 + focal_y * math.tan(ground_angle - pitch_rad)


def inverse_columns(distance_m, lateral_bounds, camera):
    horizontal = float(camera["fov_rad"])
    focal_x = camera["width"] / (2.0 * math.tan(horizontal / 2.0))
    columns = [camera["width"] / 2.0 - float(value) * focal_x / distance_m for value in lateral_bounds]
    return sorted(columns)


def trace_record(simulation_time_s: float) -> dict:
    best = None
    with TRACE.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if best is None or abs(row["simulation_time_s"] - simulation_time_s) < abs(
                    best["simulation_time_s"] - simulation_time_s):
                best = row
            elif row["simulation_time_s"] > simulation_time_s + 1.0:
                break
    return best


def corridor_test(distance_m, lateral_bounds, path, half_width_m=HALF_WIDTH_M,
                  margin_m=LANE_MARGIN_M) -> dict:
    """Replicate BasicPlanner._obstacle_overlaps_path for one detection."""
    x = float(distance_m)
    segments = [(a, b) for a, b in zip(path, path[1:])
                if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]]
    if not segments:
        return {"overlap": True, "reason": "no path segment at station (fail closed)"}
    a, b = segments[0]
    y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])
    width = half_width_m + margin_m
    left, right = lateral_bounds[1], lateral_bounds[0]
    return {
        "overlap": bool(right >= y - width and left <= y + width),
        "station_x_m": x, "path_y_m": y, "corridor_min_m": y - width, "corridor_max_m": y + width,
        "object_min_m": float(lateral_bounds[0]), "object_max_m": float(lateral_bounds[1]),
        "clearance_m": float(max(lateral_bounds[0] - (y + width), (y - width) - lateral_bounds[1])),
    }


def main() -> int:
    probe = json.loads(PROBE.read_text(encoding="utf-8"))
    camera = probe["camera"]
    ego = probe["ego"]
    parked = probe["parked_car"]
    width, height = camera["width"], camera["height"]
    focal = width / (2.0 * math.tan(float(camera["fov_rad"]) / 2.0))

    out = {
        "measured_extrinsics": {
            "camera_above_road_m": camera["position"][2],
            "camera_in_ego_frame": probe["camera_in_ego_frame"],
            "camera_pitch_rad": probe["camera_axis_in_ego_frame"]["x"]["pitch_down_rad"],
            "camera_yaw_rad": probe["camera_axis_in_ego_frame"]["x"]["yaw_rad"],
            "adapter_defaults": {"camera_height_m": 1.40, "camera_pitch_rad": 0.0},
            "horizontal_fov_rad": float(camera["fov_rad"]),
            "focal_length_px": focal,
        },
        "parked_car": {
            "node_position_ego_frame": probe["parked_in_ego_frame"],
            "collision_box_size": CAR_BOX_SIZE,
            "collision_box_center": CAR_BOX_CENTER,
        },
    }

    # --- 1. production detector on the rendered frame -----------------------
    image_bgr = cv2.imread(str(FRAME), cv2.IMREAD_COLOR)
    image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
    vertical = 2.0 * math.atan((height / width) * math.tan(float(camera["fov_rad"]) / 2.0))
    frame = ImageFrame(
        image=image_rgb, timestamp=0.0, frame_id=0,
        camera_info={
            "width": width, "height": height, "projection_model": "perspective",
            "horizontal_fov_rad": float(camera["fov_rad"]), "vertical_fov_rad": vertical,
            "camera_height_m": 1.40, "camera_pitch_rad": 0.0,
        },
    )
    detector = YOLOObjectDetector(model_name=str(REPO / "yolo26n.pt"),
                                 confidence_threshold=0.30, nms_iou_threshold=0.40,
                                 image_size=1280)
    detections = detector.detect(frame)
    production = estimator_for(1.40, 0.0, camera)
    measured = estimator_for(camera["position"][2], 0.0, camera)
    rows = []
    for detection in detections:
        prod = production.estimate(detection, image_height_px=height, image_width_px=width)
        meas = measured.estimate(detection, image_height_px=height, image_width_px=width)
        rows.append({
            "class_name": detection.class_name,
            "confidence": round(detection.confidence, 4),
            "bbox": [round(v, 2) for v in detection.bounding_box],
            "production_distance_m": None if prod.distance_m is None else round(prod.distance_m, 3),
            "production_lateral_m": None if prod.lateral_bounds_m is None
            else [round(v, 3) for v in prod.lateral_bounds_m],
            "measured_distance_m": None if meas.distance_m is None else round(meas.distance_m, 3),
            "measured_lateral_m": None if meas.lateral_bounds_m is None
            else [round(v, 3) for v in meas.lateral_bounds_m],
        })
    out["production_detections_on_probe_frame"] = rows

    # --- 2. what the r3c trace recorded at the stop ------------------------
    row = trace_record(32.37)
    nearest = row["speed_limit_sources"]["obstacle_nearest"]
    path = [tuple(point) for point in row["planned_local_path_m"]]
    out["r3c_at_32_37_s"] = {
        "ego_position_xy_m": row["ego_position_xy_m"],
        "ego_heading_rad": row["ego_heading_rad"],
        "obstacle_nearest": nearest,
        "planned_local_path_m": path,
        "target_speed_mps": row["target_speed_mps"],
        "obstacles_mps": row["speed_limit_sources"]["obstacles_mps"],
        "reconstructed_bbox_from_trace": {
            "y_max_row": round(inverse_row(nearest["distance_m"], 1.40, 0.0, camera), 2),
            "x_columns": [round(v, 2) for v in
                          inverse_columns(nearest["distance_m"], nearest["lateral_bounds_m"], camera)],
        },
        "corridor_test_with_recorded_values": corridor_test(
            nearest["distance_m"], nearest["lateral_bounds_m"], path),
    }

    # --- 3. ground truth footprint in the ego frame ------------------------
    corners = car_footprint_corners(parked, z_m=0.26)  # collision-box underside
    ground_corners = car_footprint_corners(parked, z_m=0.0)  # wheels on the road
    ego_points = [to_ego(corner, ego) for corner in corners]
    out["truth_footprint_ego_frame"] = {
        "corners_forward_left_m": [[round(float(p[0]), 3), round(float(p[1]), 3)]
                                   for p in sorted(ego_points, key=lambda p: p[0])],
        "nearest_forward_m": round(float(min(p[0] for p in ego_points)), 3),
        "lateral_span_at_nearest_m": None,
        "camera_range_to_nearest_m": None,
    }
    nearest_point = min(ego_points, key=lambda p: p[0])
    out["truth_footprint_ego_frame"]["lateral_span_at_nearest_m"] = round(float(nearest_point[1]), 3)
    out["truth_footprint_ego_frame"]["camera_range_to_nearest_m"] = round(
        float(math.hypot(nearest_point[0] - probe["camera_in_ego_frame"]["forward_m"],
                         nearest_point[1] - probe["camera_in_ego_frame"]["left_m"])), 3)

    out["truth_projected_bbox"] = {
        "collision_box_visible_rows": bbox_of(corners, camera, focal, width, height),
        "wheel_contact_rows": bbox_of(ground_corners, camera, focal, width, height),
    }

    # --- 4. the cross section of the truth footprint at the recorded station
    # The car is a rectangle in the ego frame; sample it densely and report the
    # lateral interval of the points whose forward distance is within +-0.05 m
    # of the recorded distance_m.
    samples = []
    for sx in np.linspace(-1.0, 1.0, 120):
        for sy in np.linspace(-1.0, 1.0, 120):
            local = np.array([CAR_BOX_CENTER[0] + sx * CAR_BOX_SIZE[0] / 2.0,
                              CAR_BOX_CENTER[1] + sy * CAR_BOX_SIZE[1] / 2.0, 0.0])
            frame_axes = axes(parked["orientation"])
            world = np.asarray(parked["position"], dtype=float) \
                + local[0] * frame_axes["x"] + local[1] * frame_axes["y"]
            world[2] = 0.14
            samples.append(to_ego(world, ego))
    samples = np.asarray(samples)
    station = float(nearest["distance_m"])
    band = samples[np.abs(samples[:, 0] - station) <= 0.06]
    out["truth_cross_section_at_recorded_station"] = {
        "station_m": station,
        "points_in_band": int(band.shape[0]),
        "lateral_span_m": [round(float(band[:, 1].min()), 3), round(float(band[:, 1].max()), 3)]
        if band.shape[0] else None,
        "corridor_test_truth_at_that_station": (
            corridor_test(station, [float(band[:, 1].min()), float(band[:, 1].max())], path)
            if band.shape[0] else {"overlap": False, "reason": "car absent at that station"}),
    }
    nearest_station = float(samples[:, 0].min())
    band2 = samples[np.abs(samples[:, 0] - nearest_station) <= 0.06]
    out["truth_cross_section_at_nearest_station"] = {
        "station_m": round(nearest_station, 3),
        "lateral_span_m": [round(float(band2[:, 1].min()), 3), round(float(band2[:, 1].max()), 3)],
        "corridor_test_truth": corridor_test(nearest_station,
                                            [float(band2[:, 1].min()), float(band2[:, 1].max())], path),
    }

    def _json_default(value):
        if isinstance(value, (np.bool_, bool)):
            return bool(value)
        if isinstance(value, (np.floating, np.integer)):
            return float(value)
        if isinstance(value, np.ndarray):
            return value.tolist()
        raise TypeError(type(value).__name__)

    (HERE / "a3_decomposition.json").write_text(
        json.dumps(out, indent=2, default=_json_default) + chr(10), encoding="utf-8")
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
