"""Phase A3/A4: error table + verdict matrix + negative control (offline only).

Everything here runs outside Webots. The planner functions called are the real
BasicPlanner methods, so the verdicts below are the production behaviour.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

import analysis_a3 as a3
from group2_autonomy.core.types import Detection, PerceptionResult
from group2_autonomy.planning.basic_planner import BasicPlanner

HERE = Path(__file__).resolve().parent
PROBE = json.loads((HERE / "probe" / "probe_record.json").read_text(encoding="utf-8"))

# ---- measured camera geometry (probe_record.json) ---------------------------
CAMERA_WORLD_Z = PROBE["camera"]["position"][2]
ROAD_SURFACE_Z = 0.021                                   # GRID_ASPHALT spline z
CAMERA_HEIGHT_TRUE = CAMERA_WORLD_Z - ROAD_SURFACE_Z
CAMERA_FORWARD_TRUE = PROBE["camera_in_ego_frame"]["forward_m"]
CAMERA_PITCH_TRUE = PROBE["camera_axis_in_ego_frame"]["x"]["pitch_down_rad"]
ADAPTER_HEIGHT = 1.40
ADAPTER_PITCH = 0.0

HORIZONTAL_FOV = float(PROBE["camera"]["fov_rad"])
IMAGE_W = int(PROBE["camera"]["width"])
IMAGE_H = int(PROBE["camera"]["height"])
FOCAL = IMAGE_W / (2.0 * math.tan(HORIZONTAL_FOV / 2.0))
VERTICAL_FOV = 2.0 * math.atan((IMAGE_H / IMAGE_W) * math.tan(HORIZONTAL_FOV / 2.0))

STOP_DISTANCE_M = 5.0
SLOW_DISTANCE_M = 10.0

# YOLO bbox measured on the probe frame (reproduces the r3c trace to about 1 px).
BBOX = (0.32, 101.09, 115.45, 174.93)


def estimate(height_m, forward_offset_m, bbox=BBOX):
    estimator = a3.estimator_for(height_m, ADAPTER_PITCH, PROBE["camera"])
    detection = Detection(bounding_box=bbox, class_name="vehicle", confidence=0.42)
    result = estimator.estimate(detection, image_height_px=IMAGE_H, image_width_px=IMAGE_W)
    return {
        "camera_depth_m": result.distance_m,
        "ego_forward_m": result.distance_m + forward_offset_m,
        "lateral_m": list(result.lateral_bounds_m),
        "bbox": list(bbox),
    }


def planner_verdict(detection_distance_m, lateral_m, path):
    planner = BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.5,
                           stop_distance_m=STOP_DISTANCE_M, slow_distance_m=SLOW_DISTANCE_M)
    detection = Detection(bounding_box=BBOX, class_name="vehicle", confidence=0.42,
                          distance_m=float(detection_distance_m),
                          lateral_bounds_m=(float(lateral_m[0]), float(lateral_m[1])))
    perception = PerceptionResult(timestamp=0.0, detections=(detection,),
                                  hazard_detections=None)
    overlap = planner._obstacle_overlaps_path(detection, path)
    speed = planner._speed_from_obstacles(perception, path)
    return {"overlaps_path": bool(overlap), "obstacle_speed_mps": round(float(speed), 3),
            "stops": bool(speed == 0.0)}


def extend_path(path, to_m, slope):
    """Linearly continue the path along its final tangent up to to_m."""
    last = path[-1]
    if last[0] >= to_m:
        return path
    return list(path) + [(float(to_m), float(last[1] + (to_m - last[0]) * slope))]


def main() -> int:
    row = a3.trace_record(32.37)
    path = [tuple(p) for p in row["planned_local_path_m"]]
    last_dx = path[-1][0] - path[-2][0]
    last_dy = path[-1][1] - path[-2][1]
    slope = last_dy / last_dx
    nearest = row["speed_limit_sources"]["obstacle_nearest"]

    out: dict = {}
    out["measured"] = {
        "camera_world_z_m": round(CAMERA_WORLD_Z, 4),
        "road_surface_z_m": ROAD_SURFACE_Z,
        "camera_height_above_road_m": round(CAMERA_HEIGHT_TRUE, 4),
        "adapter_published_height_m": ADAPTER_HEIGHT,
        "height_ratio_true_over_published": round(CAMERA_HEIGHT_TRUE / ADAPTER_HEIGHT, 4),
        "camera_forward_offset_m": round(CAMERA_FORWARD_TRUE, 4),
        "camera_pitch_rad": CAMERA_PITCH_TRUE,
        "adapter_published_pitch_rad": ADAPTER_PITCH,
        "focal_length_px": round(FOCAL, 3),
        "vertical_fov_rad": round(VERTICAL_FOV, 6),
        "horizontal_half_angle_deg": round(math.degrees(HORIZONTAL_FOV / 2.0), 2),
    }

    prod = estimate(ADAPTER_HEIGHT, 0.0)
    height_only = estimate(CAMERA_HEIGHT_TRUE, 0.0)
    both = estimate(CAMERA_HEIGHT_TRUE, CAMERA_FORWARD_TRUE)
    offset_only = estimate(ADAPTER_HEIGHT, CAMERA_FORWARD_TRUE)

    parked = PROBE["parked_car"]
    ego = PROBE["ego"]
    corners = a3.car_footprint_corners(parked, 0.26)
    ego_corners = sorted((a3.to_ego(c, ego) for c in corners), key=lambda p: p[0])
    nearest_forward = float(ego_corners[0][0])
    nearest_lateral = float(ego_corners[0][1])
    projected = a3.bbox_of(corners, PROBE["camera"], FOCAL, IMAGE_W, IMAGE_H)

    def depth_from_row(v_row: float, height_m: float) -> float:
        return FOCAL * height_m / (v_row - IMAGE_H / 2.0)

    out["A3_rows"] = {
        "R0_baseline_recorded": {
            "distance_m": round(nearest["distance_m"], 3),
            "lateral_m": [round(v, 3) for v in nearest["lateral_bounds_m"]],
            "bbox_reconstructed": {
                "y_max_row": round(a3.inverse_row(nearest["distance_m"], 1.40, 0.0,
                                                 PROBE["camera"]), 2),
                "x_columns": [round(v, 2) for v in a3.inverse_columns(
                    nearest["distance_m"], nearest["lateral_bounds_m"], PROBE["camera"])]},
        },
        "R1_reference_point": {
            "node_origin_forward_m": round(PROBE["parked_in_ego_frame"]["forward_m"], 3),
            "nearest_face_forward_m": round(nearest_forward, 3),
            "geometric_centre_forward_m": round(nearest_forward + a3.CAR_BOX_SIZE[0] / 2.0, 3),
            "delta_centre_to_nearest_face_m": round(float(a3.CAR_BOX_SIZE[0] / 2.0), 3),
        },
        "R2_camera_to_ego_origin_offset": {
            "forward_m": round(CAMERA_FORWARD_TRUE, 3),
            "distance_without_offset_m": round(prod["camera_depth_m"], 3),
            "distance_with_offset_m": round(both["ego_forward_m"], 3),
            "lateral_effect_m": 0.0,
        },
        "R3_camera_height_calibration": {
            "published_m": ADAPTER_HEIGHT,
            "true_m": round(CAMERA_HEIGHT_TRUE, 4),
            "pitch_published_rad": ADAPTER_PITCH,
            "pitch_true_rad": round(CAMERA_PITCH_TRUE, 6),
            "ratio": round(CAMERA_HEIGHT_TRUE / ADAPTER_HEIGHT, 4),
            "distance_published_m": round(prod["camera_depth_m"], 3),
            "distance_corrected_m": round(height_only["camera_depth_m"], 3),
            "lateral_near_published_m": round(prod["lateral_m"][0], 3),
            "lateral_near_corrected_m": round(height_only["lateral_m"][0], 3),
            "lateral_far_published_m": round(prod["lateral_m"][1], 3),
            "lateral_far_corrected_m": round(height_only["lateral_m"][1], 3),
        },
        "R4_bbox_bottom_edge_error": {
            "yolo_y_max_row": BBOX[3],
            "projected_lowest_row": None if projected is None else round(projected["y_max"], 2),
            "pixel_gap_rows": None if projected is None else round(projected["y_max"] - BBOX[3], 2),
            "depth_bias_m": None if projected is None else round(
                depth_from_row(projected["y_max"], CAMERA_HEIGHT_TRUE)
                - depth_from_row(BBOX[3], CAMERA_HEIGHT_TRUE), 3),
        },
        "R5_image_truncation": {
            "horizontal_half_angle_deg": round(math.degrees(HORIZONTAL_FOV / 2.0), 2),
            "projected_x_min_px": None if projected is None else round(projected["x_min"], 2),
            "projected_x_max_px": None if projected is None else round(projected["x_max"], 2),
            "visible_x_min_px": BBOX[0],
            "clipped_columns": None if projected is None else round(max(0.0, -projected["x_min"]), 2),
            "visible_bbox_centre_col": round((BBOX[0] + BBOX[2]) / 2.0, 2),
            "full_silhouette_centre_col": None if projected is None else round(
                (projected["x_min"] + projected["x_max"]) / 2.0, 2),
            "far_bound_underestimate_m": round(
                (nearest_lateral + a3.CAR_BOX_SIZE[1] / 2.0) - both["lateral_m"][1], 3),
        },
        "R6_corridor_rule": {
            "half_width_m": a3.HALF_WIDTH_M,
            "margin_m": a3.LANE_MARGIN_M,
            "width_m": a3.HALF_WIDTH_M + a3.LANE_MARGIN_M,
            "path_end_m": round(path[-1][0], 3),
            "object_station_m": round(both["ego_forward_m"], 3),
            "path_covered": bool(both["ego_forward_m"] <= path[-1][0]),
            "path_final_tangent_slope": round(slope, 5),
        },
        "R7_truth_geometry": {
            "nearest_face_corner_forward_m": round(nearest_forward, 3),
            "nearest_face_corner_lateral_m": round(nearest_lateral, 3),
            "footprint_corners_forward_left": [[round(float(p[0]), 3), round(float(p[1]), 3)]
                                               for p in ego_corners],
        },
    }

    variants = {
        "V0_baseline_recorded": {"distance_m": nearest["distance_m"],
                                 "lateral_m": list(nearest["lateral_bounds_m"])},
        "V1_R3_height_only": {"distance_m": height_only["ego_forward_m"],
                              "lateral_m": height_only["lateral_m"]},
        "V2_R2_offset_only": {"distance_m": offset_only["ego_forward_m"],
                              "lateral_m": offset_only["lateral_m"]},
        "V3_R2_plus_R3": {"distance_m": both["ego_forward_m"], "lateral_m": both["lateral_m"]},
    }
    matrix = {}
    for name, values in variants.items():
        matrix[name] = {
            "distance_m": round(values["distance_m"], 3),
            "lateral_m": [round(v, 3) for v in values["lateral_m"]],
            "above_stop_threshold": bool(values["distance_m"] > STOP_DISTANCE_M),
            "recorded_path": planner_verdict(values["distance_m"], values["lateral_m"], path),
            "path_extended_to_slow_horizon": planner_verdict(
                values["distance_m"], values["lateral_m"],
                extend_path(path, SLOW_DISTANCE_M + 1.0, slope)),
        }
    matrix["V4_truth_footprint"] = {
        "distance_m": round(nearest_forward, 3),
        "lateral_m": [round(nearest_lateral, 3), round(nearest_lateral, 3)],
        "above_stop_threshold": bool(nearest_forward > STOP_DISTANCE_M),
        "recorded_path": planner_verdict(nearest_forward, [nearest_lateral, nearest_lateral], path),
        "path_extended_to_slow_horizon": planner_verdict(
            nearest_forward, [nearest_lateral, nearest_lateral],
            extend_path(path, SLOW_DISTANCE_M + 1.0, slope)),
    }
    out["verdict_matrix"] = matrix

    target_centre_x = -155.25
    ego_pos = np.asarray(ego["position"], dtype=float)
    controls = {}
    for ahead_m in (8.0, 6.0, 4.0):
        node_world = [target_centre_x, float(ego_pos[1]) + ahead_m, 0.4]
        control_car = {"position": node_world,
                       "orientation": [-3.6732051033465765e-06, -0.999999999993254, 0.0,
                                       0.999999999993254, -3.6732051033465765e-06, 0.0,
                                       0.0, 0.0, 1.0]}
        control_corners = a3.car_footprint_corners(control_car, 0.26)
        control_bbox = a3.bbox_of(control_corners, PROBE["camera"], FOCAL, IMAGE_W, IMAGE_H)
        entry = {"node_world": [round(v, 3) for v in node_world],
                 "node_forward_m": round(float(a3.to_ego(node_world, ego)[0]), 3),
                 "node_lateral_m": round(float(a3.to_ego(node_world, ego)[1]), 3)}
        entry["projected_bbox"] = None if control_bbox is None else {
            "x_min": round(control_bbox["x_min"], 2), "x_max": round(control_bbox["x_max"], 2),
            "y_min": round(control_bbox["y_min"], 2), "y_max": round(control_bbox["y_max"], 2),
            "clipped": control_bbox["clipped"]}
        if control_bbox is not None:
            clipped = (max(control_bbox["x_min"], 0.0), max(control_bbox["y_min"], 0.0),
                       min(control_bbox["x_max"], IMAGE_W), min(control_bbox["y_max"], IMAGE_H))
            if clipped[3] > clipped[1] and clipped[2] > clipped[0]:
                values = estimate(CAMERA_HEIGHT_TRUE, CAMERA_FORWARD_TRUE, bbox=clipped)
                entry["fixed_estimate"] = {
                    "bbox": [round(v, 2) for v in clipped],
                    "ego_forward_m": round(values["ego_forward_m"], 3),
                    "lateral_m": [round(v, 3) for v in values["lateral_m"]],
                }
                entry["recorded_path"] = planner_verdict(
                    values["ego_forward_m"], values["lateral_m"], path)
                entry["path_extended_to_slow_horizon"] = planner_verdict(
                    values["ego_forward_m"], values["lateral_m"],
                    extend_path(path, SLOW_DISTANCE_M + 1.0, slope))
        controls["target_lane_car_ahead_%02.0f_m" % ahead_m] = entry
    out["A4_negative_control"] = controls

    (HERE / "a3_a4_analysis.json").write_text(json.dumps(out, indent=2) + chr(10), encoding="utf-8")
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
