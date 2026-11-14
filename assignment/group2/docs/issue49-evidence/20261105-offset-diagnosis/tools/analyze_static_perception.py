"""Offline static perception diagnosis on the captured camera frames.

For every pose and frame this runs the real corridor model, then compares the model centreline
with the declared map lane at the SAME forward distance, and the model pixel centreline with the
map lane projected through the production camera model. It also reports the model's left/right
boundary pixels against the map lane boundaries, so a corridor that includes the adjacent lane is
visible instead of being mistaken for a camera offset.
"""
from __future__ import annotations

import json
import math
import statistics
from pathlib import Path

import numpy as np
from PIL import Image

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.lane_backend import create_lane_detector

ROOT = Path(__file__).resolve().parents[4]
BASE = ROOT / "docs/issue49-evidence/20261105-offset-diagnosis"
CHECKPOINT = ROOT / "checkpoints/road_perception/inference_fp32.pt"
LANE_X_M = -1.75
CAMERA_HEIGHT_M = 1.7178
CAMERA_FORWARD_M = 1.72
CAMERA_HFOV_RAD = 1.0


def camera_geometry(width: int, height: int):
    vfov = 2.0 * math.atan((height / width) * math.tan(CAMERA_HFOV_RAD / 2.0))
    fx = width / (2.0 * math.tan(CAMERA_HFOV_RAD / 2.0))
    fy = height / (2.0 * math.tan(vfov / 2.0))
    return fx, fy, width / 2.0, height / 2.0, vfov


def pixel_to_forward(v: float, fy: float, cy: float) -> float:
    ray_up = -(v - cy) / fy
    scale = -CAMERA_HEIGHT_M / ray_up
    return scale + CAMERA_FORWARD_M


def local_to_pixel(forward: float, lateral: float, fx: float, fy: float, cx: float, cy: float):
    # Camera pitch is zero and the lens is centred; this is the inverse of the production
    # pixel-to-ground projection for a point on the road plane.
    f = forward - CAMERA_FORWARD_M
    if f <= 0.0:
        return None
    xcam = f
    zcam = -CAMERA_HEIGHT_M
    u = cx - fx * (lateral / xcam)
    v = cy - fy * (zcam / xcam)
    return u, v


def map_lateral_at_forward(forward: float, pose: dict) -> float | None:
    x0, y0 = pose["x_m"], pose["y_m"]
    heading = pose["heading_rad"]
    c, s = math.cos(heading), math.sin(heading)
    # Point on the lane line x = LANE_X_M whose vehicle-frame forward coordinate is 'forward'.
    if abs(s) < 1e-6:
        return None
    y = y0 + (forward - c * (LANE_X_M - x0)) / s
    return -s * (LANE_X_M - x0) + c * (y - y0)


def analyze_pose(pose_dir: Path, detector) -> dict:
    rows = [json.loads(line) for line in (pose_dir / "probe_frames.jsonl").read_text(
        encoding="utf-8").splitlines() if line.strip()]
    gps = [row["gps_xyz_m"] for row in rows]
    rpy = [row["imu_rpy_rad"] for row in rows]
    pose = {
        "x_m": statistics.mean(item[0] for item in gps),
        "y_m": statistics.mean(item[1] for item in gps),
        "heading_rad": statistics.mean(item[2] for item in rpy),
        "heading_std_rad": statistics.pstdev(item[2] for item in rpy),
        "x_std_m": statistics.pstdev(item[0] for item in gps),
    }
    frame_results = []
    for row in rows:
        image = np.asarray(Image.open(pose_dir / row["image"]).convert("RGB"))
        height, width = image.shape[:2]
        fx, fy, cx, cy, vfov = camera_geometry(width, height)
        info = {
            "projection_model": "perspective", "width": width, "height": height,
            "colour_order": "RGB", "horizontal_fov_rad": CAMERA_HFOV_RAD,
            "vertical_fov_rad": vfov, "camera_height_m": CAMERA_HEIGHT_M,
            "camera_pitch_rad": 0.0, "camera_forward_offset_m": CAMERA_FORWARD_M,
        }
        result = detector.detect(ImageFrame(image=image, timestamp=row["sim_time_s"],
                                            frame_id=row["index"], camera_info=info))
        if not result.centreline:
            frame_results.append({"index": row["index"], "valid": False})
            continue
        points = result.centreline
        errors = []
        for forward, lateral in points:
            map_lateral = map_lateral_at_forward(forward, pose)
            if map_lateral is not None:
                errors.append({"forward_m": forward, "model_lateral_m": lateral,
                               "map_lateral_m": map_lateral,
                               "error_m": lateral - map_lateral})
        pixel_rows = []
        for (u, v), (forward, _lateral) in zip(detector.last_pixel_centreline, points):
            map_lateral = map_lateral_at_forward(forward, pose)
            projected = local_to_pixel(forward, map_lateral, fx, fy, cx, cy) if map_lateral is not None else None
            pixel_rows.append({"u_model": u, "v": v, "forward_m": forward,
                               "u_map": None if projected is None else projected[0],
                               "pixel_error": None if projected is None else u - projected[0]})
        boundary_rows = []
        for row_v, left, right, width_px in detector.last_diagnostics.get("row_widths_px", []):
            forward = pixel_to_forward(row_v, fy, cy)
            map_centre = map_lateral_at_forward(forward, pose)
            if map_centre is None:
                continue
            projected_left = local_to_pixel(forward, map_centre + 1.75, fx, fy, cx, cy)
            projected_right = local_to_pixel(forward, map_centre - 1.75, fx, fy, cx, cy)
            boundary_rows.append({
                "v": row_v, "forward_m": forward, "model_left_px": left,
                "model_right_px": right, "model_centre_px": (left + right) / 2.0,
                "map_left_px": None if projected_left is None else projected_left[0],
                "map_right_px": None if projected_right is None else projected_right[0],
            })
        nearest = min(errors, key=lambda item: item["forward_m"]) if errors else None
        farthest = max(errors, key=lambda item: item["forward_m"]) if errors else None
        frame_results.append({
            "index": row["index"], "valid": True,
            "confidence": result.confidence,
            "lateral_offset_m": result.lateral_offset_m,
            "heading_error_rad": result.heading_error_rad,
            "nearest": nearest, "farthest": farthest,
            "errors": errors, "pixel_rows": pixel_rows, "boundary_rows": boundary_rows,
        })
    valid = [item for item in frame_results if item["valid"]]
    nearest_errors = [item["nearest"]["error_m"] for item in valid if item["nearest"]]
    far_errors = [item["farthest"]["error_m"] for item in valid if item["farthest"]]
    pixel_errors = [row["pixel_error"] for item in valid for row in item["pixel_rows"]
                    if row["pixel_error"] is not None]
    left_bias = [row["model_left_px"] - row["map_left_px"] for item in valid
                 for row in item["boundary_rows"] if row["map_left_px"] is not None]
    right_bias = [row["model_right_px"] - row["map_right_px"] for item in valid
                  for row in item["boundary_rows"] if row["map_right_px"] is not None]
    pairs = [(row["forward_m"], row["pixel_error"]) for item in valid
             for row in item["pixel_rows"] if row["pixel_error"] is not None]
    fit = None
    if len(pairs) >= 3:
        xs = [1.0 / pair[0] for pair in pairs]
        ys = [pair[1] for pair in pairs]
        mean_x = statistics.mean(xs)
        mean_y = statistics.mean(ys)
        denominator = sum((x - mean_x) ** 2 for x in xs)
        if denominator > 0.0:
            slope = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / denominator
            fit = {"intercept_px": mean_y - slope * mean_x, "slope_px_m": slope}
    return {
        "pose_dir": str(pose_dir.relative_to(ROOT)).replace("\\", "/"),
        "pose": pose,
        "frames": frame_results,
        "summary": {
            "valid_frames": len(valid),
            "lateral_offset_m_mean": statistics.mean(item["lateral_offset_m"] for item in valid),
            "heading_error_deg_mean": statistics.mean(math.degrees(item["heading_error_rad"])
                                                     for item in valid),
            "nearest_error_m_mean": statistics.mean(nearest_errors) if nearest_errors else None,
            "nearest_error_m_min": min(nearest_errors) if nearest_errors else None,
            "nearest_error_m_max": max(nearest_errors) if nearest_errors else None,
            "farthest_error_m_mean": statistics.mean(far_errors) if far_errors else None,
            "pixel_error_px_mean": statistics.mean(pixel_errors) if pixel_errors else None,
            "left_boundary_bias_px_mean": statistics.mean(left_bias) if left_bias else None,
            "right_boundary_bias_px_mean": statistics.mean(right_bias) if right_bias else None,
            "pixel_error_fit": fit,
        },
    }


def main() -> int:
    detector = create_lane_detector(backend="multitask_corridor", checkpoint_path=CHECKPOINT,
                                    device="cpu", fallback_lane_width_m=3.5)
    poses = sorted(path for path in BASE.glob("static_*") if path.is_dir())
    report = {"schema": "static_perception_diagnosis/v1", "lane_x_m": LANE_X_M, "poses": []}
    for pose_dir in poses:
        report["poses"].append(analyze_pose(pose_dir, detector))
    out = BASE / "static_analysis.json"
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({item["pose_dir"]: item["summary"] for item in report["poses"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
