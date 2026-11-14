"""Call the real planner/perception code with the r3c inputs (phase A check)."""
from __future__ import annotations

import json
import math
from pathlib import Path

from group2_autonomy.core.types import Detection, ImageFrame, PerceptionResult
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector
from group2_autonomy.planning.basic_planner import BasicPlanner

HERE = Path(__file__).resolve().parent
REPO = next(p for p in HERE.parents if (p / "pyproject.toml").is_file())
TRACE = (HERE.parents[1] / "issue21-evidence" / "serial-round-20261022-r3a"
         / "run-normal-F-left-r3c" / "webots" / "ego_trace.jsonl")

CAMERA_HEIGHT_MEASURED = 1.7388346737849
CAMERA_FORWARD_OFFSET_MEASURED = 1.72
HORIZONTAL_FOV = 1.0
IMAGE_W, IMAGE_H = 320, 180
BBOX = (0.32, 101.09, 115.45, 174.93)  # YOLO on probe frame (reproduces r3c)


def trace_row(t: float) -> dict:
    best = None
    with TRACE.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if best is None or abs(row["simulation_time_s"] - t) < abs(best["simulation_time_s"] - t):
                best = row
    return best


def estimator(height_m, pitch_rad=0.0, forward_offset_m=0.0):
    vertical = 2.0 * math.atan((IMAGE_H / IMAGE_W) * math.tan(HORIZONTAL_FOV / 2.0))
    return GroundPlaneDistanceEstimator(
        camera_height_m=height_m, vertical_fov_rad=vertical,
        horizontal_fov_rad=HORIZONTAL_FOV, camera_pitch_rad=pitch_rad,
        camera_forward_offset_m=forward_offset_m,
    )


def main() -> int:
    row = trace_row(32.37)
    path = tuple(tuple(p) for p in row["planned_local_path_m"])
    nearest = row["speed_limit_sources"]["obstacle_nearest"]
    detection = Detection(bounding_box=BBOX, class_name="vehicle", confidence=0.42)
    planner = BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.5,
                           stop_distance_m=5.0, slow_distance_m=10.0)

    variants = {
        "r3c_recorded": Detection(bounding_box=BBOX, class_name="vehicle", confidence=0.62,
                                 distance_m=nearest["distance_m"],
                                 lateral_bounds_m=tuple(nearest["lateral_bounds_m"])),
    }
    for name, height, offset in (
        ("production_h1.40_offset0", 1.40, 0.0),
        ("B1_h1.739_offset0", CAMERA_HEIGHT_MEASURED, 0.0),
        ("B1+B2_h1.739_offset1.72", CAMERA_HEIGHT_MEASURED, CAMERA_FORWARD_OFFSET_MEASURED),
    ):
        estimation = estimator(height, 0.0, offset).estimate(
            detection, image_height_px=IMAGE_H, image_width_px=IMAGE_W)
        variants[name] = estimation

    report = {"path": path, "variants": {}}
    for name, item in variants.items():
        perception = PerceptionResult(timestamp=32.35, detections=(item,), hazard_detections=None)
        overlap = planner._obstacle_overlaps_path(item, path)
        speed = planner._speed_from_obstacles(perception, path)
        report["variants"][name] = {
            "distance_m": None if item.distance_m is None else round(item.distance_m, 3),
            "lateral_bounds_m": None if item.lateral_bounds_m is None
            else [round(v, 3) for v in item.lateral_bounds_m],
            "overlaps_path": bool(overlap),
            "obstacle_speed_mps": round(speed, 3),
            "stops": bool(speed == 0.0),
        }
        planner._obstacle_stop_active = False
        planner._obstacle_missed_frames = 0
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
