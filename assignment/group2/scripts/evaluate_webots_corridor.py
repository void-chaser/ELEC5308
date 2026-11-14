"""Run the multi-task corridor backend through perception, planning, and control."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from group2_autonomy.control import BasicController
from group2_autonomy.core import ImageFrame, PerceptionResult, VehicleState
from group2_autonomy.perception.multitask_road import (
    CorridorLaneDetector,
    MultiTaskRoadPerceptionModel,
)
from group2_autonomy.planning import BasicPlanner


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--images", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default=None)
    parser.add_argument("--horizontal-fov", type=float, default=1.0)
    parser.add_argument("--camera-height", type=float, default=1.4)
    parser.add_argument("--camera-pitch", type=float, default=0.0)
    return parser.parse_args()


def camera_info(
    image: np.ndarray,
    horizontal_fov: float,
    camera_height: float,
    camera_pitch: float,
) -> dict[str, object]:
    height, width = image.shape[:2]
    vertical_fov = 2.0 * math.atan(math.tan(horizontal_fov / 2.0) * height / width)
    return {
        "width": width,
        "height": height,
        "projection_model": "perspective",
        "horizontal_fov_rad": horizontal_fov,
        "vertical_fov_rad": vertical_fov,
        "camera_height_m": camera_height,
        "camera_pitch_rad": camera_pitch,
    }


def overlay_result(image: np.ndarray, detector: CorridorLaneDetector) -> np.ndarray:
    prediction = detector.last_prediction
    result = image.copy()
    if prediction is not None:
        corridor = prediction.ego_corridor >= detector.threshold
        tint = np.zeros_like(result)
        tint[:, :, 1] = 210
        result[corridor] = cv2.addWeighted(result, 0.55, tint, 0.45, 0)[corridor]
    points = np.asarray(detector.last_pixel_centreline, dtype=np.int32)
    if len(points) >= 2:
        cv2.polylines(result, [points], False, (255, 220, 0), 5, cv2.LINE_AA)
    return result


def category_from_name(path: Path) -> str:
    name = path.stem.lower()
    if "right" in name:
        return "right"
    if "left" in name:
        return "left"
    return "straight_or_unknown"


def main() -> None:
    args = parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    overlay_dir = args.output / "overlays"
    overlay_dir.mkdir(exist_ok=True)

    model = MultiTaskRoadPerceptionModel(args.checkpoint, device=args.device)
    detector = CorridorLaneDetector(model=model)
    planner = BasicPlanner(cruise_speed_mps=10.0, min_lane_confidence=0.3)
    controller = BasicController()
    records: list[dict[str, object]] = []

    image_paths = sorted(
        path for path in args.images.rglob("*") if path.suffix.lower() in {".png", ".jpg", ".jpeg"}
    )
    for index, image_path in enumerate(image_paths):
        bgr = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        frame = ImageFrame(
            image=rgb,
            timestamp=float(index),
            frame_id=index,
            camera_info=camera_info(
                rgb,
                args.horizontal_fov,
                args.camera_height,
                args.camera_pitch,
            ),
        )
        lane = detector.detect(frame)
        state = VehicleState(
            speed_mps=5.0,
            position=(0.0, 0.0),
            heading_rad=0.0,
            yaw_rate_rad_s=0.0,
            timestamp=float(index),
        )
        path = planner.plan(state, PerceptionResult(timestamp=float(index), lane_result=lane))
        command = controller.compute(state, path)
        category = category_from_name(image_path)
        records.append(
            {
                "image": str(image_path),
                "category": category,
                "lane_confidence": lane.confidence,
                "lane_points": len(lane.centreline),
                "path_points": len(path.waypoints),
                "target_speed_mps": path.target_speed_mps,
                "steering": command.steering,
                "throttle": command.throttle,
                "brake": command.brake,
            }
        )
        rendered = overlay_result(rgb, detector)
        cv2.imwrite(
            str(overlay_dir / f"{index:03d}_{image_path.stem}.jpg"),
            cv2.cvtColor(rendered, cv2.COLOR_RGB2BGR),
        )

    summary: dict[str, object] = {
        "checkpoint": str(args.checkpoint),
        "image_count": len(records),
        "successful_lane_count": sum(bool(item["lane_points"]) for item in records),
        "successful_path_count": sum(bool(item["path_points"]) for item in records),
        "categories": {},
    }
    categories = summary["categories"]
    assert isinstance(categories, dict)
    for category in sorted({str(item["category"]) for item in records}):
        selected = [item for item in records if item["category"] == category]
        categories[category] = {
            "count": len(selected),
            "success": sum(bool(item["lane_points"]) for item in selected),
            "mean_confidence": float(
                np.mean([float(item["lane_confidence"]) for item in selected])
            ),
            "mean_steering": float(np.mean([float(item["steering"]) for item in selected])),
        }
    (args.output / "report.json").write_text(
        json.dumps({"summary": summary, "frames": records}, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
