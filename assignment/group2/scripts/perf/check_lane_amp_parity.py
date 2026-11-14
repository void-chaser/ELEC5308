"""Compare the lane model's FP32 and CUDA-AMP FP16 outputs on recorded frames.

GROUP2_LANE_AMP=1 is already implemented and defaults to off. This check answers
the question the default depends on: does the FP16 forward pass stay inside the
historical acceptance band on recorded production frames?

Thresholds are the ones the earlier lane-precision round accepted:
  probability map  max abs difference   <= 0.01
  confidence       absolute difference  <= 0.02
  lateral offset   absolute difference  <= 0.05 m
  centreline       max pixel distance   <= 2 px
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "src") not in sys.path:
    sys.path.insert(0, str(REPO / "src"))
if str(REPO / "examples" / "webots_demo" / "controllers" / "group2_demo") not in sys.path:
    sys.path.insert(0, str(REPO / "examples" / "webots_demo" / "controllers" / "group2_demo"))

import camera_geometry

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.multitask_road import (
    CorridorLaneDetector,
    MultiTaskRoadPerceptionModel,
)

DEFAULT_CHECKPOINT = REPO / "checkpoints" / "road_perception" / "inference_fp32.pt"
THRESHOLDS = {
    "probability_max_abs": 0.01,
    "confidence": 0.02,
    "lateral_offset_m": 0.05,
    "centreline_px": 2.0,
}


def camera_info(width: int, height: int) -> dict:
    """Return the measured demo-camera intrinsics for one frame size."""
    horizontal = camera_geometry.CAMERA_HORIZONTAL_FOV_RAD
    vertical = 2.0 * math.atan((height / width) * math.tan(horizontal / 2.0))
    return {
        "projection_model": "perspective",
        "horizontal_fov_rad": horizontal,
        "vertical_fov_rad": vertical,
        "camera_height_m": camera_geometry.CAMERA_HEIGHT_M,
        "camera_pitch_rad": camera_geometry.CAMERA_PITCH_RAD,
        "camera_forward_offset_m": camera_geometry.CAMERA_FORWARD_OFFSET_M,
    }


def load_frame(path: Path, index: int) -> ImageFrame:
    """Read one recorded JPEG into the perception frame contract."""
    image = np.asarray(Image.open(path).convert("RGB"), dtype=np.uint8)
    height, width = image.shape[:2]
    return ImageFrame(image=image, timestamp=index * 0.1, frame_id=index,
                      camera_info=camera_info(width, height))


def centreline_gap(left: tuple[tuple[float, float], ...],
                   right: tuple[tuple[float, float], ...]) -> float | None:
    """Return the largest pixel distance between two centrelines."""
    if not left or not right or len(left) != len(right):
        return None
    return max(math.hypot(a[0] - b[0], a[1] - b[1])
               for a, b in zip(left, right, strict=True))


def compare(frame: ImageFrame, fp32: CorridorLaneDetector, fp16: CorridorLaneDetector) -> dict:
    """Return one frame's FP16-vs-FP32 differences."""
    maps32 = fp32.model.predict(frame)
    maps16 = fp16.model.predict(frame)
    result32 = fp32.detect(frame)
    result16 = fp16.detect(frame)
    offset32 = result32.lateral_offset_m
    offset16 = result16.lateral_offset_m
    return {
        "frame_id": frame.frame_id,
        "probability_max_abs": float(np.max(np.abs(
            np.asarray(maps32.ego_corridor) - np.asarray(maps16.ego_corridor)))),
        "confidence": abs(float(result32.confidence) - float(result16.confidence)),
        "lateral_offset_m": (abs(float(offset32) - float(offset16))
                             if offset32 is not None and offset16 is not None else None),
        "centreline_px": centreline_gap(fp32.last_pixel_centreline, fp16.last_pixel_centreline),
        "centreline_points": len(fp32.last_pixel_centreline),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--frames", required=True, help="directory of recorded JPEG frames")
    parser.add_argument("--count", type=int, default=12)
    parser.add_argument("--checkpoint", default=str(DEFAULT_CHECKPOINT))
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    import torch

    if not torch.cuda.is_available():
        print("CUDA is unavailable; the FP16 lane check needs a CUDA device", file=sys.stderr)
        return 2

    frames = sorted(Path(args.frames).rglob("*.jpg"))[: args.count]
    if not frames:
        print("no frames found under " + args.frames, file=sys.stderr)
        return 2

    fp32 = CorridorLaneDetector(
        model=MultiTaskRoadPerceptionModel(args.checkpoint, device="cuda", use_cuda_amp=False))
    fp16 = CorridorLaneDetector(
        model=MultiTaskRoadPerceptionModel(args.checkpoint, device="cuda", use_cuda_amp=True))

    rows = []
    for index, path in enumerate(frames):
        rows.append(compare(load_frame(path, index), fp32, fp16))

    maxima = {
        "probability_max_abs": max(row["probability_max_abs"] for row in rows),
        "confidence": max(row["confidence"] for row in rows),
        "lateral_offset_m": max((row["lateral_offset_m"] or 0.0) for row in rows),
        "centreline_px": max((row["centreline_px"] or 0.0) for row in rows),
    }
    passed = {key: maxima[key] <= limit for key, limit in THRESHOLDS.items()}
    report = {
        "checkpoint": str(args.checkpoint),
        "device": torch.cuda.get_device_name(0),
        "frames": [str(path) for path in frames],
        "frame_count": len(rows),
        "thresholds": THRESHOLDS,
        "maxima": maxima,
        "passed": passed,
        "verdict": "PASS" if all(passed.values()) else "FAIL",
        "rows": rows,
    }
    Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({key: report[key] for key in
                      ("frame_count", "maxima", "passed", "verdict")}, indent=2))
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
