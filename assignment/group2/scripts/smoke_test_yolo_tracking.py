"""Smoke test for YOLO -> DeepSORT -> distance integration."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.tracking import DeepSORTObjectTracker
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit(
            "Usage: python scripts/smoke_test_yolo_tracking.py INPUT_IMAGE"
        )

    image_path = Path(sys.argv[1])

    if not image_path.exists():
        raise SystemExit(
            f"Image not found: {image_path}"
        )

    image = Image.open(image_path).convert("RGB")
    image_array = np.asarray(image)

    height, width = image_array.shape[:2]

    # Approximate camera metadata used only to verify that the
    # distance-estimation pipeline is connected correctly.
    #
    # These values DO NOT represent the real camera that took
    # test_city.jpg, so the numerical distance values from this
    # smoke test must not be treated as ground truth.
    horizontal_fov_rad = math.radians(90.0)

    vertical_fov_rad = 2.0 * math.atan(
        math.tan(horizontal_fov_rad / 2.0)
        * height
        / width
    )

    camera_info = {
        "width": width,
        "height": height,
        "projection_model": "perspective",
        "horizontal_fov_rad": horizontal_fov_rad,
        "vertical_fov_rad": vertical_fov_rad,
        "camera_height_m": 1.5,
        "camera_pitch_rad": math.radians(10.0),
    }

    detector = YOLOObjectDetector(
        model_name="yolo26n.pt",
        confidence_threshold=0.30,
        nms_iou_threshold=0.40,
        image_size=1280,
    )

    tracker = DeepSORTObjectTracker(
        max_age=10,
        n_init=2,
    )

    pipeline = BaselinePerceptionPipeline(
        object_detector=detector,
        object_tracker=tracker,
        min_detection_interval_s=0.0,
    )

    print("YOLO -> DeepSORT -> Distance smoke test")
    print("----------------------------------------")
    print(f"Image: {image_path}")
    print(f"Resolution: {width} x {height}")
    print()

    for frame_id in range(1, 5):
        frame = ImageFrame(
            image=image_array,
            timestamp=frame_id * 0.1,
            frame_id=frame_id,
            camera_info=camera_info,
        )

        result = pipeline.process(frame)

        print(
            f"Frame {frame_id}: "
            f"{len(result.detections)} confirmed detections"
        )

        if not result.detections:
            print(
                "  No confirmed tracks yet "
                "(expected during DeepSORT initialisation)."
            )

        for detection in result.detections:
            if detection.distance_m is None:
                distance_text = "None"
            else:
                distance_text = (
                    f"{detection.distance_m:.2f} m"
                )

            print(
                " ",
                f"class={detection.class_name}",
                f"id={detection.tracking_id}",
                f"conf={detection.confidence:.2f}",
                f"distance={distance_text}",
            )

        print()

    print("Smoke test complete.")
    print()
    print(
        "Expected behaviour:"
    )
    print(
        "- Tracking IDs should appear after DeepSORT confirms tracks."
    )
    print(
        "- Vehicle/pedestrian detections may receive distance_m."
    )
    print(
        "- traffic_light should keep distance_m=None."
    )
    print(
        "- Distance numbers here are NOT physically calibrated."
    )


if __name__ == "__main__":
    main()