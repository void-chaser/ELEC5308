"""Visualise object tracking across a sequence of images."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector
from group2_autonomy.perception.tracking import DeepSORTObjectTracker


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--limit", type=int, default=20)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)

    image_paths = sorted(args.input_dir.glob("*.jpg"))[: args.limit]

    detector = FasterRCNNObjectDetector(
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
    )

    tracker = DeepSORTObjectTracker(
        max_age=10,
        n_init=2,
    )

    for frame_id, image_path in enumerate(image_paths):
        image = Image.open(image_path).convert("RGB")
        image_array = np.array(image, copy=True)

        frame = ImageFrame(
            image=image_array,
            timestamp=float(frame_id),
            frame_id=frame_id,
        )

        detections = detector.detect(frame)

        tracked_detections = tracker.update(
            image=image_array,
            detections=detections,
        )

        draw = ImageDraw.Draw(image)

        for detection in tracked_detections:
            x_min, y_min, x_max, y_max = detection.bounding_box

            draw.rectangle(
                (x_min, y_min, x_max, y_max),
                width=3,
            )

            label = (
                f"{detection.class_name} "
                f"ID={detection.tracking_id} "
                f"{detection.confidence:.2f}"
            )

            draw.text(
                (x_min, max(0, y_min - 15)),
                label,
            )

        output_path = (
            args.output_dir / f"{image_path.stem}_tracked.jpg"
        )

        image.save(output_path)

        print(
            f"{image_path.name}: "
            f"{len(detections)} detections, "
            f"{len(tracked_detections)} confirmed tracks"
        )


if __name__ == "__main__":
    main()