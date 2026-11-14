"""Run object detection on a directory of road images."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--limit", type=int, default=10)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)

    image_paths = sorted(args.input_dir.glob("*.jpg"))[: args.limit]

    detector = FasterRCNNObjectDetector(
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
    )

    for frame_id, image_path in enumerate(image_paths):
        image = Image.open(image_path).convert("RGB")
        image_array = np.asarray(image)

        frame = ImageFrame(
            image=image_array,
            timestamp=float(frame_id),
            frame_id=frame_id,
        )

        detections = detector.detect(frame)

        draw = ImageDraw.Draw(image)

        for detection in detections:
            x_min, y_min, x_max, y_max = detection.bounding_box

            draw.rectangle(
                (x_min, y_min, x_max, y_max),
                width=3,
            )

            label = f"{detection.class_name} {detection.confidence:.2f}"

            draw.text(
                (x_min, max(0, y_min - 15)),
                label,
            )

        output_path = (
            args.output_dir / f"{image_path.stem}_detected.jpg"
        )

        image.save(output_path)

        print(
            f"{image_path.name}: "
            f"{len(detections)} detections -> {output_path.name}"
        )


if __name__ == "__main__":
    main()