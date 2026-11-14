"""Visualise object detections on one image."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector


def main() -> None:
    if len(sys.argv) != 4:
        raise SystemExit(
            "Usage: python scripts/visualize_detection.py "
            "DETECTOR INPUT_IMAGE OUTPUT_IMAGE\n"
            "DETECTOR must be 'frcnn' or 'yolo'"
        )

    detector_name = sys.argv[1].lower()
    input_path = Path(sys.argv[2])
    output_path = Path(sys.argv[3])

    image = Image.open(input_path).convert("RGB")
    image_array = np.asarray(image)

    frame = ImageFrame(
        image=image_array,
        timestamp=0.0,
        frame_id=0,
    )

    if detector_name == "frcnn":
        detector = FasterRCNNObjectDetector(
            confidence_threshold=0.5,
            nms_iou_threshold=0.4,
        )

    elif detector_name == "yolo":
        detector = YOLOObjectDetector(
            confidence_threshold=0.3,
            nms_iou_threshold=0.4,
            image_size=1280,
        )

    else:
        raise SystemExit(
            "Unknown detector. Use 'frcnn' or 'yolo'."
        )

    detections = detector.detect(frame)

    draw = ImageDraw.Draw(image)

    for detection in detections:
        x_min, y_min, x_max, y_max = detection.bounding_box

        draw.rectangle(
            (x_min, y_min, x_max, y_max),
            width=3,
        )

        label = (
            f"{detection.class_name} "
            f"{detection.confidence:.2f}"
        )

        draw.text(
            (x_min, max(0, y_min - 15)),
            label,
        )

    image.save(output_path)

    print(f"Detector: {detector_name}")
    print(f"Detected objects: {len(detections)}")

    for detection in detections:
        print(detection)

    print(f"Saved visualisation to: {output_path}")


if __name__ == "__main__":
    main()