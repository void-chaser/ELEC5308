"""Visualise object tracking on a continuous video."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector
from group2_autonomy.perception.tracking import DeepSORTObjectTracker


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input_video", type=Path)
    parser.add_argument("output_video", type=Path)
    parser.add_argument("--max-frames", type=int, default=60)
    args = parser.parse_args()

    capture = cv2.VideoCapture(str(args.input_video))

    if not capture.isOpened():
        raise RuntimeError(f"Could not open video: {args.input_video}")

    fps = capture.get(cv2.CAP_PROP_FPS)
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))

    if fps <= 0:
        fps = 30.0

    writer = cv2.VideoWriter(
        str(args.output_video),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )

    detector = FasterRCNNObjectDetector(
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
    )

    tracker = DeepSORTObjectTracker(
        max_age=10,
        n_init=2,
    )

    frame_id = 0

    while frame_id < args.max_frames:
        success, frame_bgr = capture.read()

        if not success:
            break

        # OpenCV reads BGR, but our ImageFrame contract uses RGB.
        frame_rgb = cv2.cvtColor(
            frame_bgr,
            cv2.COLOR_BGR2RGB,
        )

        frame = ImageFrame(
            image=frame_rgb,
            timestamp=frame_id / fps,
            frame_id=frame_id,
        )

        detections = detector.detect(frame)

        tracked_detections = tracker.update(
            image=frame_rgb,
            detections=detections,
        )

        for detection in tracked_detections:
            x_min, y_min, x_max, y_max = map(
                int,
                detection.bounding_box,
            )

            cv2.rectangle(
                frame_bgr,
                (x_min, y_min),
                (x_max, y_max),
                (255, 255, 255),
                2,
            )

            label = (
                f"{detection.class_name} "
                f"ID={detection.tracking_id} "
                f"{detection.confidence:.2f}"
            )

            cv2.putText(
                frame_bgr,
                label,
                (x_min, max(20, y_min - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        writer.write(frame_bgr)

        print(
            f"Frame {frame_id}: "
            f"{len(detections)} detections, "
            f"{len(tracked_detections)} confirmed tracks"
        )

        frame_id += 1

    capture.release()
    writer.release()

    print(f"Saved tracked video to: {args.output_video}")


if __name__ == "__main__":
    main()