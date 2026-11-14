"""Benchmark Faster R-CNN and YOLO object detectors on one image."""

from __future__ import annotations

import gc
import statistics
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

from group2_autonomy.core import ImageFrame
from group2_autonomy.perception.detection import FasterRCNNObjectDetector
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector

WARMUP_RUNS = 3
BENCHMARK_RUNS = 20


def synchronise_gpu() -> None:
    """Wait for pending CUDA work so timing is accurate."""
    if torch.cuda.is_available():
        torch.cuda.synchronize()


def benchmark_detector(
    name: str,
    detector,
    frame: ImageFrame,
) -> dict[str, float | int | str]:
    """Benchmark one detector after warm-up."""

    print(f"\n{'=' * 60}")
    print(f"Benchmarking: {name}")
    print(f"{'=' * 60}")

    print(f"Warm-up runs: {WARMUP_RUNS}")

    for _ in range(WARMUP_RUNS):
        detector.detect(frame)

    synchronise_gpu()

    times_ms: list[float] = []
    detection_counts: list[int] = []

    print(f"Timed runs: {BENCHMARK_RUNS}")

    for run_index in range(BENCHMARK_RUNS):
        synchronise_gpu()

        start = time.perf_counter()

        detections = detector.detect(frame)

        synchronise_gpu()

        elapsed_s = time.perf_counter() - start
        elapsed_ms = elapsed_s * 1000.0

        times_ms.append(elapsed_ms)
        detection_counts.append(len(detections))

        print(
            f"Run {run_index + 1:02d}: "
            f"{elapsed_ms:8.2f} ms | "
            f"{len(detections)} detections"
        )

    average_ms = statistics.mean(times_ms)
    median_ms = statistics.median(times_ms)
    minimum_ms = min(times_ms)
    maximum_ms = max(times_ms)

    fps = 1000.0 / average_ms

    result = {
        "name": name,
        "average_ms": average_ms,
        "median_ms": median_ms,
        "minimum_ms": minimum_ms,
        "maximum_ms": maximum_ms,
        "fps": fps,
        "detections": round(statistics.mean(detection_counts)),
    }

    print("\nResult:")
    print(f"Average latency : {average_ms:.2f} ms")
    print(f"Median latency  : {median_ms:.2f} ms")
    print(f"Minimum latency : {minimum_ms:.2f} ms")
    print(f"Maximum latency : {maximum_ms:.2f} ms")
    print(f"Estimated FPS   : {fps:.2f}")
    print(f"Detections      : {result['detections']}")

    return result


def release_detector(detector) -> None:
    """Release model memory before benchmarking the next detector."""

    del detector
    gc.collect()

    if torch.cuda.is_available():
        torch.cuda.empty_cache()


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit(
            "Usage: python scripts/benchmark_detectors.py INPUT_IMAGE"
        )

    image_path = Path(sys.argv[1])

    if not image_path.exists():
        raise SystemExit(f"Image not found: {image_path}")

    image = Image.open(image_path).convert("RGB")
    image_array = np.array(image)

    frame = ImageFrame(
        image=image_array,
        timestamp=0.0,
        frame_id=0,
    )

    print("Detection benchmark")
    print("-------------------")
    print(f"Image: {image_path}")
    print(
        f"Resolution: "
        f"{frame.image.shape[1]} x {frame.image.shape[0]}"
    )

    print(f"CUDA available: {torch.cuda.is_available()}")

    if torch.cuda.is_available():
        print(f"GPU: {torch.cuda.get_device_name(0)}")
    else:
        print("Device: CPU")

    results: list[dict[str, float | int | str]] = []

    # ---------------------------------------------------------
    # Faster R-CNN baseline
    # ---------------------------------------------------------

    detector = FasterRCNNObjectDetector(
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
    )

    results.append(
        benchmark_detector(
            "Faster R-CNN | conf=0.5",
            detector,
            frame,
        )
    )

    release_detector(detector)

    # ---------------------------------------------------------
    # YOLO26n @ 640, confidence 0.5
    # ---------------------------------------------------------

    detector = YOLOObjectDetector(
        model_name="yolo26n.pt",
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
        image_size=640,
    )

    results.append(
        benchmark_detector(
            "YOLO26n | 640 | conf=0.5",
            detector,
            frame,
        )
    )

    release_detector(detector)

    # ---------------------------------------------------------
    # YOLO26n @ 1280, confidence 0.5
    # ---------------------------------------------------------

    detector = YOLOObjectDetector(
        model_name="yolo26n.pt",
        confidence_threshold=0.5,
        nms_iou_threshold=0.4,
        image_size=1280,
    )

    results.append(
        benchmark_detector(
            "YOLO26n | 1280 | conf=0.5",
            detector,
            frame,
        )
    )

    release_detector(detector)

    # ---------------------------------------------------------
    # YOLO26n @ 1280, confidence 0.3
    # ---------------------------------------------------------

    detector = YOLOObjectDetector(
        model_name="yolo26n.pt",
        confidence_threshold=0.3,
        nms_iou_threshold=0.4,
        image_size=1280,
    )

    results.append(
        benchmark_detector(
            "YOLO26n | 1280 | conf=0.3",
            detector,
            frame,
        )
    )

    release_detector(detector)

    # ---------------------------------------------------------
    # Summary
    # ---------------------------------------------------------

    print(f"\n{'=' * 80}")
    print("FINAL SUMMARY")
    print(f"{'=' * 80}")

    print(
        f"{'Detector':<34}"
        f"{'Avg ms':>10}"
        f"{'FPS':>10}"
        f"{'Objects':>10}"
    )

    print("-" * 64)

    for result in results:
        print(
            f"{result['name']!s:<34}"
            f"{float(result['average_ms']):>10.2f}"
            f"{float(result['fps']):>10.2f}"
            f"{int(result['detections']):>10}"
        )


if __name__ == "__main__":
    main()