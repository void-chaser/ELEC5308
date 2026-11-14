"""Replay a recorded city-camera sequence through production detection.

The recording is written by the Webots demo controller when
ELEC5308_RECORD_DIR is set (PerceptionRecorder: frame_*.jpg + manifest.jsonl +
predictions.jsonl). This tool re-runs the same production components offline at
several YOLO letterbox sizes and compares detections and traffic conditions, so
a change to the input size is justified by measured recall, not intuition.

Usage:
    python docs/perf-evidence/replay_detection_quality.py \
        --recording docs/perf-evidence/perf-recording-20261022-a/frames \
        --out docs/perf-evidence/perf-recording-20261022-a/detection_replay.json
"""

from __future__ import annotations

import argparse
import json
import statistics
import time
from dataclasses import asdict
from pathlib import Path

import cv2

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.evaluation import match_boxes
from group2_autonomy.perception.traffic_sign import TrafficSignRecognizer
from group2_autonomy.perception.traffic_sign_model import GTSRBTrafficSignClassifier
from group2_autonomy.perception.traffic_sign_weights import ensure_traffic_sign_weights
from group2_autonomy.perception.unified_signs import UnifiedTrafficSignProcessor
from group2_autonomy.perception.yolo_detection import YOLOObjectDetector

DEFAULT_SIZES = (320, 640, 1280)
DEFAULT_BASELINE = 320
IOU_THRESHOLD = 0.5


def load_recording(directory: Path, *, dedupe: bool = True) -> list[dict]:
    """Read the manifest, optionally keeping one entry per camera sample.

    The recorder writes once per control step, so a gated camera (20 Hz on a
    100 Hz loop) repeats each image. Deduplication by observation timestamp
    reproduces the real camera frame rate.
    """
    manifest = directory / "manifest.jsonl"
    if not manifest.is_file():
        raise SystemExit(f"no manifest.jsonl in {directory}")
    rows = [json.loads(line) for line in manifest.read_text(encoding="utf-8").splitlines()
            if line.strip()]
    if not dedupe:
        return rows
    unique: list[dict] = []
    seen: set[float] = set()
    for row in rows:
        key = float(row.get("timestamp", -1.0))
        if key in seen:
            continue
        seen.add(key)
        unique.append(row)
    return unique


def load_predictions(directory: Path) -> list[dict]:
    """Read the predictions the production pipeline produced while recording."""
    path = directory / "predictions.jsonl"
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def build_frame(entry: dict, directory: Path) -> ImageFrame:
    """Rebuild one ImageFrame from a recorded JPEG and its camera metadata."""
    image_name = entry["image"]
    image = cv2.imread(str(directory / image_name), cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit(f"cannot read {image_name}")
    return ImageFrame(
        image=cv2.cvtColor(image, cv2.COLOR_BGR2RGB),
        timestamp=float(entry["timestamp"]),
        frame_id=0,
        camera_info=entry.get("camera_info"),
    )


def condition_key(condition: dict) -> tuple:
    """Return the compared traffic-condition identity."""
    return (condition.get("condition_type"), condition.get("state"))


def count_conditions(rows: list[list[dict]]) -> dict:
    """Count traffic conditions by (type, state) over the replay."""
    counts: dict[str, int] = {}
    for row in rows:
        for condition in row:
            key = f"{condition_key(condition)[0]}:{condition_key(condition)[1]}"
            counts[key] = counts.get(key, 0) + 1
    return dict(sorted(counts.items()))


def compare_detections_between(baseline_frames: list[list[dict]], other_frames: list[list[dict]],
                               ) -> dict:
    """Match detections one-to-one between two runs and count per class."""
    per_class: dict[str, dict] = {}
    frames_different = 0
    for base_row, other_row in zip(baseline_frames, other_frames, strict=True):
        matches = match_boxes(other_row, base_row, iou_threshold=IOU_THRESHOLD)
        matched_base = {j for _, j in matches}
        matched_other = {i for i, _ in matches}
        if len(matches) != len(base_row) or len(other_row) != len(base_row):
            frames_different += 1
        for index, detection in enumerate(other_row):
            entry = per_class.setdefault(
                detection["class_name"], {"matched": 0, "only_other": 0, "only_base": 0}
            )
            entry["matched" if index in matched_other else "only_other"] += 1
        for index, detection in enumerate(base_row):
            entry = per_class.setdefault(
                detection["class_name"], {"matched": 0, "only_other": 0, "only_base": 0}
            )
            if index not in matched_base:
                entry["only_base"] += 1
    return {"frames": len(other_frames),
            "frames_with_different_count_or_match": frames_different,
            "per_class": dict(sorted(per_class.items()))}


def compare_conditions_between(baseline_frames: list[list[dict]],
                               other_frames: list[list[dict]]) -> dict:
    """Compare the recognised traffic conditions frame by frame."""
    same = different = missing = extra = 0
    for base_row, other_row in zip(baseline_frames, other_frames, strict=True):
        base_keys = sorted(condition_key(item) for item in base_row)
        other_keys = sorted(condition_key(item) for item in other_row)
        if base_keys == other_keys:
            same += 1
            continue
        base_set, other_set = set(base_keys), set(other_keys)
        missing += len(base_set - other_set)
        extra += len(other_set - base_set)
        different += 1
    return {"frames_identical": same, "frames_different": different,
            "conditions_missing": missing, "conditions_extra": extra}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--sizes", nargs="+", type=int, default=list(DEFAULT_SIZES))
    parser.add_argument("--baseline", type=int, default=DEFAULT_BASELINE)
    parser.add_argument("--limit", type=int, default=0, help="frames to replay (0 = all)")
    parser.add_argument("--no-dedupe", action="store_true",
                        help="replay every recorded control step instead of unique samples")
    parser.add_argument("--model", default="yolo26n.pt")
    parser.add_argument("--sign-weights", type=Path, default=None)
    args = parser.parse_args()

    entries = load_recording(args.recording, dedupe=not args.no_dedupe)
    if args.limit:
        entries = entries[: args.limit]
    recorded = load_predictions(args.recording)
    if recorded:
        # Align the recorded production predictions with the replayed frames.
        by_timestamp = {}
        for row in recorded:
            by_timestamp.setdefault(float(row.get("timestamp", -1.0)), row)
        recorded = [
            by_timestamp.get(float(entry.get("timestamp", -2.0)), {"detections": []})
            for entry in entries
        ]

    weights = args.sign_weights or ensure_traffic_sign_weights()
    recognizer = TrafficSignRecognizer(
        GTSRBTrafficSignClassifier(weights, device="cpu"),
        confidence_threshold=0.6,
    )
    sign_processor = UnifiedTrafficSignProcessor(recognizer, source="hybrid")
    detectors = {size: YOLOObjectDetector(model_name=args.model, image_size=size)
                 for size in args.sizes}

    per_size: dict[int, list[list[dict]]] = {size: [] for size in args.sizes}
    per_size_conditions: dict[int, list[list[dict]]] = {size: [] for size in args.sizes}
    latencies: dict[int, list[float]] = {size: [] for size in args.sizes}

    for entry in entries:
        frame = build_frame(entry, args.recording)
        for size, detector in detectors.items():
            started = time.perf_counter()
            detections = detector.detect(frame)
            conditions = sign_processor.process_with_detections(frame.image, detections)
            latencies[size].append((time.perf_counter() - started) * 1000.0)
            per_size[size].append([asdict(detection) for detection in detections])
            per_size_conditions[size].append([asdict(item) for item in conditions])

    baseline = args.baseline if args.baseline in per_size else args.sizes[0]
    report: dict = {
        "recording": str(args.recording.resolve()),
        "frames": len(entries),
        "iou_threshold": IOU_THRESHOLD,
        "baseline_size": baseline,
        "model": args.model,
        "sizes": {},
    }

    for size in args.sizes:
        class_counts: dict[str, int] = {}
        for frame_detections in per_size[size]:
            for detection in frame_detections:
                name = detection["class_name"]
                class_counts[name] = class_counts.get(name, 0) + 1
        lat = latencies[size]
        report["sizes"][str(size)] = {
            "detections_total": sum(class_counts.values()),
            "detections_per_class": dict(sorted(class_counts.items())),
            "latency_ms": {
                "mean": statistics.fmean(lat),
                "p95": sorted(lat)[max(0, round(0.95 * len(lat)) - 1)],
                "max": max(lat),
            },
            "traffic_conditions": {
                "total": sum(len(row) for row in per_size_conditions[size]),
                "by_key": count_conditions(per_size_conditions[size]),
            },
        }

    for size in args.sizes:
        if size == baseline:
            continue
        comparison = compare_detections_between(per_size[baseline], per_size[size])
        comparison["from"] = baseline
        comparison["to"] = size
        report["sizes"][str(size)]["vs_baseline"] = comparison
        report["sizes"][str(size)]["conditions_vs_baseline"] = compare_conditions_between(
            per_size_conditions[baseline], per_size_conditions[size]
        )

    if recorded:
        recorded_detections = [row.get("detections", []) for row in recorded]
        comparison = compare_detections_between(recorded_detections, per_size[baseline])
        comparison["from"] = "recorded"
        comparison["to"] = baseline
        report["recorded_predictions_vs_baseline"] = comparison

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    summary = {
        "out": str(args.out),
        "frames": len(entries),
        "sizes": {
            str(size): {
                "detections_total": report["sizes"][str(size)]["detections_total"],
                "mean_ms": round(report["sizes"][str(size)]["latency_ms"]["mean"], 2),
            }
            for size in args.sizes
        },
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())