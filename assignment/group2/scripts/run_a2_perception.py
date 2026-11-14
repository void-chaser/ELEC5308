"""Replay video or labelled images through A2 perception, without Webots."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2

from group2_autonomy.core.types import ImageFrame
from group2_autonomy.perception.evaluation import (
    PerceptionEvaluator,
    draw_perception,
    result_record,
)
from group2_autonomy.perception.runtime import build_a2_perception


def inputs(args):
    if args.image:
        image = cv2.imread(str(args.image))
        if image is None:
            raise FileNotFoundError(args.image)
        yield image, 0.0, {}
    elif args.manifest:
        with args.manifest.open(encoding="utf-8") as file:
            for index, line in enumerate(file):
                if not line.strip():
                    continue
                item = json.loads(line)
                path = args.manifest.parent / item["image"]
                image = cv2.imread(str(path))
                if image is None:
                    raise FileNotFoundError(path)
                yield image, item.get("timestamp", index / 10), item
    else:
        capture = cv2.VideoCapture(str(args.video))
        if not capture.isOpened():
            raise FileNotFoundError(f"Cannot open video: {args.video}")
        fps = capture.get(cv2.CAP_PROP_FPS)
        fps = fps if fps > 0 else 30.0
        index = 0
        try:
            while True:
                ok, image = capture.read()
                if not ok:
                    break
                yield image, index / fps, {}
                index += 1
        finally:
            capture.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument(
        "--image", type=Path, help="Single-frame detection preview; traffic stays unconfirmed"
    )
    source.add_argument("--video", type=Path)
    source.add_argument("--manifest", type=Path, help="JSONL image sequence, optional annotations")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--model", default="yolo26n.pt")
    parser.add_argument("--sign-weights", type=Path)
    parser.add_argument("--sign-source", choices=["colour", "hybrid", "yolo"], default="hybrid")
    parser.add_argument("--class-map", type=Path, help="JSON model-name -> project-name mapping")
    parser.add_argument("--confidence", type=float, default=0.3)
    parser.add_argument("--image-size", type=int, default=1280)
    parser.add_argument(
        "--camera-info", type=Path, help="Actual calibration JSON; never fabricated"
    )
    parser.add_argument(
        "--no-tracking",
        action="store_true",
        help="Evaluate raw detector recall instead of confirmed tracks",
    )
    parser.add_argument("--save-frames", action="store_true")
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()
    if args.max_frames < 0:
        parser.error("--max-frames must be non-negative")
    args.output.mkdir(parents=True, exist_ok=True)
    camera = json.loads(args.camera_info.read_text()) if args.camera_info else None
    mapping = json.loads(args.class_map.read_text()) if args.class_map else None
    pipeline = build_a2_perception(
        model_name=args.model,
        sign_weights=args.sign_weights,
        sign_source=args.sign_source,
        confidence=args.confidence,
        image_size=args.image_size,
        class_mapping=mapping,
        enable_tracking=not (args.no_tracking or args.image),
    )
    evaluator = PerceptionEvaluator()
    prediction_path = args.output / "predictions.jsonl"
    with prediction_path.open("w", encoding="utf-8") as file:
        for index, (image, timestamp, item) in enumerate(inputs(args)):
            if args.max_frames and index >= args.max_frames:
                break
            frame = ImageFrame(
                cv2.cvtColor(image, cv2.COLOR_BGR2RGB),
                timestamp,
                index,
                camera_info=item.get("camera_info", camera),
            )
            start = time.perf_counter()
            result = pipeline.process(frame)
            record = result_record(result, latency_ms=(time.perf_counter() - start) * 1000)
            file.write(json.dumps(record) + "\n")
            evaluator.update(record, item.get("annotations"))
            if args.save_frames:
                path = args.output / f"frame_{index:06d}.jpg"
                if not cv2.imwrite(str(path), draw_perception(frame.image, record)):
                    raise OSError(f"Cannot write {path}")
    if not evaluator.frames:
        raise ValueError("No input frames were read")
    report = evaluator.report()
    report["configuration"] = {
        "model": args.model,
        "tracking_enabled": not bool(args.no_tracking or args.image),
        "sign_source": args.sign_source,
        "confidence": args.confidence,
        "image_size": args.image_size,
    }
    report_path = args.output / "report.json"
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"Saved {prediction_path} and {report_path}")


if __name__ == "__main__":
    main()
