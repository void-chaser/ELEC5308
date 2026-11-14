"""Evaluate the trained classifier on the supported MVP traffic-sign classes."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch
from torchvision.datasets import GTSRB

from group2_autonomy.perception.traffic_sign_model import (
    GTSRBTrafficSignClassifier,
)

GTSRB_CLASS_NAMES = {
    1: "speed_limit_30",
    2: "speed_limit_50",
    3: "speed_limit_60",
    5: "speed_limit_80",
    14: "stop",
    17: "no_entry",
    35: "mandatory_straight",
    38: "mandatory_keep_right",
    39: "mandatory_keep_left",
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    base = Path(__file__).resolve().parents[1]
    parser.add_argument("--data-root", type=Path, default=base / "data/gtsrb")
    parser.add_argument("--weights", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--threads", type=int, default=1)
    args = parser.parse_args()
    if args.threads < 1:
        parser.error("--threads must be positive")
    torch.set_num_threads(args.threads)
    data_root = args.data_root
    weights_path = args.weights or data_root / "traffic_sign_cnn.pt"

    dataset = GTSRB(
        root=data_root,
        split="test",
        download=False,
    )

    classifier = GTSRBTrafficSignClassifier(
        weights_path,
        device="cpu",
    )

    correct = 0
    total = 0

    class_correct: dict[str, int] = defaultdict(int)
    class_total: dict[str, int] = defaultdict(int)

    mistakes: dict[tuple[str, str], int] = defaultdict(int)

    for image, class_id in dataset:
        if class_id not in GTSRB_CLASS_NAMES:
            continue

        expected = GTSRB_CLASS_NAMES[class_id]

        image_np = np.asarray(
            image.convert("RGB"),
            dtype=np.uint8,
        )

        prediction = classifier.predict(image_np)

        total += 1
        class_total[expected] += 1

        if prediction.label == expected:
            correct += 1
            class_correct[expected] += 1
        else:
            mistakes[(expected, prediction.label)] += 1

    accuracy = correct / total if total else 0.0

    print(f"MVP samples: {total}")
    print(f"MVP accuracy: {accuracy:.4f}")
    print()

    print("Per-class accuracy:")

    for label in GTSRB_CLASS_NAMES.values():
        count = class_total[label]
        correct_count = class_correct[label]

        class_accuracy = correct_count / count if count > 0 else 0.0

        print(f"{label:24s} {correct_count:4d}/{count:4d} accuracy={class_accuracy:.4f}")

    print()
    print("Most common mistakes:")

    sorted_mistakes = sorted(
        mistakes.items(),
        key=lambda item: item[1],
        reverse=True,
    )

    for (expected, predicted), count in sorted_mistakes[:10]:
        print(f"{expected:24s} -> {predicted:24s}: {count}")

    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        report = {
            "dataset": "GTSRB test split; supported nine classes only",
            "samples": total,
            "correct": correct,
            "accuracy": accuracy,
            "per_class": {
                label: {
                    "samples": class_total[label],
                    "correct": class_correct[label],
                    "accuracy": class_correct[label] / class_total[label]
                    if class_total[label]
                    else None,
                }
                for label in GTSRB_CLASS_NAMES.values()
            },
            "mistakes": [
                {"expected": expected, "predicted": predicted, "count": count}
                for (expected, predicted), count in sorted_mistakes
            ],
            "note": "Crop classification only: does not measure road-scene detection or temporal tracking.",
        }
        args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
