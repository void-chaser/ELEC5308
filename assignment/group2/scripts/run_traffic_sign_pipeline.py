"""Run the traffic-sign recognition pipeline on a user-provided image."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from group2_autonomy.perception.traffic_sign import (
    TrafficSignCandidateDetector,
    TrafficSignPipeline,
    TrafficSignRecognizer,
)
from group2_autonomy.perception.traffic_sign_model import (
    GTSRBTrafficSignClassifier,
)
from group2_autonomy.perception.traffic_sign_weights import (
    ensure_traffic_sign_weights,
)


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments."""

    parser = argparse.ArgumentParser(
        description="Run traffic-sign recognition on one RGB road image."
    )

    parser.add_argument(
        "--image",
        type=Path,
        required=True,
        help="Path to the input road image.",
    )

    parser.add_argument(
        "--weights",
        type=Path,
        default=None,
        help=(
            "Optional traffic-sign checkpoint. "
            "If omitted, the verified project weights are downloaded "
            "automatically when needed."
        ),
    )

    parser.add_argument(
        "--confidence-threshold",
        type=float,
        default=0.6,
        help="Minimum classifier confidence for a supported sign.",
    )

    parser.add_argument(
        "--min-area-px",
        type=float,
        default=100.0,
        help="Minimum colour-contour area for a sign candidate.",
    )

    return parser.parse_args()


def main() -> None:
    args = parse_args()

    image_bgr = cv2.imread(str(args.image))

    if image_bgr is None:
        raise FileNotFoundError(
            f"Could not read image: {args.image}"
        )

    image_rgb = cv2.cvtColor(
        image_bgr,
        cv2.COLOR_BGR2RGB,
    )

    detector = TrafficSignCandidateDetector(
        min_area_px=args.min_area_px,
    )

    if args.weights is None:
        weights_path = ensure_traffic_sign_weights()
    else:
        weights_path = args.weights

        if not weights_path.is_file():
            raise FileNotFoundError(
                "Custom traffic-sign weights were not found at "
                f"{weights_path}."
            )

    classifier = GTSRBTrafficSignClassifier(
        weights_path,
        device="cpu",
    )

    recognizer = TrafficSignRecognizer(
        classifier,
        confidence_threshold=args.confidence_threshold,
    )

    pipeline = TrafficSignPipeline(
        detector,
        recognizer,
    )

    conditions = pipeline.process(image_rgb)

    print(f"Detected traffic conditions: {len(conditions)}")

    for index, condition in enumerate(
        conditions,
        start=1,
    ):
        print(
            f"Condition {index}: "
            f"type={condition.condition_type} | "
            f"state={condition.state} | "
            f"confidence={condition.confidence:.3f} | "
            f"bbox={condition.bounding_box}"
        )


if __name__ == "__main__":
    main()