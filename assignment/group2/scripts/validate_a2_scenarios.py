"""Deterministic perception-logic scenarios, not detector accuracy measurements."""

import argparse
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np

from group2_autonomy.core.types import Detection, ImageFrame, LaneResult, TrafficCondition
from group2_autonomy.perception.hazard import HazardFilter
from group2_autonomy.perception.sign_tracking import TrafficSignTracker
from group2_autonomy.perception.traffic_light import TrafficLightProcessor


def validate():
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    frame = ImageFrame(
        image,
        0,
        0,
        {
            "projection_model": "perspective",
            "horizontal_fov_rad": 2 * math.pi / 3,
            "vertical_fov_rad": math.pi / 2,
            "camera_height_m": 1.5,
            "camera_pitch_rad": 0,
        },
    )
    lane = LaneResult(centreline=((0, 0), (20, 0)), confidence=1)
    filter_stage = HazardFilter()
    cases = []
    for name, kind, lateral, expected in (
        ("side_vehicle", "vehicle", 3.5, False),
        ("forward_vehicle", "vehicle", 0, True),
        ("off_path_false_pedestrian", "pedestrian", 6, False),
        ("roadside_relevant_pedestrian", "pedestrian", 2.8, True),
        ("crossing_pedestrian_entering_corridor", "pedestrian", 1.0, True),
    ):
        x = 100 - lateral * (100 / math.tan(math.pi / 3)) / 4
        detection = Detection((x - 5, 40, x + 5, 68.75), kind, 0.33, 1, 4)
        selected = bool(filter_stage.filter(frame, (detection,), lane))
        cases.append(
            {
                "name": name,
                "passed": selected == expected,
                "expected_relevant": expected,
                "actual_relevant": selected,
            }
        )
    tracker = TrafficSignTracker()
    wrong = TrafficCondition("speed_limit", "50", 0.95, bounding_box=(20, 20, 40, 40))
    outputs = [tracker.update((wrong,))[0].state]
    for _ in range(3):
        outputs.append(tracker.update((replace(wrong, state="80"),))[0].state)
    cases.append(
        {
            "name": "partial_sign_converges",
            "passed": outputs == ["unknown"] * 3 + ["80"],
            "states": outputs,
        }
    )
    processor = TrafficLightProcessor()
    box = Detection((20, 10, 40, 70), "traffic_light", 0.9)
    outputs = []
    for colour in ((0, 255, 0),) * 3 + ((255, 0, 0),) * 3:
        lamp = image.copy()
        lamp[20:30, 25:35] = colour
        outputs.append(processor.process(lamp, (box,))[0].state)
    cases.append(
        {
            "name": "green_to_red_confirmation",
            "passed": outputs == ["unknown", "unknown", "green", "unknown", "unknown", "red"],
            "states": outputs,
        }
    )
    return {
        "kind": "synthetic logic validation; boxes and calibration are supplied",
        "passed": all(c["passed"] for c in cases),
        "cases": cases,
        "note": "Does not measure YOLO recall or physical distance accuracy.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = validate()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
