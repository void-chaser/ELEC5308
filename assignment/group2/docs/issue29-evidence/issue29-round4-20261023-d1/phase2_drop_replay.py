"""Round-4 phase 2: what the hardened drop rule does to the round-3 S1 cycles.

The trace does not record the bounding box of a detection that the fusion
dropped, so the 410 dropped cycles cannot be replayed from the recorded boxes.
They can be replayed from the recorded scan: the dropped detection belonged to
an out-of-corridor vehicle whose clusters are still in the scan. Two box models
bracket the unknown camera box:

* "cluster": the box is the column span of one out-of-corridor cluster;
* "union":   the box is the column span of every out-of-corridor cluster (the
             whole visible car, the largest plausible box).

Each is grown by a margin of 0/5/10/20/30 px and fed to the real
fuse_range_scan. The "cluster" rows are the pessimistic bound for dropping (the
box is as narrow as possible) and the "union" rows the optimistic one; the real
number comes from the phase-4 Webots run.
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "examples" / "webots_demo" / "tools"))

from group2_autonomy.core import Detection, RangeScan  # noqa: E402
from group2_autonomy.perception.range_obstacles import (  # noqa: E402
    RangeObstacleExtractor,
    _column_overlap_ratio,
    fuse_range_scan,
    pixel_column_range,
)

CAMERA_INFO = {
    "width": 320,
    "height": 180,
    "projection_model": "perspective",
    "horizontal_fov_rad": 1.0,
    "vertical_fov_rad": 2.0 * math.atan((180 / 320) * math.tan(0.5)),
    "camera_height_m": 1.7178,
    "camera_pitch_rad": 0.0,
    "camera_forward_offset_m": 1.72,
}
FRONT_OVERHANG_M = 3.6775
#: Median camera ground-range bias measured on the S1 run (round 3, 120 cycles).
CAMERA_RANGE_BIAS_M = 1.94
MARGINS_PX = (0.0, 5.0, 10.0, 20.0, 30.0)
MARGIN_ROW_Y = (60.0, 170.0)


def scan_from_record(record) -> RangeScan:
    return RangeScan(
        timestamp=record["timestamp_s"],
        angle_min_rad=record["angle_min_rad"],
        angle_increment_rad=record["angle_increment_rad"],
        ranges_m=tuple(float("inf") if value is None else value / 1000.0
                       for value in record["range_mm"]),
        max_range_m=record["max_range_m"],
        mount_forward_m=record["mount_forward_m"],
        mount_left_m=record["mount_left_m"],
        mount_up_m=record["mount_up_m"],
        mount_yaw_rad=record["mount_yaw_rad"],
    )


def read_trace(path):
    with pathlib.Path(path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)

    extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M,
                                       margin_m=0.35, slow_distance_m=10.0)
    cycles = []
    total_dropped = 0
    skipped_no_path = 0
    for row in read_trace(args.trace):
        record = row.get("lidar_scan")
        fusion = (row.get("speed_limit_sources") or {}).get("range_fusion") or {}
        if not record or not fusion.get("dropped_detections"):
            continue
        total_dropped += fusion["dropped_detections"]
        path = tuple((float(x), float(y)) for x, y in row.get("planned_local_path_m") or ())
        if len(path) < 2:
            skipped_no_path += 1
            continue
        scan = scan_from_record(record)
        obstacles = extractor.extract(scan, path)
        projected = []
        for obstacle in obstacles:
            columns = pixel_column_range(obstacle.points_m, CAMERA_INFO)
            if columns is None or obstacle.in_corridor:
                continue
            projected.append((obstacle, columns))
        if not projected:
            skipped_no_path += 1
            continue
        # The dropped detection belonged to a vehicle outside the corridor. The
        # nearest such cluster is its nearest face; the union of all of them is
        # the largest box the camera could have drawn around the same car.
        nearest = min(projected, key=lambda item: item[0].forward_m)
        cycles.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "nearest": nearest,
            "union": (min(item[1][0] for item in projected),
                      max(item[1][1] for item in projected)),
            "scan": scan,
            "path": path,
            "dropped": int(fusion["dropped_detections"]),
        })
    if not cycles:
        raise SystemExit("no dropped cycle could be replayed")

    table = []
    for model in ("cluster", "union"):
        for margin in MARGINS_PX:
            still_dropped = 0
            kept = 0
            for cycle in cycles:
                if model == "cluster":
                    obstacle, columns = cycle["nearest"]
                    distance_m = obstacle.forward_m + CAMERA_RANGE_BIAS_M
                else:
                    columns = cycle["union"]
                    distance_m = cycle["nearest"][0].forward_m + CAMERA_RANGE_BIAS_M
                bbox = (columns[0] - margin, MARGIN_ROW_Y[0], columns[1] + margin,
                        MARGIN_ROW_Y[1])
                detection = Detection(bounding_box=bbox, class_name="vehicle",
                                      confidence=0.6, distance_m=distance_m)
                fused, diagnostics = fuse_range_scan(
                    scan=cycle["scan"], detections=(detection,), camera_info=CAMERA_INFO,
                    path=cycle["path"], extractor=extractor,
                )
                if diagnostics["dropped_detections"]:
                    still_dropped += 1
                else:
                    kept += 1
            table.append({
                "box_model": model,
                "bbox_margin_px": margin,
                "cycles": len(cycles),
                "still_dropped": still_dropped,
                "kept": kept,
                "dropped_share": still_dropped / len(cycles),
            })

    report = {
        "trace": args.trace,
        "recorded_dropped_detections": total_dropped,
        "recorded_dropped_cycles": sum(cycle["dropped"] for cycle in cycles),
        "replayed_cycles": len(cycles),
        "skipped_cycles": skipped_no_path,
        "camera_range_bias_m": CAMERA_RANGE_BIAS_M,
        "sensitivity": table,
        "note": ("A cycle is replayed only when the trace recorded a dropped detection and "
                 "the scan plus planned path are both present. The camera box is rebuilt "
                 "from the associated cluster's columns, so the margin column is the "
                 "unknown; the real number comes from the phase-4 Webots run."),
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
