"""Phase 3 offline replay: P1, P2 and P3 for the issue #29 lidar channel.

P1 replays the S1 (normal_F_left) shadow run: every recorded scan and planned
path of the run is fed to the real planner obstacle rule with the bumper-gap
semantics. Two channels are replayed separately because the trace keeps only
the nearest overlapping camera detection, not every bbox:

* the lidar channel alone (scan + path, no camera detections), which is the
  new near-field channel;
* the camera channel alone (the recorded nearest overlap, with the recorded
  lateral bounds), which is what the fusion keeps for an unassociated
  detection.

The fused channel is a subset of those two, so "neither channel produces a
0 m/s target" is a valid bound for the fused result.

P2 replays the S2 (adjacent_lane_actor_F_left) run the same way, then reports
the first stop, the bumper gap there, whether the stop is released, and the
stopping distance estimated from the recorded speed and the controller brake
output.

P3 is a truth-driven geometry table at the recorded lane-change stop pose: a
TeslaModel3Simple is placed 2-12 m ahead in the ego lane and in the adjacent
lane, its scan is ray-cast from the true footprint, its bbox is the true
projection of that footprint into the demo camera, the camera detection comes
from the production ground-plane estimator, and the expected verdict comes
from the truth footprint against the same corridor.

Run with the elec5308 interpreter from the repository root; see commands.log
for the exact invocation.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import shadow_oracle as oracle  # noqa: E402

from group2_autonomy.core import Detection, PerceptionResult, RangeScan  # noqa: E402
from group2_autonomy.perception.distance import GroundPlaneDistanceEstimator  # noqa: E402
from group2_autonomy.perception.range_obstacles import (  # noqa: E402
    RangeObstacleExtractor,
    fuse_range_scan,
    path_with_tangent_extension,
    point_to_polyline_distance,
)
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

FRONT_OVERHANG_M = 3.6775
CRUISE_MPS = 25.0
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
STEP_RAD = math.pi / 180.0
ANGLE_MIN_RAD = math.pi / 2.0 - 0.5 * STEP_RAD
LIDAR_MOUNT_FORWARD_M = 3.91

#: The frozen remaining lane-change path at the recorded stop pose, taken from
#: the round-2 normal_F_left trace at t = 32.37 s (7 points, 5.009 m long).
STOP_PATH = (
    (0.0, 0.0),
    (0.9956943588564173, 0.04878577596275593),
    (1.9928085210339757, -0.02611650196852773),
    (2.987573104280225, -0.12819326554953764),
    (3.980120918874917, -0.24999200170942062),
    (4.971266548910479, -0.38275561504455197),
    (5.0085789779701955, -0.38776892678177943),
)
STOP_EGO_POSE = (-154.93745179028247, -67.44095614323597, 1.7103435921498384)


def planner() -> BasicPlanner:
    return BasicPlanner(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=1.0,
        fallback_speed_mps=0.0,
        min_lane_confidence=0.3,
        slow_distance_m=10.0,
        obstacle_lane_margin_m=0.35,
        radius_speed_floor_mps=15.0,
        stop_sign_slow_distance_m=45.0,
        max_perception_age_s=0.30,
        front_overhang_m=FRONT_OVERHANG_M,
    )


def scan_from_record(record) -> RangeScan:
    return RangeScan(
        timestamp=record["timestamp_s"],
        angle_min_rad=record["angle_min_rad"],
        angle_increment_rad=record["angle_increment_rad"],
        ranges_m=tuple(
            float("inf") if value is None else value / 1000.0
            for value in record["range_mm"]
        ),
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


def replay_lidar_only(rows, limit):
    instance = planner()
    samples = []
    for row in rows:
        record = row.get("lidar_scan")
        if not record:
            continue
        path = tuple((float(x), float(y)) for x, y in row.get("planned_local_path_m") or ())
        if len(path) < 2:
            continue
        scan = scan_from_record(record)
        perception = PerceptionResult(timestamp=scan.timestamp, detections=(),
                                      range_scan=scan, camera_info=CAMERA_INFO)
        speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))
        fusion = instance.last_range_fusion or {}
        nearest = fusion.get("nearest_in_corridor")
        samples.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "speed_mps": speed,
            "in_corridor_count": fusion.get("in_corridor_count"),
            "nearest_forward_m": None if nearest is None else nearest["forward_m"],
            "nearest_clearance_m": None if nearest is None else nearest["clearance_m"],
            "nearest_point_count": None if nearest is None else nearest["point_count"],
        })
        if limit and len(samples) >= limit:
            break
    return samples


def replay_camera_only(rows, limit):
    """Replay the recorded nearest overlap through the bumper-gap rule."""
    instance = planner()
    samples = []
    for row in rows:
        sources = row.get("speed_limit_sources") or {}
        nearest = sources.get("obstacle_nearest")
        if nearest is None:
            continue
        path = tuple((float(x), float(y)) for x, y in row.get("planned_local_path_m") or ())
        detection = Detection(
            bounding_box=(0.0, 0.0, 1.0, 1.0),
            class_name=str(nearest["class_name"]),
            confidence=float(nearest["confidence"]),
            distance_m=float(nearest["distance_m"]),
            lateral_bounds_m=tuple(float(v) for v in nearest["lateral_bounds_m"]),
        )
        perception = PerceptionResult(timestamp=float(row["simulation_time_s"]),
                                      detections=(detection,))
        speed = float(instance._speed_from_obstacles(
            perception, path if len(path) >= 2 else None,
            corridor_path=path if len(path) >= 2 else None,
        ))
        samples.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "speed_mps": speed,
            "forward_m": float(nearest["distance_m"]),
            "clearance_m": float(nearest["distance_m"]) - FRONT_OVERHANG_M,
        })
        if limit and len(samples) >= limit:
            break
    return samples


def summarise(samples, label):
    zeros = [sample for sample in samples if sample["speed_mps"] == 0.0]
    return {
        "channel": label,
        "cycles": len(samples),
        "zero_speed_cycles": len(zeros),
        "first_zero": zeros[0] if zeros else None,
        "minimum_speed_mps": min((sample["speed_mps"] for sample in samples), default=None),
    }


def car_scan_and_polygon(forward, lateral, ego_pose, proto="TeslaModel3Simple"):
    """Truth footprint, ray-cast scan and true corridor verdict for one placement."""
    actor = {
        "proto": proto,
        "x_m": ego_pose[0] + math.cos(ego_pose[2]) * forward - math.sin(ego_pose[2]) * lateral,
        "y_m": ego_pose[1] + math.sin(ego_pose[2]) * forward + math.cos(ego_pose[2]) * lateral,
        "yaw_rad": ego_pose[2],
    }
    polygons = oracle.polygons_vehicle_frame(
        actor, (ego_pose[0], ego_pose[1]), ego_pose[2]
    )
    origin = (LIDAR_MOUNT_FORWARD_M, 0.0)
    ranges = [float("inf")] * 180
    for index in range(180):
        angle = ANGLE_MIN_RAD + index * -STEP_RAD
        predicted = min(
            (value for value in
             (oracle.ray_polygon_range(origin, angle, polygon) for polygon in polygons)
             if value is not None),
            default=None,
        )
        if predicted is not None and predicted <= 25.0:
            ranges[index] = predicted
    scan = RangeScan(
        timestamp=0.0,
        angle_min_rad=ANGLE_MIN_RAD,
        angle_increment_rad=-STEP_RAD,
        ranges_m=tuple(ranges),
        max_range_m=80.0,
        mount_forward_m=LIDAR_MOUNT_FORWARD_M,
        mount_up_m=0.45,
    )
    return actor, polygons, scan


def project_ground_point(forward, lateral):
    """Project one ground point into the demo camera image."""
    depth = forward - CAMERA_INFO["camera_forward_offset_m"]
    if depth <= 0.05:
        return None
    focal_h = CAMERA_INFO["width"] / (2.0 * math.tan(CAMERA_INFO["horizontal_fov_rad"] / 2.0))
    focal_v = CAMERA_INFO["height"] / (2.0 * math.tan(CAMERA_INFO["vertical_fov_rad"] / 2.0))
    column = CAMERA_INFO["width"] / 2.0 - focal_h * lateral / depth
    row = CAMERA_INFO["height"] / 2.0 + focal_v * CAMERA_INFO["camera_height_m"] / depth
    return column, row


def true_polygon_bbox(polygons):
    columns = []
    rows = []
    for polygon in polygons:
        for forward, lateral in polygon:
            projected = project_ground_point(forward, lateral)
            if projected is None:
                continue
            columns.append(projected[0])
            rows.append(projected[1])
    if not columns:
        return None
    left, right = min(columns), max(columns)
    top, bottom = min(rows), max(rows)
    # A footprint entirely outside the image is not a camera detection.
    if right < 0.0 or left > CAMERA_INFO["width"] - 1.0:
        return None
    if bottom < 0.0 or top > CAMERA_INFO["height"] - 1.0:
        return None
    return (
        max(0.0, left),
        max(0.0, top),
        min(CAMERA_INFO["width"] - 1.0, right),
        min(CAMERA_INFO["height"] - 1.0, bottom),
    )


def camera_detection(bbox):
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=CAMERA_INFO["camera_height_m"],
        vertical_fov_rad=CAMERA_INFO["vertical_fov_rad"],
        horizontal_fov_rad=CAMERA_INFO["horizontal_fov_rad"],
        camera_pitch_rad=CAMERA_INFO["camera_pitch_rad"],
        camera_forward_offset_m=CAMERA_INFO["camera_forward_offset_m"],
    )
    detection = Detection(bounding_box=bbox, class_name="vehicle", confidence=0.6)
    return estimator.estimate(
        detection,
        image_height_px=CAMERA_INFO["height"],
        image_width_px=CAMERA_INFO["width"],
    )


def p3_table():
    ego_pose = STOP_EGO_POSE
    path = STOP_PATH
    extended = path_with_tangent_extension(path, 10.0 + FRONT_OVERHANG_M)
    rows = []
    for lane, lane_offset in (("ego", 0.0), ("adjacent", 3.5)):
        for distance in range(2, 13):
            actor, polygons, scan = car_scan_and_polygon(distance, lane_offset, ego_pose)
            corridor_distance = min(
                point_to_polyline_distance(point, extended)
                for polygon in polygons for point in polygon
            )
            intersects = corridor_distance <= 1.75 + 0.35
            clearance = min(point[0] for polygon in polygons for point in polygon) - FRONT_OVERHANG_M
            bbox = true_polygon_bbox(polygons)
            detection = camera_detection(bbox) if bbox is not None else None
            extractor = RangeObstacleExtractor(front_overhang_m=FRONT_OVERHANG_M,
                                               margin_m=0.35, slow_distance_m=10.0)
            fused, diagnostics = fuse_range_scan(
                scan=scan,
                detections=() if detection is None else (detection,),
                camera_info=CAMERA_INFO,
                path=path,
                extractor=extractor,
            )
            instance = planner()
            perception = PerceptionResult(timestamp=0.0, detections=fused,
                                          camera_info=CAMERA_INFO)
            speed = float(instance._speed_from_obstacles(perception, path, corridor_path=path))
            if not intersects:
                expected = "no_effect"
            elif clearance <= 5.0:
                expected = "stop"
            elif clearance <= 10.0:
                expected = "slow"
            else:
                expected = "no_effect"
            observed = ("stop" if speed == 0.0
                        else ("no_effect" if speed >= CRUISE_MPS - 1e-6 else "slow"))
            rows.append({
                "lane": lane,
                "node_origin_forward_m": distance,
                "true_clearance_m": clearance,
                "corridor_distance_m": corridor_distance,
                "intersects_corridor": intersects,
                "expected": expected,
                "observed": observed,
                "match": expected == observed,
                "speed_mps": speed,
                "bbox_px": None if bbox is None else [round(v, 2) for v in bbox],
                "camera_distance_m": None if detection is None else detection.distance_m,
                "camera_ground_contact_visible": (
                    None if detection is None else detection.ground_contact_visible),
                "associated": diagnostics["associated_detections"],
                "lidar_only": diagnostics["lidar_only_count"],
                "dropped": diagnostics["dropped_detections"],
            })
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--p1-trace", required=True)
    parser.add_argument("--p2-trace", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args(argv)

    p1_rows = list(read_trace(args.p1_trace))
    p2_rows = list(read_trace(args.p2_trace))

    p1_lidar = replay_lidar_only(p1_rows, args.limit)
    p1_camera = replay_camera_only(p1_rows, args.limit)
    p2_lidar = replay_lidar_only(p2_rows, args.limit)
    p2_camera = replay_camera_only(p2_rows, args.limit)

    window = [
        sample for sample in p1_lidar
        if 28.0 <= sample["simulation_time_s"] <= 36.0
    ]
    p2_zero = next((sample for sample in p2_lidar if sample["speed_mps"] == 0.0), None)
    p2_release = None
    if p2_zero is not None:
        p2_release = next(
            (sample for sample in p2_lidar
             if sample["simulation_time_s"] > p2_zero["simulation_time_s"]
             and sample["speed_mps"] > 0.0),
            None,
        )
    # Stopping distance from the recorded speed at the stop decision, with a
    # conservative 4.0 m/s^2 deceleration measured from the S2 trace under full
    # brake (3.36 -> 0.02 m/s in 0.8 s).
    stopping_distance = 0.0
    stop_speed = 0.0
    if p2_zero is not None:
        row = next((item for item in p2_rows
                    if abs(item["simulation_time_s"] - p2_zero["simulation_time_s"]) < 1e-6), None)
        stop_speed = float(row["ego_speed_mps"]) if row else 0.0
        stopping_distance = stop_speed ** 2 / (2.0 * 4.0)

    report = {
        "p1": {
            "lidar_only": summarise(p1_lidar, "lidar"),
            "camera_only": summarise(p1_camera, "camera"),
            "window_28_36": window,
        },
        "p2": {
            "lidar_only": summarise(p2_lidar, "lidar"),
            "camera_only": summarise(p2_camera, "camera"),
            "first_zero": p2_zero,
            "released_after_zero": p2_release,
            "stopping_distance_m": stopping_distance,
            "speed_at_stop_mps": stop_speed,
            "predicted_final_gap_m": (
                None if p2_zero is None else p2_zero["nearest_clearance_m"] - stopping_distance
            ),
        },
        "p3": p3_table(),
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps({
        "p1": {key: value for key, value in report["p1"].items() if key != "window_28_36"},
        "p2": {key: value for key, value in report["p2"].items()},
        "p3_mismatches": [row for row in report["p3"] if not row["match"]],
        "p3_rows": len(report["p3"]),
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
