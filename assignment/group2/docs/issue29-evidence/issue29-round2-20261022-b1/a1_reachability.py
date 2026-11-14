"""A1 -- stop-rule reachability table for issue #29 round 2 (offline only).

Places a TeslaModel3Simple collision footprint at a series of rear-to-ego-origin
distances on the ego lane and on the adjacent (change-target) lane, at the r3c
stop pose, projects it with the measured camera, and evaluates the production
estimator plus the real BasicPlanner obstacle rule.

Usage:
    python a1_reachability.py before <out.json>      # current production code
    python a1_reachability.py after  <out.json>      # after B1/B2 (same code path)

Everything here is offline: no Webots, no Supervisor, no detector.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / "issue29-rootcause-20261022-a1"
sys.path.insert(0, str(OLD))

import analysis_a3 as a3  # noqa: E402  (measured projection helpers of round 1)

from group2_autonomy.core.types import Detection, PerceptionResult  # noqa: E402
from group2_autonomy.perception.distance import (  # noqa: E402
    GroundPlaneDistanceEstimator,
)
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

PROBE = json.loads((OLD / "probe" / "probe_record.json").read_text(encoding="utf-8"))
CAMERA = PROBE["camera"]
EGO = PROBE["ego"]
WIDTH = int(CAMERA["width"])
HEIGHT = int(CAMERA["height"])
HFOV = float(CAMERA["fov_rad"])
VFOV = 2.0 * math.atan((HEIGHT / WIDTH) * math.tan(HFOV / 2.0))
FOCAL = WIDTH / (2.0 * math.tan(HFOV / 2.0))

ROAD_Z = 0.021                      # GRID_ASPHALT surface (round-1 probe)
CAMERA_HEIGHT_TRUE = CAMERA["position"][2] - ROAD_Z        # 1.7178 m
CAMERA_FORWARD_TRUE = PROBE["camera_in_ego_frame"]["forward_m"]  # 1.72 m
ADAPTER_HEIGHT = 1.40               # pre-fix published height
ADAPTER_OFFSET = 0.0                # pre-fix published offset

# Vehicle footprint model (same numbers the planner/bridge use).
FRONT_SWING_M = 3.6775              # ego front bumper ahead of the node origin
LANE_SPACING_M = 3.5                # demo lane-centre spacing
CAR_LENGTH_M = 4.5                  # TeslaModel3Simple collision box
CAR_HALF_WIDTH_M = 0.9
DISTANCES_M = (2, 3, 4, 5, 6, 7, 8, 10, 12)
LANES = (("ego_lane", 0.0), ("adjacent_left_lane", LANE_SPACING_M))


def footprint_corners_world(forward_m: float, lateral_m: float) -> list[list[float]]:
    """Eight corners of the placed car, expressed in world coordinates."""
    axes = a3.axes(EGO["orientation"])
    base = np.asarray(EGO["position"], dtype=float)
    corners = []
    for along in (forward_m, forward_m + CAR_LENGTH_M):
        for side in (lateral_m - CAR_HALF_WIDTH_M, lateral_m + CAR_HALF_WIDTH_M):
            for up in (0.0, 0.7):
                world = (base + along * axes["x"] + side * axes["y"]
                         + (ROAD_Z + up) * axes["z"])
                corners.append([float(world[0]), float(world[1]), float(world[2])])
    return corners


def project_bbox(corners):
    raw = a3.bbox_of(corners, CAMERA, FOCAL, WIDTH, HEIGHT)
    if raw is None:
        return None
    clipped = (max(raw["x_min"], 0.0), max(raw["y_min"], 0.0),
               min(raw["x_max"], float(WIDTH - 1)), min(raw["y_max"], float(HEIGHT - 1)))
    if clipped[2] <= clipped[0] or clipped[3] <= clipped[1]:
        return {"visible": False, "raw": raw}
    return {
        "visible": True,
        "raw": raw,
        "bbox_px": [round(v, 2) for v in clipped],
        "bottom_clipped": bool(raw["y_max"] > HEIGHT - 1),
        "left_clipped": bool(raw["x_min"] < 0.0),
        "right_clipped": bool(raw["x_max"] > WIDTH - 1),
        "top_clipped": bool(raw["y_min"] < 0.0),
    }


def estimate(bbox_px, height_m, offset_m):
    estimator = GroundPlaneDistanceEstimator(
        camera_height_m=height_m,
        vertical_fov_rad=VFOV,
        horizontal_fov_rad=HFOV,
        camera_pitch_rad=0.0,
        camera_forward_offset_m=offset_m,
    )
    detection = Detection(bounding_box=tuple(bbox_px), class_name="vehicle", confidence=0.5)
    return estimator.estimate(detection, image_height_px=HEIGHT, image_width_px=WIDTH)


def planner_for(cruise_mps: float) -> BasicPlanner:
    return BasicPlanner(cruise_speed_mps=cruise_mps, minimum_speed_mps=1.5,
                        stop_distance_m=5.0, slow_distance_m=10.0)


def verdict(detection: Detection, path, cruise_mps: float) -> dict:
    planner = planner_for(cruise_mps)
    perception = PerceptionResult(timestamp=0.0, detections=(detection,),
                                  hazard_detections=None)
    overlap = planner._obstacle_overlaps_path(detection, path)
    speed = float(planner._speed_from_obstacles(perception, path))
    return {
        "overlaps_path": bool(overlap),
        "obstacles_mps": round(speed, 3),
        "stops": bool(speed == 0.0),
        "bites_under_cap": bool(speed < cruise_mps),
    }


def extend_path(path, to_m: float):
    """Continue the frozen path along its final tangent (diagnostic only)."""
    last = path[-1]
    if last[0] >= to_m:
        return path
    previous = path[-2]
    slope = ((last[1] - previous[1]) / (last[0] - previous[0])
             if last[0] != previous[0] else 0.0)
    return tuple(path) + ((float(to_m), float(last[1] + (to_m - last[0]) * slope)),)


def r3c_stop_row() -> dict:
    """The r3c row nearest the probe pose (the run the probe froze)."""
    trace = (HERE.parents[1] / "issue21-evidence" / "serial-round-20261022-r3a"
             / "run-normal-F-left-r3c" / "webots" / "ego_trace.jsonl")
    rows = [json.loads(line) for line in trace.open(encoding="utf-8")]
    return min(rows, key=lambda row: abs(row["simulation_time_s"] - 32.37))


def main(argv: list[str]) -> int:
    phase = argv[1] if len(argv) > 1 else "before"
    out_path = Path(argv[2]) if len(argv) > 2 else HERE / f"a1_reachability_{phase}.json"
    row = r3c_stop_row()
    path = tuple(tuple(float(v) for v in point) for point in row["planned_local_path_m"])

    out = {
        "phase": phase,
        "pose": {
            "source": "probe/issue29_camera_probe.py (r3c stop pose t=32.37 s)",
            "ego_position_xy_m": [round(float(v), 6) for v in EGO["position"][:2]],
            "ego_heading_rad": round(float(row["ego_heading_rad"]), 6),
            "planned_local_path_m": [list(point) for point in path],
            "path_end_m": round(path[-1][0], 3),
        },
        "camera": {
            "model": "pinhole, level, flat ground",
            "height_old_m": ADAPTER_HEIGHT,
            "height_new_m": round(CAMERA_HEIGHT_TRUE, 4),
            "forward_offset_old_m": ADAPTER_OFFSET,
            "forward_offset_new_m": round(CAMERA_FORWARD_TRUE, 3),
            "hfov_rad": HFOV,
            "vfov_rad": round(VFOV, 6),
            "image_px": [WIDTH, HEIGHT],
            "focal_px": round(FOCAL, 3),
            "near_blind_distance_m": round(
                CAMERA_HEIGHT_TRUE / math.tan(VFOV / 2.0), 3),
        },
        "rules": {
            "stop_distance_m": 5.0,
            "slow_distance_m": 10.0,
            "corridor_half_width_m": 1.75,
            "obstacle_lane_margin_m": 0.35,
            "front_bumper_swing_m": FRONT_SWING_M,
        },
        "rows": [],
    }

    for lane_name, lateral_centre in LANES:
        for distance in DISTANCES_M:
            corners = footprint_corners_world(float(distance), lateral_centre)
            projected = project_bbox(corners)
            entry = {
                "lane": lane_name,
                "lateral_centre_m": lateral_centre,
                "rear_to_ego_origin_m": float(distance),
                "front_bumper_gap_true_m": round(distance - FRONT_SWING_M, 3),
            }
            if not projected or not projected.get("visible"):
                entry["projection"] = "outside_image"
                out["rows"].append(entry)
                continue
            entry.update({
                "bbox_px": projected["bbox_px"],
                "bbox_raw": [round(projected["raw"][key], 2)
                             for key in ("x_min", "y_min", "x_max", "y_max")],
                "bottom_clipped": projected["bottom_clipped"],
                "left_clipped": projected["left_clipped"],
                "right_clipped": projected["right_clipped"],
            })
            bbox = tuple(projected["bbox_px"])

            old = estimate(bbox, ADAPTER_HEIGHT, ADAPTER_OFFSET)
            new = estimate(bbox, CAMERA_HEIGHT_TRUE, CAMERA_FORWARD_TRUE)
            entry["old_calibration"] = {
                "distance_m": None if old.distance_m is None else round(old.distance_m, 3),
                "lateral_bounds_m": (None if old.lateral_bounds_m is None
                                     else [round(v, 3) for v in old.lateral_bounds_m]),
                "speed": verdict(old, path, 25.0),
            }
            entry["new_calibration"] = {
                "distance_m": None if new.distance_m is None else round(new.distance_m, 3),
                "lateral_bounds_m": (None if new.lateral_bounds_m is None
                                     else [round(v, 3) for v in new.lateral_bounds_m]),
                "front_bumper_gap_estimated_m": (
                    None if new.distance_m is None
                    else round(float(new.distance_m) - FRONT_SWING_M, 3)),
                "ground_contact_visible": getattr(new, "ground_contact_visible", None),
                "speed_cap_25": verdict(new, path, 25.0),
                "speed_cap_8": verdict(new, path, 8.0),
                "speed_cap_5": verdict(new, path, 5.0),
                # The recorded path ends at 5.01 m, so every station below is
                # judged fail-closed (True) on it. The extended path shows what
                # the corridor verdict would be with a full slow-down horizon.
                "speed_cap_8_extended_path": verdict(new, extend_path(path, 14.0), 8.0),
            }
            out["rows"].append(entry)

    out_path.write_text(json.dumps(out, indent=2) + chr(10), encoding="utf-8")
    print(f"wrote {out_path}")
    print(summarise(out))
    return 0


def summarise(out: dict) -> str:
    head = ("lane                 d_m  bbox_px                        clip(b/l/r) "
            "  old_m  new_m  new_lat              ovl ovl_ext  v25   v8    v5   gt_vis")
    lines = [head]
    for row in out["rows"]:
        if "new_calibration" not in row:
            lines.append(f"{row['lane']:<20} {row['rear_to_ego_origin_m']:>4}  outside_image")
            continue
        new = row["new_calibration"]
        old = row["old_calibration"]
        lat = new["lateral_bounds_m"]
        lines.append(
            f"{row['lane']:<20} {row['rear_to_ego_origin_m']:>4}  "
            f"{str(row['bbox_px']):<30} "
            f"{int(row['bottom_clipped'])}{int(row['left_clipped'])}{int(row['right_clipped'])}"
            f"        {old['distance_m']:>5}  {new['distance_m']:>5}  "
            f"{str(lat):<20} {int(new['speed_cap_25']['overlaps_path'])}   "
            f"{int(new['speed_cap_8_extended_path']['overlaps_path'])}      "
            f"{new['speed_cap_25']['obstacles_mps']:>5} "
            f"{new['speed_cap_8']['obstacles_mps']:>5} "
            f"{new['speed_cap_5']['obstacles_mps']:>5}  "
            f"{str(new['ground_contact_visible']):>5}")
    return chr(10).join(lines)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
