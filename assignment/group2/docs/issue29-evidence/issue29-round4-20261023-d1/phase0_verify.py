"""Phase 0: re-verify the five facts E1-E5 of the round-4 executor prompt.

Everything here reads the round-3 evidence (already committed / on disk) and the
current source. Nothing is modified and no Webots instance is started.

Run:  python docs/issue29-evidence/issue29-round4-20261023-d1/phase0_verify.py
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
HERE = pathlib.Path(__file__).resolve().parent
R3 = ROOT / "docs" / "issue29-evidence" / "issue29-round3-20261023-c1"

sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.core import Detection, PerceptionResult, RangeScan  # noqa: E402
from group2_autonomy.perception.range_obstacles import (  # noqa: E402
    RangeObstacleExtractor,
    _column_overlap_ratio,
    fuse_range_scan,
)
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402


def read_jsonl(path):
    with pathlib.Path(path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def e1_n1_static_start():
    """N1 never moved: the 8 m car stopped it before it left the start pose."""
    trace = R3 / "phase4-neg-adjacent-lane-actor-F-left" / "ego_trace.jsonl"
    rows = list(read_jsonl(trace))
    positions = {tuple(round(float(v), 3) for v in row["ego_position_xy_m"]) for row in rows}
    first = rows[0]["ego_position_xy_m"]
    drift_m = max(max(abs(float(row["ego_position_xy_m"][axis]) - float(first[axis]))
                      for axis in (0, 1))
                  for row in rows)
    settled = [row for row in rows if float(row["simulation_time_s"]) >= 1.0]
    speeds = [float(row["ego_speed_mps"]) for row in settled]
    before = [row for row in rows if float(row["simulation_time_s"]) < 2.0]
    after = [row for row in rows if float(row["simulation_time_s"]) >= 2.01]
    zero_after = [row for row in after
                  if (row.get("speed_limit_sources") or {}).get("obstacles_mps") == 0.0]
    reasons = {}
    for row in rows:
        key = row.get("final_gate_reason")
        reasons[key] = reasons.get(key, 0) + 1
    return {
        "trace": str(trace.relative_to(ROOT)),
        "cycle_count": len(rows),
        "distinct_positions": [list(item) for item in positions],
        "max_speed_mps_after_1s": max(speeds),
        "max_speed_mps_whole_run": max(float(row["ego_speed_mps"]) for row in rows),
        "max_position_drift_m": drift_m,
        "before_2s_speed_limit": sorted(
            {(row.get("speed_limit_sources") or {}).get("obstacles_mps") for row in before},
            key=lambda item: (item is not None, item)),
        "before_2s_gate_reasons": sorted({row.get("final_gate_reason") for row in before}),
        "after_2.01s_zero_obstacle_cycles": len(zero_after),
        "after_2.01s_cycles": len(after),
        "after_2.01s_first_zero": (None if not zero_after else {
            "t": zero_after[0]["simulation_time_s"],
            "nearest_clearance_m": (
                (zero_after[0]["speed_limit_sources"].get("range_fusion") or {})
                .get("nearest_in_corridor") or {}
            ).get("clearance_m"),
        }),
        "gate_reason_counts": reasons,
        "conclusion": (
            "ego stays at the start pose for the whole run (the only motion is the <=0.24 s spawn "
            "drop, max 2.256 m/s, zero translation); t<2 s is navigation_not_active and "
            "t>=2.01 s is the lidar rule returning 0. N1 proves 'does not start with a 3.62 m gap', "
            "not 'stops when approaching from motion'."
        ),
    }


def e2_slow_zone():
    """The slow zone scales with the planner cruise speed, not with the nav cap."""
    cruise = 25.0
    planner = BasicPlanner(
        cruise_speed_mps=cruise, minimum_speed_mps=1.0, slow_distance_m=10.0,
        stop_distance_m=5.0, stop_hysteresis_m=1.0, front_overhang_m=3.6775,
    )
    table = []
    for clearance in (12.0, 11.0, 10.0, 9.0, 8.0, 7.0, 6.8, 6.6, 6.4, 6.2, 6.0, 5.6, 5.2, 5.0):
        detection = Detection(
            bounding_box=(0.0, 0.0, 1.0, 1.0), class_name="vehicle", confidence=0.6,
            distance_m=clearance + 3.6775, lateral_bounds_m=(-1.0, 1.0),
            corridor_confirmed=True, geometry_source="lidar",
        )
        perception = PerceptionResult(timestamp=0.0, detections=(detection,),
                                      hazard_detections=(detection,))
        speed = float(planner._speed_from_obstacles(perception, None))
        table.append({"clearance_m": clearance, "obstacle_speed_mps": speed,
                      "below_nav_5": speed < 5.0, "below_nav_8": speed < 8.0})
    first_below_5 = next(item["clearance_m"] for item in table if item["obstacle_speed_mps"] < 5.0)
    first_below_8 = next(item["clearance_m"] for item in table if item["obstacle_speed_mps"] < 8.0)
    return {
        "cruise_speed_mps": cruise,
        "stop_distance_m": 5.0,
        "slow_distance_m": 10.0,
        "formula": "obstacle_speed = cruise * (clearance - 5.0) / 5.0 while 5 < clearance < 10",
        "clearance_where_below_5mps": first_below_5,
        "clearance_where_below_8mps": first_below_8,
        "table": table,
        "conclusion": (
            "with cruise 25 the slow zone only binds below 6.6 m for the 8 m/s nav cap and below "
            "6.0 m for 5 m/s; the Demo cruise is 25.0 (CRUISE_SPEED_MPS) and the scenario target "
            "speed is applied as a nav cap in NavigationPlannerBridge, so E2 holds."
        ),
    }


def e3_narrow_cluster_inside_bbox():
    """A narrow out-of-corridor cluster wholly inside a wide bbox scores 1.0."""
    cluster = (100.0, 104.0)
    bbox = (60.0, 200.0)
    ratio = _column_overlap_ratio(cluster, bbox)
    return {
        "cluster_columns": list(cluster),
        "bbox_columns": list(bbox),
        "overlap_ratio": ratio,
        "bbox_width_normalised_coverage": (cluster[1] - cluster[0]) / (bbox[1] - bbox[0]),
        "conclusion": (
            "_column_overlap_ratio divides by min(cluster width, bbox width): a 4 px pole inside a "
            "140 px bbox scores 1.0, so fuse_range_scan associates it and (when it is outside the "
            "corridor) drops the camera detection. The new coverage rule must normalise by bbox "
            "width and must prefer any in-corridor cluster."
        ),
    }


def _straight_scan(timestamp, forward_m):
    """One 180-beam scan with a single return straight ahead."""
    step = math.pi / 180.0
    angle_min = math.pi / 2.0 - 0.5 * step
    ranges = [float("inf")] * 180
    for beam in (89, 90, 91):
        ranges[beam] = forward_m
    return RangeScan(
        timestamp=timestamp, angle_min_rad=angle_min, angle_increment_rad=-step,
        ranges_m=tuple(ranges), max_range_m=80.0, mount_forward_m=3.91,
        mount_up_m=0.45,
    )


def e4_scan_age():
    """fuse_range_scan never compares the scan timestamp with the perception age."""
    planner = BasicPlanner(cruise_speed_mps=25.0, minimum_speed_mps=1.0,
                           slow_distance_m=10.0, front_overhang_m=3.6775,
                           max_perception_age_s=0.30)
    camera_info = {"width": 320, "horizontal_fov_rad": 1.0,
                   "camera_forward_offset_m": 1.72}
    detection = Detection(bounding_box=(150.0, 0.0, 170.0, 180.0), class_name="vehicle",
                          confidence=0.6, distance_m=10.5, lateral_bounds_m=(-0.4, 0.4))
    path = ((0.0, 0.0), (1.0, 0.0), (300.0, 0.0))
    results = {}
    for age_s in (0.0, 1.0, 100.0):
        perception = PerceptionResult(
            timestamp=1000.0, detections=(detection,), camera_info=camera_info,
            range_scan=_straight_scan(1000.0 - age_s, 12.0),
        )
        fused, diagnostics = fuse_range_scan(
            scan=perception.range_scan, detections=(detection,), camera_info=camera_info,
            path=path, extractor=RangeObstacleExtractor(front_overhang_m=3.6775,
                                                        margin_m=0.35, slow_distance_m=10.0),
        )
        results[f"age_{age_s:g}s"] = {
            "diagnostics_present": diagnostics is not None,
            "skipped_reason": None if diagnostics is None else diagnostics.get("skipped_reason"),
            "associated_detections": None if diagnostics is None else diagnostics["associated_detections"],
            "lidar_only_count": None if diagnostics is None else diagnostics["lidar_only_count"],
            "fusion_speed_mps": float(planner._speed_from_obstacles(perception, None)),
        }
    return {
        "max_perception_age_s": 0.30,
        "results": results,
        "conclusion": (
            "a 100 s old scan is still fused (no age check inside fuse_range_scan); the planner's "
            "perception-age rule only looks at perception.timestamp vs the vehicle clock. E4 holds."
        ),
    }


def e5_completion_row():
    """The completion handshake row is labelled denied and is the only negative margin."""
    sys.path.insert(0, str(ROOT / "examples" / "webots_demo" / "tools"))
    import analyze_lane_change_trace as analyzer

    trace = R3 / "phase4-issue21-deny" / "webots" / "ego_trace.jsonl"
    graph = json.loads((ROOT / "examples" / "webots_demo" / "waypoints"
                        / "group2_city_navigation_waypoints.json").read_text(encoding="utf-8"))
    parsed = analyzer._read_jsonl(trace)
    rows = parsed["rows"]
    summary = analyzer._summarize(rows, graph)
    round3 = json.loads((R3 / "phase4-issue21-deny" / "issue21_analysis"
                         / "summary.json").read_text(encoding="utf-8"))
    round3_assertion = next(
        (item for item in round3.get("scenario_assertions", [])
         if item.get("assertion") == "wait_before_boundary"), None)
    denied = []
    completion = []
    for row in rows:
        if row.get("final_gate_result") == "denied":
            denied.append(row)
        if row.get("final_gate_reason") == "change_completed_progress_feedback_pending":
            completion.append(row)
    negative = [row for row in denied
                if isinstance(row.get("body_signed_margin_to_boundary_m"), (int, float))
                and row["body_signed_margin_to_boundary_m"] < 0.0]
    return {
        "trace": str(trace.relative_to(ROOT)),
        "parse_issues": parsed["issues"][:5],
        "round3_summary_status": round3.get("status"),
        "round3_wait_before_boundary_assertion": round3_assertion,
        "denied_rows": len(denied),
        "denied_with_margin": sum(1 for row in denied
                                  if isinstance(row.get("body_signed_margin_to_boundary_m"),
                                                (int, float))),
        "denied_min_margin_m": min(
            (row["body_signed_margin_to_boundary_m"] for row in denied
             if isinstance(row.get("body_signed_margin_to_boundary_m"), (int, float))),
            default=None),
        "denied_negative_margin_rows": [{
            "t": row["simulation_time_s"],
            "final_gate_reason": row["final_gate_reason"],
            "body_signed_margin_to_boundary_m": row["body_signed_margin_to_boundary_m"],
            "completed_lane_change_identity": row.get("completed_lane_change_identity"),
            "completion_feedback": row.get("completion_feedback"),
            "edge_key": row.get("edge_key"),
            "route_epoch": row.get("route_epoch"),
            "planner_state": row.get("planner_state"),
        } for row in negative],
        "completion_handshake_rows": [{
            "t": row["simulation_time_s"],
            "final_gate_result": row["final_gate_result"],
            "completed_lane_change_identity": row.get("completed_lane_change_identity"),
            "completion_feedback": row.get("completion_feedback"),
            "body_signed_margin_to_boundary_m": row.get("body_signed_margin_to_boundary_m"),
        } for row in completion],
        "invariant_violation_count": summary["invariant_violation_count"],
        "conclusion": (
            "the only denied row with a negative body margin is the t=33.67 completion handshake "
            "row; wait_before_boundary requires every denied row to be non-negative, so it FAILs. "
            "E5 holds."
        ),
    }


def main() -> int:
    report = {
        "run_id": HERE.name,
        "head": None,
        "e1": e1_n1_static_start(),
        "e2": e2_slow_zone(),
        "e3": e3_narrow_cluster_inside_bbox(),
        "e4": e4_scan_age(),
        "e5": e5_completion_row(),
    }
    (HERE / "phase0_facts.json").write_text(
        json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps({
        "e1": {key: report["e1"][key] for key in
               ("cycle_count", "max_position_drift_m", "max_speed_mps_after_1s",
                "after_2.01s_zero_obstacle_cycles", "after_2.01s_cycles")},
        "e2": {key: report["e2"][key] for key in
               ("clearance_where_below_5mps", "clearance_where_below_8mps")},
        "e3": {key: report["e3"][key] for key in
               ("overlap_ratio", "bbox_width_normalised_coverage")},
        "e4": report["e4"]["results"],
        "e5": {key: report["e5"][key] for key in
               ("denied_rows", "denied_min_margin_m", "denied_negative_margin_rows",
                "completion_handshake_rows")},
    }, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
