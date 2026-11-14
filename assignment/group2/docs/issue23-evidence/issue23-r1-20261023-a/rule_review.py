#!/usr/bin/env python3
"""Rule review for issue #23: direction, side, B intervals and graph edges.

Unlike mesh_policy_oracle.py this script is allowed to use the production
modules, because it is auditing their behaviour rather than replacing them.
Every conclusion in RULE_REVIEW.md cites the artefact this script writes.

Levels used in the review:
  STATIC  - read straight off the checked-in JSON/world text
  UNIT    - the checked-in pytest suite exercises the production function
  ORACLE  - independently recomputed here, without trusting the module

Writes rule_review.json next to this file.
"""
from __future__ import annotations

import json
import math
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WEBOTS = ROOT / "examples" / "webots_demo"
CONTROLLER = WEBOTS / "controllers" / "group2_demo"
TOOLS = WEBOTS / "tools"
sys.path[:0] = [str(CONTROLLER), str(TOOLS)]

from lane_change_map import (  # noqa: E402
    JUNCTION_EXCLUSION_M,
    LANE_CHANGE_SOURCE_RESERVE_M,
    LANE_CHANGE_TRAJECTORY_M,
    LANE_WIDTH_M,
    ROAD_JUNCTION_REACH_M,
    boundary_record,
    directed_permission_ranges,
    sha256_file,
    validate_policy,
    validated_graph_map,
)
from navigation_route_planner import graph_with_safe_lane_changes  # noqa: E402

WORLD = WEBOTS / "worlds" / "group2_city_demo.wbt"
POLICY_FILE = WORLD.with_suffix(".lane_change_policy.json")
GRAPH_FILE = WEBOTS / "waypoints" / "group2_city_demo_waypoints.json"
NAV_FILE = WEBOTS / "waypoints" / "group2_city_navigation_waypoints.json"
OUT_PATH = HERE / "rule_review.json"

POLICY = json.loads(POLICY_FILE.read_text(encoding="utf-8"))
GRAPH = json.loads(GRAPH_FILE.read_text(encoding="utf-8"))
NAV = json.loads(NAV_FILE.read_text(encoding="utf-8"))


def lane_waypoints(graph: dict, lane_id: str) -> list[dict]:
    lane = graph["lanes"][lane_id]
    return [graph["waypoints"][wid] for wid in lane["waypoint_ids"]]


def lane_forward(graph: dict, lane_id: str) -> tuple[float, float]:
    """Circular mean of the lane's waypoint headings."""
    points = lane_waypoints(graph, lane_id)
    sx = sum(math.cos(p["heading_rad"]) for p in points)
    sy = sum(math.sin(p["heading_rad"]) for p in points)
    angle = math.atan2(sy, sx)
    return math.cos(angle), math.sin(angle)


def matched_pair(graph: dict, from_lane: str, to_lane: str) -> tuple[dict, dict]:
    """Waypoints of the two lanes at the same road station."""
    source_points = lane_waypoints(graph, from_lane)
    target_points = lane_waypoints(graph, to_lane)
    middle = source_points[len(source_points) // 2]
    best = min(target_points, key=lambda p: abs(p["road_s_m"] - middle["road_s_m"]))
    exact = min(source_points, key=lambda p: abs(p["road_s_m"] - best["road_s_m"]))
    return exact, best


def side_review() -> dict:
    """Independent left/right decision from geometry, never from lane index."""
    rows = []
    failures = []
    for crossing in POLICY["crossings"]:
        source, target = crossing["from_lane_id"], crossing["to_lane_id"]
        forward = lane_forward(GRAPH, source)
        a, b = matched_pair(GRAPH, source, target)
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        cross = forward[0] * dy - forward[1] * dx
        along = forward[0] * dx + forward[1] * dy
        lateral = math.hypot(dx, dy)
        derived = "left" if cross > 0 else "right"
        row = {
            "id": crossing["id"],
            "direction": crossing["direction"],
            "declared_side": crossing["from_side"],
            "derived_side": derived,
            "cross_z": round(cross, 6),
            "lateral_offset_m": round(lateral, 6),
            "along_track_m": round(along, 6),
            "heading_rad": round(math.atan2(forward[1], forward[0]), 6),
            "matched_station_m": round(a["road_s_m"], 4),
        }
        ok = (derived == crossing["from_side"]
              and abs(lateral - LANE_WIDTH_M) <= 0.01
              and abs(along) <= 0.5)
        row["ok"] = ok
        if not ok:
            failures.append(row)
        rows.append(row)
    by_direction = Counter(row["direction"] for row in rows)
    by_side = Counter(row["declared_side"] for row in rows)
    return {
        "check": "cross_product_side_matches_declared_side",
        "level": "ORACLE",
        "rows_checked": len(rows),
        "by_direction": dict(by_direction),
        "by_side": dict(by_side),
        "max_abs_along_track_m": round(max(abs(r["along_track_m"]) for r in rows), 6),
        "lateral_offset_range_m": [
            round(min(r["lateral_offset_m"] for r in rows), 6),
            round(max(r["lateral_offset_m"] for r in rows), 6),
        ],
        "failures": failures,
        "verdict": "PASS" if not failures else "FAIL",
        "samples": [rows[0], rows[38], rows[76], rows[114]],
    }


def b_interval_review() -> dict:
    """Every B-direction trajectory must fit inside the swept interval."""
    rows = []
    failures = []
    for crossing in POLICY["crossings"]:
        if crossing["direction"] != "B":
            continue
        ranges = directed_permission_ranges(crossing, "B")
        start_range, sweep = ranges
        length = next(road["length_m"] for road in POLICY["roads"]
                      if road["road_id"] == crossing["road_id"])
        start = start_range[1]
        end = start - LANE_CHANGE_TRAJECTORY_M
        row = {
            "id": crossing["id"],
            "stored_interval_m": crossing["longitudinal_range_m"],
            "start_range_m": [round(start_range[0], 4), round(start_range[1], 4)],
            "sweep_m": [round(sweep[0], 4), round(sweep[1], 4)],
            "trajectory_m": [round(start, 4), round(end, 4)],
            "start_to_near_junction_m": round(start, 4),
            "end_to_near_junction_m": round(end, 4),
            "start_to_far_junction_m": round(length - start, 4),
            "end_to_far_junction_m": round(length - end, 4),
        }
        # Worst case inside the start window, not just its best case.
        worst_start = start_range[0]
        worst_end = worst_start - LANE_CHANGE_TRAJECTORY_M
        row["worst_case_trajectory_m"] = [round(worst_start, 4),
                                          round(worst_end, 4)]
        row["worst_end_minus_source_reserve_m"] = round(
            worst_end - (sweep[0] + LANE_CHANGE_SOURCE_RESERVE_M), 6)
        ok = (sweep[0] - 1e-6 <= end <= start <= sweep[1] + 1e-6
              and end >= sweep[0] + LANE_CHANGE_SOURCE_RESERVE_M - 1e-6
              and end >= JUNCTION_EXCLUSION_M
              and start <= length - JUNCTION_EXCLUSION_M
              and worst_end >= JUNCTION_EXCLUSION_M - 1e-6
              and row["worst_end_minus_source_reserve_m"] >= -1e-6)
        row["ok"] = ok
        if not ok:
            failures.append(row)
        rows.append(row)
    return {
        "check": "b_trajectory_inside_sweep_with_source_reserve",
        "level": "ORACLE",
        "rows_checked": len(rows),
        "min_start_to_near_junction_m": round(
            min(r["start_to_near_junction_m"] for r in rows), 4),
        "min_end_to_near_junction_m": round(
            min(r["end_to_near_junction_m"] for r in rows), 4),
        "min_start_to_far_junction_m": round(
            min(r["start_to_far_junction_m"] for r in rows), 4),
        "min_end_to_far_junction_m": round(
            min(r["end_to_far_junction_m"] for r in rows), 4),
        "min_worst_case_end_to_near_junction_m": round(
            min(r["worst_case_trajectory_m"][1] for r in rows), 4),
        "min_worst_case_end_minus_source_reserve_m": round(
            min(r["worst_end_minus_source_reserve_m"] for r in rows), 6),
        "failures": failures,
        "verdict": "PASS" if not failures else "FAIL",
        "samples": [rows[0], rows[len(rows) // 2], rows[-1]],
    }


def truncation_review() -> dict:
    """ROAD_JUNCTION_REACH_M must equal the real Road.wayPoints trim."""
    rows = []
    for record in POLICY["roads"]:
        road = GRAPH["roads"][record["road_id"]]
        centerline = road["centerline"]
        span = math.hypot(centerline[-1][0] - centerline[0][0],
                          centerline[-1][1] - centerline[0][1])
        expected = 150.0
        if road["start_junction"]:
            expected -= ROAD_JUNCTION_REACH_M
        if road["end_junction"]:
            expected -= ROAD_JUNCTION_REACH_M
        rows.append({
            "road_id": record["road_id"],
            "graph_length_m": round(road["length_m"], 6),
            "policy_length_m": round(record["length_m"], 6),
            "centerline_length_m": round(span, 6),
            "expected_from_grid_step_and_reach_m": round(expected, 6),
            "start_junction": road["start_junction"],
            "end_junction": road["end_junction"],
            "length_delta_m": round(record["length_m"] - road["length_m"], 6),
            "reach_residual_m": round(span - expected, 6),
        })
    return {
        "check": "junction_reach_truncation_matches_waypoints",
        "level": "STATIC",
        "road_junction_reach_m": ROAD_JUNCTION_REACH_M,
        "roads_checked": len(rows),
        "max_policy_graph_length_delta_m": round(
            max(abs(r["length_delta_m"]) for r in rows), 6),
        "max_centerline_vs_expected_residual_m": round(
            max(abs(r["reach_residual_m"]) for r in rows), 6),
        "validate_policy_tolerance_m": 0.15,
        "verdict": ("PASS" if all(abs(r["length_delta_m"]) <= 0.15
                                  and abs(r["reach_residual_m"]) <= 1e-6
                                  for r in rows) else "FAIL"),
        "rows": rows,
    }


def edge_review() -> dict:
    """Every retained change_* edge maps to exactly one policy crossing."""
    total = [edge for edge in GRAPH["edges"] if edge["type"].startswith("change_")]
    safe, removed = graph_with_safe_lane_changes(GRAPH, allow_changes=True)
    kept = [edge for edge in safe["edges"] if edge["type"].startswith("change_")]
    denied, denied_removed = graph_with_safe_lane_changes(GRAPH, allow_changes=False)

    reasons = Counter()
    for edge in total:
        source = GRAPH["waypoints"].get(edge.get("from"), {})
        target = GRAPH["waypoints"].get(edge.get("to"), {})
        from_lane, to_lane = edge.get("from_lane_id"), edge.get("to_lane_id")
        side = edge.get("crossing_side")
        rule = boundary_record(GRAPH, from_lane, to_lane, side)
        try:
            source_s = float(source.get("road_s_m"))
        except (TypeError, ValueError):
            source_s = math.nan
        if rule is None:
            reasons["no_exact_directed_policy_crossing"] += 1
            continue
        expected_type = "change_left" if side == "left" else "change_right"
        if edge["type"] != expected_type:
            reasons["edge_type_side_mismatch"] += 1
            continue
        if source.get("lane_id") != from_lane or target.get("lane_id") != to_lane:
            reasons["waypoint_lane_id_mismatch"] += 1
            continue
        if (source.get("road_id") != target.get("road_id")
                or source.get("direction") != target.get("direction")):
            reasons["road_or_direction_mismatch"] += 1
            continue
        ranges = directed_permission_ranges(rule, source.get("direction"))
        if ranges is None or not math.isfinite(source_s):
            reasons["permission_range_undefined"] += 1
            continue
        start_range = ranges[0]
        if not (start_range[0] <= source_s <= start_range[1]):
            if source_s < start_range[0]:
                reasons["start_before_start_range"] += 1
            else:
                reasons["start_after_start_range"] += 1
            continue
        if source_s < 20.0:
            reasons["start_below_no_go_distance"] += 1
            continue
        reasons["kept"] += 1

    mapping_failures = []
    crossings_used = Counter()
    for edge in kept:
        source = GRAPH["waypoints"][edge["from"]]
        rule = boundary_record(GRAPH, edge["from_lane_id"], edge["to_lane_id"],
                              edge["crossing_side"])
        matches = [record for record in GRAPH["lane_boundaries"]
                   if record.get("from_lane_id") == edge["from_lane_id"]
                   and record.get("to_lane_id") == edge["to_lane_id"]
                   and record.get("from_side") == edge["crossing_side"]]
        if rule is None or len(matches) != 1:
            mapping_failures.append({"edge": edge, "reason": "not_exactly_one_crossing"})
            continue
        crossings_used[rule["id"]] += 1
        problems = []
        if rule["direction"] != source["direction"]:
            problems.append("direction_mismatch")
        if rule["road_id"] != source["road_id"]:
            problems.append("road_mismatch")
        ranges = directed_permission_ranges(rule, source["direction"])
        if ranges is None or not (ranges[0][0] <= source["road_s_m"] <= ranges[0][1]):
            problems.append("start_outside_start_range")
        if problems:
            mapping_failures.append({"edge": edge, "problems": problems})
    unused = sorted({record["id"] for record in POLICY["crossings"]}
                    - set(crossings_used))

    return {
        "check": "graph_change_edges_map_to_unique_policy_crossing",
        "level": "UNIT",
        "change_edges_total": len(total),
        "change_edges_kept": len(kept),
        "change_edges_removed": removed,
        "removal_reasons": dict(reasons),
        "reason_counts_sum_to_total": sum(reasons.values()) == len(total),
        "denied_mode_removed": denied_removed,
        "denied_mode_kept": len([e for e in denied["edges"]
                                 if e["type"].startswith("change_")]),
        "distinct_crossings_used_by_kept_edges": len(crossings_used),
        "policy_crossings": len(POLICY["crossings"]),
        "crossings_without_any_kept_edge": unused,
        "mapping_failures": mapping_failures,
        "verdict": ("PASS" if not mapping_failures
                    and sum(reasons.values()) == len(total) else "FAIL"),
    }


def graph_metadata_review() -> dict:
    """Both graphs must carry the same validated lane_change_map block."""
    checks = {}
    for name, graph in (("demo", GRAPH), ("navigation", NAV)):
        checks[name] = {
            "world_sha256": graph.get("source_world_sha256"),
            "policy_sha256": graph["lane_change_map"].get("policy_sha256"),
            "boundary_count": graph["lane_change_map"].get("boundary_count"),
            "boundary_records": len(graph.get("lane_boundaries", [])),
            "validated": validated_graph_map(graph, WORLD, POLICY_FILE) == (True, None),
        }
    return {
        "check": "graph_lane_change_metadata_matches_policy",
        "level": "STATIC",
        "graphs": checks,
        "policy_validates": validate_policy(POLICY, graph=GRAPH, world_path=WORLD)
        == (True, None),
        "verdict": "PASS" if all(item["validated"] for item in checks.values()) else "FAIL",
    }


def main() -> int:
    payload = {
        "review": "rule_review.py",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "inputs": {
            "world_sha256": sha256_file(WORLD),
            "policy_sha256": sha256_file(POLICY_FILE),
            "demo_graph_sha256": sha256_file(GRAPH_FILE),
            "navigation_graph_sha256": sha256_file(NAV_FILE),
        },
        "constants": {
            "lane_width_m": LANE_WIDTH_M,
            "junction_exclusion_m": JUNCTION_EXCLUSION_M,
            "trajectory_m": LANE_CHANGE_TRAJECTORY_M,
            "source_reserve_m": LANE_CHANGE_SOURCE_RESERVE_M,
            "road_junction_reach_m": ROAD_JUNCTION_REACH_M,
        },
        "side": side_review(),
        "b_interval": b_interval_review(),
        "truncation": truncation_review(),
        "edges": edge_review(),
        "graph_metadata": graph_metadata_review(),
    }
    verdicts = {key: payload[key]["verdict"] for key in
                ("side", "b_interval", "truncation", "edges", "graph_metadata")}
    payload["summary"] = {
        "verdicts": verdicts,
        "verdict": "PASS" if all(v == "PASS" for v in verdicts.values()) else "FAIL",
    }
    OUT_PATH.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    for key, verdict in verdicts.items():
        print(f"{verdict:4s} {key}")
    print(json.dumps(payload["summary"], indent=1))
    print(f"report {OUT_PATH.name}")
    return 0 if payload["summary"]["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
