"""Round-5 recheck of the round-4 limited cycles in normal_F_left (ROUND4_ANALYSIS 6.1).

Reads the round-4 and round-3 phase4-normal-F-left-run traces (not committed) and
re-derives every cycle in which the obstacle limit was below 25 m/s:

* the camera detection that became the nearest overlapping detection
  (forward distance, clearance, lateral interval, geometry source);
* the planned path length of that cycle and whether the detection lies beyond the
  path end (the planner treats such targets as overlapping, fail-closed);
* the kinematic envelope sqrt(2 * a * (clearance - stop_distance)) and its
  difference from the recorded obstacles_mps;
* the round-3 nearest overlapping detection at the same instant, and whether the
  round-3 fusion dropped a detection in that cycle;
* whether the limit was actually below the target speed of that cycle.

Writes JSON so that the correction text in ROUND4_ANALYSIS 7 can be checked.
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib

DECEL_MPS2 = 2.5
STOP_DISTANCE_M = 5.0
NAV_SPEED_CAP_MPS = 8.0
LATERAL_TOLERANCE_M = 1e-6
DISTANCE_TOLERANCE_M = 1e-6


def read_rows(path: pathlib.Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def index_by_time(rows: list[dict]) -> dict[float, dict]:
    return {round(float(row["simulation_time_s"]), 2): row for row in rows}


def speed_sources(row: dict) -> dict:
    return row.get("speed_limit_sources") or {}


def path_length_m(points) -> float | None:
    if not points:
        return None
    total = 0.0
    for first, second in zip(points, points[1:]):
        total += math.hypot(float(second[0]) - float(first[0]),
                            float(second[1]) - float(first[1]))
    return total


def envelope_mps(clearance_m: float | None) -> float | None:
    if clearance_m is None:
        return None
    return math.sqrt(2.0 * DECEL_MPS2 * max(0.0, clearance_m - STOP_DISTANCE_M))


def nearest(source: dict) -> dict | None:
    item = source.get("obstacle_nearest")
    return item if isinstance(item, dict) else None


def fusion(source: dict) -> dict:
    item = source.get("range_fusion")
    return item if isinstance(item, dict) else {}


def same_detection(first: dict | None, second: dict | None) -> bool:
    if first is None or second is None:
        return False
    if abs(float(first["forward_m"]) - float(second["forward_m"])) > DISTANCE_TOLERANCE_M:
        return False
    left_a, right_a = (float(value) for value in first["lateral_bounds_m"])
    left_b, right_b = (float(value) for value in second["lateral_bounds_m"])
    return (abs(left_a - left_b) <= LATERAL_TOLERANCE_M
            and abs(right_a - right_b) <= LATERAL_TOLERANCE_M)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--round4", required=True, help="round-4 ego_trace.jsonl")
    parser.add_argument("--round3", required=True, help="round-3 ego_trace.jsonl")
    parser.add_argument("--out", required=True, help="output JSON path")
    parser.add_argument("--limit-mps", type=float, default=25.0,
                        help="only cycles whose obstacles_mps is below this value")
    args = parser.parse_args(argv)

    round4_path = pathlib.Path(args.round4)
    round3_path = pathlib.Path(args.round3)
    round4_rows = read_rows(round4_path)
    round3_rows = read_rows(round3_path)
    round3_by_time = index_by_time(round3_rows)

    dropped_round4 = sum(int(fusion(speed_sources(row)).get("dropped_detections") or 0)
                         for row in round4_rows)
    dropped_round3 = sum(int(fusion(speed_sources(row)).get("dropped_detections") or 0)
                         for row in round3_rows)
    cycles = []
    for row in round4_rows:
        source = speed_sources(row)
        limit = source.get("obstacles_mps")
        if limit is None or float(limit) >= args.limit_mps:
            continue
        time_s = float(row["simulation_time_s"])
        detection = nearest(source)
        clearance = None if detection is None else float(detection["clearance_m"])
        forward = None if detection is None else float(detection["forward_m"])
        length = path_length_m(row.get("planned_local_path_m"))
        envelope = envelope_mps(clearance)
        target_speed = row.get("target_speed_mps")
        round3_row = round3_by_time.get(round(time_s, 2))
        round3_source = speed_sources(round3_row) if round3_row else {}
        round3_detection = nearest(round3_source)
        round3_fusion = fusion(round3_source)
        cycles.append({
            "simulation_time_s": time_s,
            "obstacles_mps": float(limit),
            "target_speed_mps": None if target_speed is None else float(target_speed),
            "ego_speed_mps": None if row.get("ego_speed_mps") is None
            else float(row["ego_speed_mps"]),
            "obstacle_nearest": None if detection is None else {
                "class_name": detection.get("class_name"),
                "forward_m": forward,
                "clearance_m": clearance,
                "lateral_bounds_m": [float(value)
                                     for value in detection["lateral_bounds_m"]],
                "geometry_source": detection.get("geometry_source"),
            },
            "planned_path_length_m": length,
            "forward_beyond_path_end_m": (None if forward is None or length is None
                                          else forward - length),
            "beyond_path_end": (None if forward is None or length is None
                                else forward > length),
            "envelope_mps": envelope,
            "envelope_minus_limit_mps": (None if envelope is None
                                         else envelope - float(limit)),
            "envelope_matches_limit": (None if envelope is None
                                       else abs(envelope - float(limit)) < 1e-6),
            "round3": {
                "present": round3_row is not None,
                "obstacles_mps": (None if round3_source.get("obstacles_mps") is None
                                  else float(round3_source["obstacles_mps"])),
                "obstacle_nearest": None if round3_detection is None else {
                    "forward_m": float(round3_detection["forward_m"]),
                    "clearance_m": float(round3_detection["clearance_m"]),
                    "lateral_bounds_m": [float(value) for value in
                                         round3_detection["lateral_bounds_m"]],
                },
                "dropped_detections": int(round3_fusion.get("dropped_detections") or 0),
                "same_nearest_detection": same_detection(detection, round3_detection),
            },
            "limit_below_target_speed": (None if target_speed is None
                                         else float(limit) < float(target_speed)),
        })

    forwards = [item["obstacle_nearest"]["forward_m"] for item in cycles
                if item["obstacle_nearest"]]
    clearances = [item["obstacle_nearest"]["clearance_m"] for item in cycles
                  if item["obstacle_nearest"]]
    lengths = [item["planned_path_length_m"] for item in cycles
               if item["planned_path_length_m"] is not None]
    deltas = [abs(item["envelope_minus_limit_mps"]) for item in cycles
              if item["envelope_minus_limit_mps"] is not None]
    same = [item for item in cycles if item["round3"]["same_nearest_detection"]]
    missing = [item for item in cycles if item["round3"]["obstacle_nearest"] is None]
    below = [item for item in cycles if item["limit_below_target_speed"]]
    sources = sorted({item["obstacle_nearest"]["geometry_source"] for item in cycles
                      if item["obstacle_nearest"]})
    round3_limits: dict[str, int] = {}
    for item in cycles:
        key = ("none" if item["round3"]["obstacles_mps"] is None
               else f"{item['round3']['obstacles_mps']:.1f}")
        round3_limits[key] = round3_limits.get(key, 0) + 1
    slow_distance_at_cap = STOP_DISTANCE_M + NAV_SPEED_CAP_MPS ** 2 / (2 * DECEL_MPS2)

    summary = {
        "round4_rows": len(round4_rows),
        "round3_rows": len(round3_rows),
        "limited_cycles": len(cycles),
        "first_time_s": cycles[0]["simulation_time_s"] if cycles else None,
        "last_time_s": cycles[-1]["simulation_time_s"] if cycles else None,
        "geometry_sources": sources,
        "forward_m": {"min": min(forwards) if forwards else None,
                      "max": max(forwards) if forwards else None},
        "clearance_m": {"min": min(clearances) if clearances else None,
                        "max": max(clearances) if clearances else None},
        "planned_path_length_m": {"min": min(lengths) if lengths else None,
                                  "max": max(lengths) if lengths else None},
        "all_beyond_path_end": all(item["beyond_path_end"] for item in cycles),
        "max_envelope_delta_mps": max(deltas) if deltas else None,
        "envelope_matches_all_cycles": all(item["envelope_matches_limit"]
                                           for item in cycles),
        "round3_obstacles_mps_histogram": dict(sorted(round3_limits.items())),
        "round3_same_nearest_cycles": len(same),
        "round3_nearest_missing_cycles": len(missing),
        "cycles_below_target_speed": len(below),
        "dropped_detections_round4_total": dropped_round4,
        "dropped_detections_round3_total": dropped_round3,
        "slow_distance_at_nav_cap_m": slow_distance_at_cap,
        "envelope_limit_range_mps": {
            "min": min(item["obstacles_mps"] for item in cycles) if cycles else None,
            "max": max(item["obstacles_mps"] for item in cycles) if cycles else None,
        },
    }

    report = {
        "inputs": {"round4_trace": round4_path.as_posix(),
                   "round3_trace": round3_path.as_posix()},
        "parameters": {"envelope_decel_mps2": DECEL_MPS2,
                       "envelope_stop_distance_m": STOP_DISTANCE_M,
                       "navigation_speed_cap_mps": NAV_SPEED_CAP_MPS,
                       "limit_threshold_mps": args.limit_mps},
        "summary": summary,
        "cycles": cycles,
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
