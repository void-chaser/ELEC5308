#!/usr/bin/env python3
"""Analyze one exit-selection run from its raw per-cycle frames.

The analyzer never trusts the logged connector id alone.  It checks that the
planned connector list contains the expected connector, that each planned
connector has a continuous traverse window covering at least 90% of its
declared station span, that the declared exit lane was reacquired by vision
within the bounded handover, and that the final runtime state is the expected
one.  Missing rows are UNVERIFIED, never a pass.
"""
from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

REACQUIRE_MAX_DISTANCE_M = 12.0
REACQUIRE_MAX_TIME_S = 5.0
MIN_HANDOVER_FRAMES = 5
FORBIDDEN_SOURCES = {"navigation_waypoints", "navigation_position", "fallback_line"}


def load_rows(path: Path) -> list[dict]:
    if not path.is_file():
        raise FileNotFoundError(path)
    rows = []
    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def vision(row):
    return row.get("vision_navigation") or {}


def integration(row):
    return row.get("integration") or {}


def _planned(rows):
    for row in rows:
        occurrences = vision(row).get("connector_occurrences")
        if occurrences:
            return occurrences
    return []


def _traverse(rows, connector_id):
    return [row for row in rows
            if row.get("connector_id") == connector_id
            and row.get("driving_phase") == "JUNCTION_TRAVERSE"]


def check_provenance(run_dir: Path, rows) -> dict:
    record_path = run_dir / "run_record.json"
    result_path = run_dir / "run_result.json"
    if not record_path.is_file() or not result_path.is_file():
        return {"status": "UNVERIFIED", "reason": "run record/result missing"}
    record = json.loads(record_path.read_text(encoding="utf-8"))
    result = json.loads(result_path.read_text(encoding="utf-8"))
    checks = {
        "source_clean": record.get("source_clean") is True,
        "source_unchanged": result.get("source_unchanged") is True,
        "records_present": bool(rows),
        "graph_file_hashed": any(
            item.get("path", "").endswith("group2_city_navigation_waypoints.json")
            for item in record.get("files", ())),
        "config_hashed": any(
            item.get("path", "").endswith("junction_exit_selection_v2.json")
            for item in record.get("files", ())),
    }
    return {**checks, "status": "PASS" if all(checks.values()) else "FAIL",
            "candidate_commit": record.get("candidate_commit"),
            "monitor_reason": result.get("monitor_reason"),
            "wall_duration_s": result.get("wall_duration_s"),
            "t_last": result.get("t_last")}


def check_channels(rows) -> dict:
    channels = integration(rows[-1]).get("channels") or {} if rows else {}
    active = integration(rows[-1]) if rows else {}
    checks = {
        "objects": bool(channels.get("objects")),
        "lidar": bool(channels.get("lidar")),
        "lights": bool(channels.get("traffic_lights")),
        "obstacle_decisions": bool(channels.get("obstacle_decisions")),
        "lidar_enabled": bool(active.get("lidar_enabled")),
    }
    return {**checks, "status": "PASS" if all(checks.values()) else "FAIL"}


def check_connectivity(rows, required_connectors) -> dict:
    planned = _planned(rows)
    planned_ids = [item["connector_id"] for item in planned]
    required_ok = all(identity in planned_ids for identity in required_connectors)
    windows = []
    for item in planned:
        identity = item["connector_id"]
        frames = _traverse(rows, identity)
        if frames:
            stations = [float(row.get("route_station_m") or 0.0) for row in frames]
            entry = float(item["entry_station_m"])
            exit_station = float(item["exit_station_m"])
            span = max(exit_station - entry, 1e-6)
            coverage = min(1.0, (max(stations) - min(stations)) / span)
            entered = min(stations) <= entry + 4.0
            left = max(stations) >= exit_station - 4.0
        else:
            coverage = 0.0
            entered = left = False
        windows.append({
            "connector_id": identity,
            "junction_id": item["junction_id"],
            "action": item["action"],
            "entry_station_m": item["entry_station_m"],
            "exit_station_m": item["exit_station_m"],
            "traverse_frames": len(frames),
            "station_coverage": round(coverage, 4),
            "entered": entered,
            "left": left,
            "passed": bool(frames) and coverage >= 0.90 and entered and left,
        })
    return {
        "planned": planned_ids,
        "required": list(required_connectors),
        "required_present": required_ok,
        "windows": windows,
        "status": ("PASS" if required_ok and windows
                   and all(window["passed"] for window in windows) else "FAIL"),
    }


def check_exit_handover(rows) -> dict:
    planned = _planned(rows)
    rows = sorted(rows, key=lambda row: float(row.get("t") or 0.0))
    results = []
    for item in planned:
        identity = item["connector_id"]
        exit_station = float(item["exit_station_m"])
        traverse = _traverse(rows, identity)
        exit_lane = (item.get("exit_lane_id")
                     or next((row.get("exit_lane_id") for row in traverse
                              if row.get("exit_lane_id")), None))
        last_t = float(traverse[-1].get("t") or 0.0) if traverse else None
        after = [row for row in rows
                 if last_t is not None and float(row.get("t") or 0.0) > last_t
                 and float(row.get("route_station_m") or 0.0) > exit_station]
        reacquire = [row for row in after
                     if row.get("driving_phase") == "LANE_REACQUIRE"]
        lane_match = [row for row in reacquire
                      if (row.get("exit_lane_id") or vision(row).get("exit_lane_id")) == exit_lane]
        stable = [row for row in after
                  if row.get("driving_phase") == "ROAD_LANE_KEEP"
                  and row.get("path_source") == "ego_corridor"]
        first_stable = stable[0] if stable else None
        distance_past = (None if first_stable is None else
                         float(first_stable.get("route_station_m") or 0.0) - exit_station)
        time_past = (None if first_stable is None or not reacquire else
                     float(first_stable.get("t") or 0.0) - float(reacquire[0].get("t") or 0.0))
        passed = (bool(reacquire) and bool(lane_match) and len(stable) >= MIN_HANDOVER_FRAMES
                  and distance_past is not None
                  and distance_past <= REACQUIRE_MAX_DISTANCE_M
                  and time_past is not None and time_past <= REACQUIRE_MAX_TIME_S)
        results.append({
            "connector_id": identity,
            "exit_lane_id": exit_lane,
            "reacquire_frames": len(reacquire),
            "exit_lane_match_frames": len(lane_match),
            "vision_stable_frames": len(stable),
            "first_vision_distance_past_m": (None if distance_past is None
                                             else round(distance_past, 3)),
            "first_vision_time_past_s": (None if time_past is None
                                         else round(time_past, 3)),
            "passed": passed,
        })
    return {"connectors": results,
            "status": "PASS" if results and all(item["passed"] for item in results)
            else "FAIL"}


def check_final(rows, expected_state) -> dict:
    if not rows:
        return {"status": "UNVERIFIED", "reason": "no rows"}
    last = rows[-1]
    state = vision(last).get("state")
    failure = vision(last).get("failure")
    stop_latched = vision(last).get("stop_latched")
    policy_stop = vision(last).get("policy_stop_reason")
    checks = {
        "expected_state": state == expected_state,
        "no_failure": not failure,
        "no_unexpected_stop": (not stop_latched) or expected_state in (
            "STOPPED", "PARKED", "ARRIVED"),
    }
    return {**checks, "state": state, "failure": failure,
            "effective_stop_reason": policy_stop,
            "status": "PASS" if all(checks.values()) else "FAIL"}


def check_sources(rows) -> dict:
    sources = sorted({str(row.get("path_source")) for row in rows
                      if row.get("path_source") not in (None, "")})
    forbidden = sorted(set(sources) & FORBIDDEN_SOURCES)
    return {"sources": sources, "forbidden": forbidden,
            "status": "PASS" if not forbidden else "FAIL"}


def check_merge_holds(rows) -> dict:
    holds = []
    conflicts = []
    unknown = []
    for row in rows:
        state = vision(row)
        decision = state.get("decision_stop_reason")
        merge = state.get("merge_state") or {}
        if decision in ("merge_yield", "merge_observation_unavailable"):
            holds.append(row)
        if merge.get("state") == "conflict":
            conflicts.append(row)
        elif merge.get("state") == "unknown":
            unknown.append(row)
    return {"merge_yield_frames": len(holds),
            "merge_conflict_observation_frames": len(conflicts),
            "merge_unknown_observation_frames": len(unknown),
            "merge_conflict_wait_s": (vision(rows[-1]).get("merge_conflict_wait_s")
                                      if rows else None),
            "merge_unknown_wait_s": (vision(rows[-1]).get("merge_unknown_wait_s")
                                     if rows else None),
            "status": "PASS",
            "note": ("a merge connector is only committed on a covered, fresh "
                     "observation; held frames are reported, not failed")}


def check_motion(rows) -> dict:
    if not rows:
        return {"status": "UNVERIFIED"}
    speeds = [float(row.get("speed_mps") or 0.0) for row in rows]
    times = sorted(float(row.get("t") or 0.0) for row in rows)
    deltas = [b - a for a, b in itertools.pairwise(times) if b - a > 1e-9]
    dt = (sorted(deltas)[len(deltas) // 2] if deltas else 0.01)
    moving = sum(1 for speed in speeds if speed > 0.5)
    stopped = sum(1 for speed in speeds if speed <= 0.1)
    emergency = sum(1 for row in rows if row.get("emergency_stop"))
    brakes = sum(1 for row in rows if float(row.get("brake") or 0.0) > 0.0)
    last = vision(rows[-1])
    goals = [float(item["goal_station_m"]) for item in
             (vision(row) for row in rows)
             if item.get("goal_station_m") is not None]
    return {
        "samples": len(rows),
        "sample_period_s": round(dt, 4),
        "moving_samples": moving,
        "stopped_samples": stopped,
        "moving_time_s": round(moving * dt, 3),
        "stopped_time_s": round(stopped * dt, 3),
        "legal_wait_total_s": last.get("legal_wait_total_s"),
        "max_speed_mps": round(max(speeds), 3),
        "emergency_samples": emergency,
        "braking_samples": brakes,
        "route_length_m": (None if not goals else round(max(goals), 3)),
        "t_first": rows[0].get("t"),
        "t_last": rows[-1].get("t"),
        "status": "PASS" if max(speeds) > 0.0 else "FAIL",
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--expected-state", default="PARKED")
    parser.add_argument("--require-connector", action="append", default=[])
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    args = parser.parse_args(argv)
    rows = load_rows(args.run_dir / "frames.jsonl")
    result = {
        "schema": "junction_exit_run_analysis/v1",
        "run_dir": str(args.run_dir),
        "checks": {
            "provenance": check_provenance(args.run_dir, rows),
            "channels": check_channels(rows),
            "sources": check_sources(rows),
            "connectivity": check_connectivity(rows, args.require_connector),
            "exit_handover": check_exit_handover(rows),
            "merge": check_merge_holds(rows),
            "motion": check_motion(rows),
            "final": check_final(rows, args.expected_state),
        },
    }
    statuses = [value["status"] for value in result["checks"].values()]
    result["overall"] = ("PASS" if statuses and all(item == "PASS" for item in statuses)
                         else "FAIL")
    out = args.out or (args.run_dir / "exit_analysis.json")
    out.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    out_md = args.out_md or out.with_suffix(".md")
    lines = [f"# Exit-selection run analysis: {args.run_dir.name}", "",
             f"Overall: **{result['overall']}**", "", "| check | status |", "| --- | --- |"]
    for name, value in result["checks"].items():
        lines.append(f"| {name} | {value.get('status')} |")
    lines.extend(["", "## Connector windows", "", "| connector | junction | frames | coverage | entered | left |",
                  "| --- | --- | --- | --- | --- | --- |"])
    for window in result["checks"]["connectivity"]["windows"]:
        lines.append(f"| {window['connector_id']} | {window['junction_id']} | "
                     f"{window['traverse_frames']} | {window['station_coverage']} | "
                     f"{window['entered']} | {window['left']} |")
    lines.extend(["", "## Exit handover", "", "| connector | exit lane | reacquire | stable | dist past m | time past s | passed |",
                  "| --- | --- | --- | --- | --- | --- | --- |"])
    for item in result["checks"]["exit_handover"]["connectors"]:
        lines.append(f"| {item['connector_id']} | {item['exit_lane_id']} | "
                     f"{item['reacquire_frames']} | {item['vision_stable_frames']} | "
                     f"{item['first_vision_distance_past_m']} | {item['first_vision_time_past_s']} | "
                     f"{item['passed']} |")
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"overall": result["overall"], "out": str(out)}, indent=2))
    return 0 if result["overall"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
