"""Extract the B4 F1 red/green evidence from one formal-world frame trace.

The trace is the controller's own per-cycle record.  This tool only selects and
formats facts: the first fresh mapped red on each physical head, the bounded
stop at the line, the green release, the connector and exit-lane handover, and
the terminal state.  It never re-runs a decision and never infers a colour.

Usage:
    python build_b4_evidence.py <run-dir> [--out b4_evidence.json]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def frames(path: Path):
    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    yield json.loads(line)
                except ValueError:
                    continue


def _round(value, digits=3):
    if value is None:
        return None
    try:
        return round(float(value), digits)
    except (TypeError, ValueError):
        return None


def extract(run_dir: Path) -> dict:
    rows = list(frames(run_dir / "frames.jsonl"))
    if not rows:
        raise SystemExit("no frames")
    record = json.loads((run_dir / "run_record.json").read_text(encoding="utf-8"))
    reds = []
    heads = set()
    for row in rows:
        integration = row.get("integration") or {}
        for condition in integration.get("traffic_conditions") or ():
            if condition.get("state") != "red" or not condition.get("signal_map_verified"):
                continue
            heads.add(condition.get("signal_head_id"))
            reds.append({
                "t": _round(row.get("t")),
                "head_id": condition.get("signal_head_id"),
                "signal_id": condition.get("signal_track_id"),
                "confidence": _round(condition.get("confidence"), 4),
                "distance_m": _round(condition.get("distance_m")),
                "x": _round(row.get("x")),
                "speed_mps": _round(row.get("speed_mps")),
            })
    # A stop is a run of cycles at <= 0.05 m/s after the vehicle has moved from the
    # declared start pose.  The pre-GO hold is excluded by the start pose itself.
    start_x = None
    for row in rows:
        if (row.get("vision_navigation") or {}).get("requests"):
            break
        start_x = row.get("x")
    stops = []
    open_stop = None
    for row in rows:
        speed = float(row.get("speed_mps") or 0.0)
        moved = start_x is None or abs(float(row.get("x") or 0.0) - float(start_x)) > 1.0
        if speed <= 0.05 and moved:
            if open_stop is None:
                open_stop = {"t_start": row.get("t"), "x_start": row.get("x"),
                             "t_end": row.get("t"), "x_end": row.get("x"),
                             "frames": 0, "red_frames": 0,
                             "min_remaining_m": None}
            open_stop["t_end"] = row.get("t")
            open_stop["x_end"] = row.get("x")
            open_stop["frames"] += 1
            red_light = ((row.get("integration") or {}).get("red_light") or {})
            if red_light.get("latched"):
                open_stop["red_frames"] += 1
            remaining = red_light.get("remaining_m")
            if remaining is not None and (
                    open_stop["min_remaining_m"] is None
                    or float(remaining) < open_stop["min_remaining_m"]):
                open_stop["min_remaining_m"] = float(remaining)
        elif open_stop is not None and speed > 0.05:
            stops.append(open_stop)
            open_stop = None
    if open_stop is not None:
        stops.append(open_stop)
    releases = []
    for row in rows:
        event = ((row.get("integration") or {}).get("red_light") or {}).get("release")
        if event:
            releases.append({
                "t": _round(row.get("t")), **event,
                "speed_mps": _round(row.get("speed_mps")),
                "x": _round(row.get("x")),
                "target_mps": _round((row.get("speed_control") or {}).get(
                    "final_target_mps"))})
    vision = (rows[-1].get("vision_navigation") or {})
    return {
        "schema": "b4_f1_evidence/v2",
        "run_id": record["run_id"],
        "scenario": record["scenario"],
        "candidate_commit": record["candidate_commit"],
        "world": record["world"]["path"],
        "world_sha256": record["world"]["sha256"],
        "signal_layout": record.get("signal_layout"),
        "destination_id": record["destination_id"],
        "frames": len(rows),
        "t_last_s": _round(rows[-1].get("t")),
        "final_state": vision.get("state"),
        "connector_id": vision.get("connector_id"),
        "exit_lane_id": vision.get("exit_lane_id"),
        "phase": vision.get("phase"),
        "max_speed_mps": _round(max(float(row.get("speed_mps") or 0.0) for row in rows)),
        "signal_heads_seen": sorted(head for head in heads if head),
        "verified_red_observations": len(reds),
        "first_verified_red": reds[0] if reds else None,
        "last_verified_red": reds[-1] if reds else None,
        "stops": [
            {"t_start": _round(item["t_start"]), "t_end": _round(item["t_end"]),
             "duration_s": _round(float(item["t_end"]) - float(item["t_start"])),
             "x_start": _round(item["x_start"]), "x_end": _round(item["x_end"]),
             "frames": item["frames"], "red_latched_frames": item["red_frames"],
             "min_red_remaining_m": _round(item["min_remaining_m"])}
            for item in stops],
        "releases": releases,
        "line_stop": next((stop for stop in stops
                           if stop["red_frames"] > 0), None) if False else next(
            ({"t_start": _round(item["t_start"]), "t_end": _round(item["t_end"]),
              "duration_s": _round(float(item["t_end"]) - float(item["t_start"])),
              "x_start": _round(item["x_start"]), "x_end": _round(item["x_end"]),
              "red_latched_frames": item["red_frames"],
              "min_red_remaining_m": _round(item["min_remaining_m"])}
             for item in stops
             if item["red_frames"] > 0
             and item["min_remaining_m"] is not None
             and float(item["min_remaining_m"]) < 30.0), None),
        "requests": (rows[-1].get("vision_navigation") or {}).get("requests"),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)
    data = extract(args.run_dir.resolve())
    out = args.out or (args.run_dir.resolve() / "b4_evidence.json")
    out.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(data, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
