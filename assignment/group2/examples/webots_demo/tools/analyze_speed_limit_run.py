"""Summarise one normal-entry run's speed-limit chain from its frame trace.

The trace is the controller's own per-cycle record.  This tool reads it and
reports, without inferring anything:

* the confirmed road limit over time (from recognised signs only);
* every speed-limit observation the planner accepted, with class, confidence,
  range and freshness (rejected/association records are counted separately);
* the target the controller received and the actual speed;
* the binding reason per cycle;
* whether the target ever exceeded the confirmed limit (must be false).

It reads a run directory containing frames.jsonl and run_record.json and writes
speed_summary.json next to them.

Usage:
    python examples/webots_demo/tools/analyze_speed_limit_run.py <run-dir>
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
from collections import Counter
from pathlib import Path


def _frames(path: Path):
    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except ValueError:
                continue


def _speed_control(row):
    return row.get("speed_control") or {}


def _limits(row):
    return ((row.get("integration") or {}).get("speed_limits") or {})


def _round(value, digits=3):
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return round(number, digits) if math.isfinite(number) else None


def _runs(values):
    """Group consecutive (t, value) samples with the same value."""
    groups = []
    for t, value in values:
        key = None if value is None else round(float(value), 3)
        if groups and groups[-1]["value"] == key:
            groups[-1]["t_end"] = t
            groups[-1]["samples"] += 1
        else:
            groups.append({"value": key, "t_start": t, "t_end": t, "samples": 1})
    return groups


def summarise(run_dir: Path) -> dict:
    frames_path = run_dir / "frames.jsonl"
    record_path = run_dir / "run_record.json"
    rows = [row for row in _frames(frames_path)
            if row.get("run_id") in (None, json.loads(
                record_path.read_text(encoding="utf-8"))["run_id"])]
    if not rows:
        raise SystemExit("no frames")
    start = rows[0].get("t")
    end = rows[-1].get("t")
    speeds = [float(row.get("speed_mps") or 0.0) for row in rows]
    commands = [float((row.get("speed_control") or {}).get("final_target_mps") or 0.0)
                for row in rows]
    limit_series = [(float(row.get("t") or 0.0),
                     _speed_control(row).get("confirmed_road_limit_mps"))
                    for row in rows]
    observations = []
    association = Counter()
    reasons = Counter()
    above_limit = 0
    for row in rows:
        for observation in _limits(row).get("speed_limit_observations") or ():
            observations.append({
                "t": _round(row.get("t")),
                **{key: (_round(observation.get(key), 4)
                         if key in ("limit_mps", "confidence", "distance_m")
                         else observation.get(key))
                   for key in ("state", "limit_mps", "confidence", "distance_m",
                               "observed_at", "is_fresh")},
            })
        status = (row.get("vision_navigation") or {}).get("sign_association") or {}
        for record in status.get("records") or ():
            association[str(record.get("reason"))] += 1
        reason = _speed_control(row).get("primary_reason")
        if reason:
            reasons[str(reason)] += 1
        if _speed_control(row).get("above_road_limit"):
            above_limit += 1
    limit_groups = _runs(limit_series)
    # First time each new confirmed limit actually changed the target.
    changes = []
    for previous, current in itertools.pairwise(limit_groups):
        at = current["t_start"]
        after = [row for row in rows if float(row.get("t") or 0.0) >= at]
        before = [row for row in rows if float(row.get("t") or 0.0) < at][-1:]
        changes.append({
            "t_s": _round(at),
            "from_mps": previous["value"],
            "to_mps": current["value"],
            "from_kmh": (None if previous["value"] is None
                         else round(previous["value"] * 3.6)),
            "to_kmh": (None if current["value"] is None else round(current["value"] * 3.6)),
            "speed_before_mps": (_round(before[0].get("speed_mps"), 3) if before else None),
            "target_after_mps": (_round(_speed_control(after[0]).get("final_target_mps"), 3)
                                 if after else None),
            "max_speed_after_mps": (_round(max(float(row.get("speed_mps") or 0.0)
                                              for row in after), 3) if after else None),
        })
    integration = ((rows[-1].get("integration") or {}).get("channels") or {})
    return {
        "schema": "speed_limit_run_summary/v1",
        "run_id": json.loads(record_path.read_text(encoding="utf-8"))["run_id"],
        "frames": len(rows),
        "t_start_s": _round(start),
        "t_end_s": _round(end),
        "max_speed_mps": _round(max(speeds)),
        "max_speed_kmh": round(max(speeds) * 3.6),
        "max_target_mps": _round(max(commands)),
        "time_above_5_mps_s": _round(sum(
            float(rows[i + 1].get("t") or 0.0) - float(rows[i].get("t") or 0.0)
            for i in range(len(rows) - 1) if speeds[i] > 5.0)),
        "time_above_10_mps_s": _round(sum(
            float(rows[i + 1].get("t") or 0.0) - float(rows[i].get("t") or 0.0)
            for i in range(len(rows) - 1) if speeds[i] > 10.0)),
        "above_road_limit_frames": above_limit,
        "channels": integration,
        "limit_groups": limit_groups,
        "limit_changes": changes,
        "observations": observations,
        "observation_counts": dict(Counter(
            f"{item['state']}@{item['confidence']}" for item in observations)),
        "association_reasons": dict(association),
        "primary_reasons": dict(reasons),
        "final_state": (rows[-1].get("vision_navigation") or {}).get("state"),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)
    summary = summarise(args.run_dir.resolve())
    out = args.out or (args.run_dir.resolve() / "speed_summary.json")
    out.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
