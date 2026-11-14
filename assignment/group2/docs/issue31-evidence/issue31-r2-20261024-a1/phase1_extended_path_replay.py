"""Phase 1 replay: cycles where the obstacle rule limited the target in round 4.

Reads the round-4 normal_F_left ego trace (not committed; 41 MB) and re-derives
every cycle whose recorded obstacle limit is below the 25 m/s cruise speed. For
each of them it rebuilds the detection the planner called nearest-overlapping
(forward distance, lateral interval, corridor_confirmed) against the recorded
planned local path, and answers three questions with the pre-change planner
(upstream/main, loaded with git show) and with the current one:

* does the detection overlap the path (and with which reason);
* what does the obstacle rule command for that single detection;
* which cycles therefore recover to the cruise speed.

It also checks that the replay reproduces the recorded limit with the old rules,
so a disagreement is a finding rather than a silent modelling error.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import subprocess
import sys
import types

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src"))

from group2_autonomy.core import Detection, PerceptionResult  # noqa: E402
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

PLANNER_SOURCE = "src/group2_autonomy/planning/basic_planner.py"

# The demo controller's constants (group2_demo.py), repeated here because the
# controller module pulls in the Webots API.
CRUISE_MPS = 25.0
MINIMUM_MPS = 1.0
SLOW_DISTANCE_M = 10.0
STOP_DISTANCE_M = 5.0
MARGIN_M = 0.35
FRONT_OVERHANG_M = 3.6775
DECEL_MPS2 = 2.5

EXTENSION_M = SLOW_DISTANCE_M + FRONT_OVERHANG_M


def load_old_planner(revision: str):
    completed = subprocess.run(
        ["git", "show", f"{revision}:{PLANNER_SOURCE}"],
        cwd=REPO_ROOT, capture_output=True, text=True, check=False,
    )
    if completed.returncode != 0:
        raise SystemExit(f"cannot read {revision}:{PLANNER_SOURCE}: {completed.stderr.strip()}")
    module = types.ModuleType("group2_autonomy.planning._basic_planner_old")
    module.__package__ = "group2_autonomy.planning"
    module.__file__ = f"<git show {revision}:{PLANNER_SOURCE}>"
    exec(compile(completed.stdout, module.__file__, "exec"), module.__dict__)
    return module.BasicPlanner


def make_planner(cls):
    return cls(
        cruise_speed_mps=CRUISE_MPS,
        minimum_speed_mps=MINIMUM_MPS,
        stop_distance_m=STOP_DISTANCE_M,
        slow_distance_m=SLOW_DISTANCE_M,
        obstacle_lane_margin_m=MARGIN_M,
        front_overhang_m=FRONT_OVERHANG_M,
        obstacle_envelope_decel_mps2=DECEL_MPS2,
    )


def make_detection(nearest: dict) -> Detection:
    bounds = nearest.get("lateral_bounds_m")
    return Detection(
        bounding_box=(0.0, 0.0, 40.0, 40.0),
        class_name=str(nearest.get("class_name") or "unknown"),
        confidence=0.9,
        distance_m=float(nearest["forward_m"]),
        lateral_bounds_m=None if bounds is None else tuple(float(v) for v in bounds),
        geometry_source=str(nearest.get("geometry_source") or "camera"),
        corridor_confirmed=bool(nearest.get("corridor_confirmed")),
    )


def speed_for(planner, item: Detection, path) -> float:
    perception = PerceptionResult(timestamp=1.0, detections=(item,))
    return float(planner._speed_from_obstacles(perception, path, corridor_path=path))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--old-ref", default="upstream/main")
    parser.add_argument("--limit-mps", type=float, default=25.0)
    args = parser.parse_args(argv)

    old_cls = load_old_planner(args.old_ref)
    trace_path = pathlib.Path(args.trace)
    rows = []
    with trace_path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))

    cycles = []
    for row in rows:
        sources = row.get("speed_limit_sources") or {}
        recorded = sources.get("obstacles_mps")
        if recorded is None or float(recorded) >= args.limit_mps:
            continue
        nearest = sources.get("obstacle_nearest")
        if not isinstance(nearest, dict):
            cycles.append({
                "simulation_time_s": float(row["simulation_time_s"]),
                "recorded_obstacles_mps": float(recorded),
                "replayable": False,
                "note": "no obstacle_nearest recorded",
            })
            continue
        path = tuple((float(p[0]), float(p[1])) for p in (row.get("planned_local_path_m") or []))
        item = make_detection(nearest)
        old_planner = make_planner(old_cls)
        new_planner = make_planner(BasicPlanner)
        old_overlap, old_reason = old_planner._obstacle_overlaps_path_detail(item, path)
        new_overlap, new_reason = new_planner._obstacle_overlaps_path_detail(item, path)
        old_speed = speed_for(old_planner, item, path)
        new_speed = speed_for(new_planner, item, path)
        cycles.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "replayable": True,
            "recorded_obstacles_mps": float(recorded),
            "recorded_target_speed_mps": row.get("target_speed_mps"),
            "ego_speed_mps": row.get("ego_speed_mps"),
            "geometry_source": item.geometry_source,
            "corridor_confirmed": item.corridor_confirmed,
            "forward_m": item.distance_m,
            "clearance_m": float(item.distance_m) - FRONT_OVERHANG_M,
            "lateral_bounds_m": None if item.lateral_bounds_m is None else list(item.lateral_bounds_m),
            "path_point_count": len(path),
            "path_end_m": None if not path else max(p[0] for p in path),
            "path_length_m": None if len(path) < 2 else round(sum(
                math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])), 3),
            "extension_end_m": (None if not path else max(p[0] for p in path) + EXTENSION_M),
            "old_overlap": bool(old_overlap),
            "old_reason": old_reason,
            "new_overlap": bool(new_overlap),
            "new_reason": new_reason,
            "old_speed_mps": old_speed,
            "new_speed_mps": new_speed,
            "old_matches_recorded": abs(old_speed - float(recorded)) <= 1e-9,
            "recovered_to_cruise": abs(new_speed - CRUISE_MPS) <= 1e-9,
        })

    replayable = [c for c in cycles if c["replayable"]]
    still_limited = [c for c in replayable if not c["recovered_to_cruise"]]
    reasons = {}
    for cycle in still_limited:
        reasons[cycle["new_reason"]] = reasons.get(cycle["new_reason"], 0) + 1
    short_paths = [c for c in still_limited if c["path_point_count"] < 2]
    past_extension = [c for c in still_limited
                      if c["path_end_m"] is not None
                      and c["forward_m"] > c["path_end_m"] + EXTENSION_M]
    summary = {
        "trace": str(trace_path),
        "trace_rows": len(rows),
        "cycles_below_limit": len(cycles),
        "replayable_cycles": len(replayable),
        "old_matches_recorded": sum(1 for c in replayable if c["old_matches_recorded"]),
        "recovered_to_cruise": sum(1 for c in replayable if c["recovered_to_cruise"]),
        "still_limited": len(still_limited),
        "still_limited_reasons": reasons,
        "still_limited_short_paths": len(short_paths),
        "still_limited_past_extension": len(past_extension),
        "still_limited_inside_extension": len(still_limited) - len(short_paths) - len(past_extension),
        "new_overlap_false": sum(1 for c in replayable if not c["new_overlap"]),
    }
    payload = {"summary": summary, "cycles": cycles}
    out_path = pathlib.Path(args.out)
    out_path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
