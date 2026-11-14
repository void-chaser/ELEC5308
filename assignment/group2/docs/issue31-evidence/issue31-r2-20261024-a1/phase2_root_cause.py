"""R1: is the phase-2 curvature limit caused by route points behind the ego?

Rebuilds, for every trace cycle, the local path that navigation_guidance hands to
the planner. It calls navigation_guidance.make_instruction with the same
arguments the demo's advisor uses (carried route_index, completed / active
lane-change edge keys), then recomputes the curvature speed limit with
BasicPlanner._speed_from_path_curvature and compares it with the recorded
speed_limit_sources.curvature_mps.

A route point behind the ego is reachable because make_instruction builds the
local path from the nearest route waypoint and only then inserts (0, 0) at the
front: if the nearest waypoint is already behind the car, the source path starts
with a 180 degree reversal.

Usage:
  python phase2_root_cause.py --run <dir> --out <json> [--label NAME]
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import types

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "examples/webots_demo/controllers/group2_demo"))

from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402
from navigation_guidance import make_instruction  # noqa: E402

MINIMUM_SPEED_MPS = 1.0
CRUISE_MPS = 25.0


def read_rows(path: pathlib.Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def turn_angles(points) -> list[float]:
    angles = []
    for first, second, third in zip(points, points[1:], points[2:]):
        v1 = (second[0] - first[0], second[1] - first[1])
        v2 = (third[0] - second[0], third[1] - second[1])
        n1 = math.hypot(*v1)
        n2 = math.hypot(*v2)
        if n1 < 1e-9 or n2 < 1e-9:
            continue
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        dot = v1[0] * v2[0] + v1[1] * v2[1]
        angles.append(abs(math.degrees(math.atan2(cross, dot))))
    return angles


def analyse(run_dir: pathlib.Path, label: str, since_s: float) -> dict:
    route = json.loads((run_dir / "navigation" / "current_route.json").read_text(encoding="utf-8"))
    rows = read_rows(run_dir / "ego_trace.jsonl")
    edges = route.get("edges", [])
    change_keys = {edge.get("edge_key") for edge in edges
                   if edge.get("type", "").startswith("change")}
    planner = BasicPlanner(cruise_speed_mps=CRUISE_MPS,
                           minimum_speed_mps=MINIMUM_SPEED_MPS)

    route_index = 0
    completed: set[str] = set()
    active: set[str] = set()
    seen_active = False
    cycles = []
    errors = 0
    for row in rows:
        identity = row.get("active_lane_change_identity")
        active = {identity[1]} if isinstance(identity, list) and len(identity) > 1 else set()
        if active:
            seen_active = True
        if row.get("completion_feedback") or (seen_active and not active):
            completed |= change_keys
        state = types.SimpleNamespace(
            position=tuple(float(v) for v in row["ego_position_xy_m"]),
            heading_rad=float(row["ego_heading_rad"]),
            speed_mps=float(row.get("ego_speed_mps") or 0.0),
        )
        try:
            instruction, route_index = make_instruction(
                route, state, route_index,
                completed_edge_keys=completed, active_edge_keys=active,
            )
        except (KeyError, ValueError, TypeError, IndexError):
            errors += 1
            continue
        local = tuple((float(a), float(b)) for a, b in (instruction.local_path_m or ()))
        if instruction.status in ("ERROR", "OFF_ROUTE") or len(local) < 2:
            cycles.append({
                "simulation_time_s": float(row["simulation_time_s"]),
                "status": instruction.status,
                "usable": False,
            })
            continue
        cap = float(planner._speed_from_path_curvature(local))
        recorded = (row.get("speed_limit_sources") or {}).get("curvature_mps")
        first_forward = local[1][0]
        angles = turn_angles(local)
        cycles.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "status": instruction.status,
            "usable": True,
            "local_points": len(local),
            "first_point_forward_m": first_forward,
            "behind_ego": first_forward <= 0.0,
            "max_turn_deg": max(angles) if angles else 0.0,
            "fold_at_first_point_deg": abs(math.degrees(math.atan2(
                local[1][0] * local[2][1] - local[1][1] * local[2][0],
                local[1][0] * local[2][0] + local[1][1] * local[2][1],
            ))) if len(local) > 2 and math.hypot(*local[1]) > 1e-9 else None,
            "recomputed_curvature_mps": cap,
            "recorded_curvature_mps": None if recorded is None else float(recorded),
            "recomputed_limited": cap < 8.0,
            "recorded_limited": None if recorded is None else float(recorded) < 8.0,
        })

    window = [c for c in cycles if c["simulation_time_s"] >= since_s and c.get("usable")]
    compared = [c for c in window if c["recorded_limited"] is not None]
    matches = sum(1 for c in compared if c["recomputed_limited"] == c["recorded_limited"])
    recorded_limited = [c for c in compared if c["recorded_limited"]]
    behind = [c for c in recorded_limited if c["behind_ego"]]
    kink_only = [c for c in recorded_limited
                 if not c["behind_ego"] and (c["max_turn_deg"] or 0.0) >= 30.0]
    neither = [c for c in recorded_limited
               if not c["behind_ego"] and (c["max_turn_deg"] or 0.0) < 30.0]
    return {
        "label": label,
        "run_dir": str(run_dir),
        "route_epoch": route.get("route_epoch"),
        "route_waypoints": len(route.get("waypoints", [])),
        "trace_cycles": len(rows),
        "navigation_errors": errors,
        "window_since_s": since_s,
        "cycles_in_window": len(window),
        "compared": len(compared),
        "agreement_on_limited": matches,
        "agreement_rate": None if not compared else matches / len(compared),
        "recorded_limited_cycles": len(recorded_limited),
        "recorded_limited_with_first_point_behind": len(behind),
        "recorded_limited_first_point_behind_rate": (
            None if not recorded_limited else len(behind) / len(recorded_limited)),
        "recorded_limited_kink_only": len(kink_only),
        "recorded_limited_neither": len(neither),
        "recomputed_limited_cycles": sum(1 for c in compared if c["recomputed_limited"]),
        "cycles": cycles,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="append", required=True,
                        help="NAME=PATH; repeatable")
    parser.add_argument("--since", type=float, default=9.0)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    reports = []
    for item in args.run:
        label, _, path = item.partition("=")
        reports.append(analyse(pathlib.Path(path), label, args.since))
    payload = {"runs": reports}
    pathlib.Path(args.out).write_text(json.dumps(payload, indent=1) + chr(10), encoding="utf-8")
    print(json.dumps([{key: value for key, value in report.items() if key != "cycles"}
                      for report in reports], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
