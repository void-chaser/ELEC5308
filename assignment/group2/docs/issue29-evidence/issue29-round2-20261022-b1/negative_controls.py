"""Offline analysis of the two issue22 negative-control traces.

Both runs are recorded up to the harness wall budget / deny completion; this
script answers the two questions the negative controls were asked, using the
recorded rows only.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path


def rows_of(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]


def finite(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def adjacent(path: Path) -> dict:
    rows = rows_of(path)
    gaps = [(float(row["simulation_time_s"]), float(row["front_gap_m"]),
             float(row.get("ego_speed_mps") or 0.0),
             (row.get("speed_limit_sources") or {}).get("obstacles_mps"),
             row.get("planner_state"), row.get("final_gate_result"))
            for row in rows if finite(row.get("front_gap_m"))]
    zero_speed = [item for item in gaps if item[3] == 0]
    braking = [item for item in gaps if (item[3] or 99) < 8.0]
    closest = min(gaps, key=lambda item: item[1]) if gaps else None
    return {
        "trace_rows": len(rows),
        "rows_with_front_gap": len(gaps),
        "front_actor_ids": sorted({str(row.get("front_actor")) for row in rows
                                   if row.get("front_actor")}),
        "gap_window_s": [gaps[0][0], gaps[-1][0]] if gaps else None,
        "first_gap_m": gaps[0][1] if gaps else None,
        "closest_gap_m": None if closest is None else closest[1],
        "closest_gap_time_s": None if closest is None else closest[0],
        "closest_gap_ego_speed_mps": None if closest is None else closest[2],
        "closest_gap_obstacles_mps": None if closest is None else closest[3],
        "obstacles_mps_zero_rows": len(zero_speed),
        "obstacles_mps_below_navigation_cap_rows": len(braking),
        "gate_results": {value: sum(1 for item in gaps if item[5] == value)
                         for value in {item[5] for item in gaps}},
        "final_speed_mps": rows[-1].get("ego_speed_mps") if rows else None,
        "last_simulation_time_s": rows[-1].get("simulation_time_s") if rows else None,
    }


def front_gap(path: Path) -> dict:
    rows = rows_of(path)
    reasons: dict[str, int] = {}
    accepted = 0
    executing = 0
    for row in rows:
        reason = str(row.get("final_gate_reason"))
        reasons[reason] = reasons.get(reason, 0) + 1
        accepted += int(row.get("final_gate_result") == "accepted")
        executing += int(row.get("planner_state") == "EXECUTING")
    return {
        "trace_rows": len(rows),
        "accepted_rows": accepted,
        "executing_rows": executing,
        "denied_rows": sum(count for reason, count in reasons.items()
                           if reason != "None" and "below_minimum" in reason),
        "gate_reasons": dict(sorted(reasons.items(), key=lambda item: -item[1])[:6]),
        "last_simulation_time_s": rows[-1].get("simulation_time_s") if rows else None,
    }


def main(argv: list[str]) -> int:
    base = Path(argv[1])
    out = {
        "adjacent_lane_actor_F_left": adjacent(base / "neg-adjacent-lane-actor-F-left" / "ego_trace.jsonl"),
        "front_gap_below_15_F_left": front_gap(base / "neg-front-gap-below-15-F-left" / "ego_trace.jsonl"),
    }
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
