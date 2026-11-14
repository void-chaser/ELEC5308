"""Read-only timeline summary of the r3c trace (issue #29 phase A).

Finds deceleration/stop episodes and prints the planner + perception state
that produced them, without dumping the multi-megabyte trace.
"""
from __future__ import annotations

import json
from pathlib import Path

TRACE = Path(
    "docs/issue21-evidence/serial-round-20261022-r3a/"
    "run-normal-F-left-r3c/webots/ego_trace.jsonl"
)


def load(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def nearest(row: dict) -> dict | None:
    return ((row.get("speed_limit_sources") or {}).get("obstacle_nearest")) or None


def brief(row: dict) -> str:
    limits = row.get("speed_limit_sources") or {}
    near = nearest(row)
    near_txt = "-"
    if near:
        lb = near.get("lateral_bounds_m")
        near_txt = "%s d=%.2f lat=%s c=%.2f n=%s/%s" % (
            near.get("class_name"), near.get("distance_m"),
            "[" + ", ".join("%.2f" % v for v in lb) + "]" if lb else "None",
            near.get("confidence"), near.get("overlapping_count"), near.get("detection_count"))
    return (
        "t=%6.2f v=%5.2f tgt=%5.2f curv=%6.2f obst=%6.2f traffic=%5.2f "
        "state=%s/%s lat_off=%s fe=%6.2f steer=%6.3f brake=%4.2f | %s"
        % (
            row.get("simulation_time_s"), row.get("ego_speed_mps") or 0.0,
            row.get("target_speed_mps") or -1.0,
            limits.get("curvature_mps") or -1.0,
            limits.get("obstacles_mps") or -1.0,
            limits.get("traffic_mps") or -1.0,
            row.get("planner_state"), row.get("lane_change_phase"),
            "%.2f" % row["lateral_offset_m"] if row.get("lateral_offset_m") is not None else "-",
            row.get("ego_heading_error_rad") or 0.0,
            row.get("steering") or 0.0, row.get("brake") or 0.0, near_txt,
        )
    )


def main() -> int:
    rows = load(TRACE)
    print(f"records={len(rows)} span={rows[0]['simulation_time_s']}..{rows[-1]['simulation_time_s']}")
    print(f"path len={len(rows[0].get('planned_local_path_m') or [])}")

    # 1) Where did the car actually stop after moving?
    moving = False
    episodes = []
    for i, row in enumerate(rows):
        v = row.get("ego_speed_mps") or 0.0
        if v > 1.0:
            moving = True
        elif moving and v < 0.05:
            episodes.append(i)
            moving = False
    print("stop episode starts (record index):", episodes)
    for idx in episodes:
        print()
        print("=== stop episode begin at record", idx)
        for row in rows[max(0, idx - 6): min(len(rows), idx + 4)]:
            print("   " + brief(row))
    print()
    print("=== last record")
    print("   " + brief(rows[-1]))
    print("   final_gate_reason=", rows[-1].get("final_gate_reason"),
          "completion_feedback=", rows[-1].get("completion_feedback"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
