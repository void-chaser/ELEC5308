#!/usr/bin/env python3
"""Recompute the estimate/observed timing comparison with explicit definitions.

The previous report compared the route estimate with the whole mission clock and
summarised the gap as "12-18%", which mixed several different quantities.  This
script separates them per run:

* route_estimate_s - the planner's own estimate for the route (route start to
  the bay stop waypoint; it includes the authored parking-lane traversal at
  1.6 m/s and excludes the pre-GO wait, signal waits and the parking phase);
* pre_go_wait_s    - the request time (the car is braked until GO);
* moving_time_s    - frames with the speed above 0.5 m/s (0.01 s per frame);
* stopped_time_s   - mission minus pre-GO wait and moving time: red lights,
  queueing and the stationary part of the parking phase;
* parking_phase_s  - from the first PARK_CONFIRM frame to the last frame;
* mission_time_s   - the simulation clock at the last frame.

The traffic-light hold flag is deliberately not used to estimate red waiting: it
stays latched in several runs and produced impossible totals (242 s of "red" in a
288 s run).  It reads the frozen 22-run frames; it re-runs nothing.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
RUNS = ROOT / "docs/issue49-evidence/20261106-route-audit"

MOVING_SPEED_MPS = 0.5
#: The frame trace is written every 10 ms of simulation time (24669 frames for
#: 246.69 s in the D1 run), not every 100 ms.
STEP_S = 0.01


def analyse(run_dir: Path, request_at_s: float) -> dict:
    moving_frames = 0
    confirm_t = None
    t_last = 0.0
    final_state = final_phase = None
    for line in (run_dir / "frames.jsonl").read_text(
            encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        t = float(row.get("t") or 0.0)
        t_last = max(t_last, t)
        if float(row.get("speed_mps") or 0.0) > MOVING_SPEED_MPS:
            moving_frames += 1
        navigation = row.get("vision_navigation") or {}
        if confirm_t is None and navigation.get("phase") == "PARK_CONFIRM":
            confirm_t = t
        final_state = navigation.get("state") or final_state
        final_phase = navigation.get("phase") or final_phase
    moving = moving_frames * STEP_S
    parking = 0.0 if confirm_t is None else max(0.0, t_last - confirm_t)
    stopped = max(0.0, t_last - request_at_s - moving)
    return {
        "run": run_dir.name,
        "mission_time_s": round(t_last, 2),
        "request_at_s": request_at_s,
        "pre_go_wait_s": request_at_s,
        "moving_time_s": round(moving, 2),
        "stopped_time_s": round(stopped, 2),
        "parking_phase_s": round(parking, 2),
        "final_state": final_state,
        "final_phase": final_phase,
    }


def main() -> int:
    matrix = json.loads((RUNS / "main11_analysis.json").read_text(encoding="utf-8"))
    estimates = {item["label"]: item["estimated_travel_time_s"]
                 for item in matrix["matrix"]}
    rows = []
    for index in range(1, 12):
        for tag, request_at in (("p1", 4.0), ("p2", 34.0)):
            run = f"main11-formal-d{index:02d}-{tag}"
            record = analyse(RUNS / run, request_at)
            record["target"] = f"D{index}"
            record["phase"] = tag
            record["route_estimate_s"] = estimates[f"D{index}"]
            record["estimate_minus_moving_s"] = round(
                record["route_estimate_s"] - record["moving_time_s"], 2)
            record["estimate_minus_moving_pct"] = round(
                100.0 * record["estimate_minus_moving_s"] / record["moving_time_s"], 1)
            rows.append(record)
    for tag in ("p1", "p2"):
        subset = [row for row in rows if row["phase"] == tag]
        values = sorted(row["estimate_minus_moving_pct"] for row in subset)
        print(tag, "median", values[len(values) // 2], "min", values[0],
              "max", values[-1])
    report = {
        "schema": "issue49_time_analysis/v3",
        "definitions": {
            "route_estimate_s": ("planner estimate, route start to bay stop; includes "
                                 "the authored parking-lane traversal at 1.6 m/s"),
            "mission_time_s": "simulation clock at the last frame",
            "pre_go_wait_s": "request time; the car is braked until GO",
            "moving_time_s": "frames with speed above 0.5 m/s, 0.01 s per frame",
            "stopped_time_s": "mission minus pre-GO and moving time",
            "parking_phase_s": "first PARK_CONFIRM frame to the last frame",
        },
        "note": ("the traffic-light hold flag stays latched in some runs and is not "
                 "used to estimate red waiting"),
        "rows": rows,
    }
    (HERE / "time_analysis.json").write_text(json.dumps(report, indent=2) + "\n",
                                             encoding="utf-8")
    lines = ["# Route estimate vs observed time", "",
             "| run | estimate s | moving s | stopped s | parking phase s | mission s "
             "| estimate - moving | % |",
             "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for row in rows:
        lines.append(
            f"| {row['run']} | {row['route_estimate_s']} | {row['moving_time_s']} | "
            f"{row['stopped_time_s']} | {row['parking_phase_s']} | "
            f"{row['mission_time_s']} | {row['estimate_minus_moving_s']} | "
            f"{row['estimate_minus_moving_pct']}% |")
    lines += ["", "Moving time counts only frames above 0.5 m/s, so red lights and",
              "queueing are excluded on both sides of the comparison. A negative",
              "value means the estimate is shorter than the measured moving time;",
              "the residual comes from junction slowdowns and the end-of-route stop.",
              ""]
    (HERE / "time_analysis.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote", HERE / "time_analysis.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
