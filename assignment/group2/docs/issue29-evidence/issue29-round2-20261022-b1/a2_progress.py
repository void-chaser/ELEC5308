"""Read-only recomputation of BasicPlanner._lane_change_is_complete for issue #29 A2.

Usage:
    python a2_progress.py <ego_trace.jsonl> [start_index] [end_index]

The frozen world path of a lane change is anchored at initiation
(basic_planner._start_lane_change), so world_path[0] is exactly the manoeuvre
start position and the trace row that first reports the active identity carries
the manoeuvre start heading.  Both are needed to rebuild progress/lateral error.
"""
from __future__ import annotations

import json
import math
import sys

LENGTH_M = 25.0          # LaneChangePlanner.lane_change_length_m default, no override
LATERAL_TOL_M = 1.5      # _lane_change_is_complete default
PROGRESS_MARGIN_M = 1.5  # progress >= length - 1.5


def load(path):
    with open(path, encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def main() -> None:
    path = sys.argv[1]
    start_index = int(sys.argv[2]) if len(sys.argv) > 2 else 3358
    end_index = int(sys.argv[3]) if len(sys.argv) > 3 else 3367
    rows = load(path)

    identity = next(row.get("active_lane_change_identity") for row in rows
                    if row.get("active_lane_change_identity"))
    identity = tuple(identity)
    first_active = next(index for index, row in enumerate(rows)
                        if row.get("active_lane_change_identity") == list(identity))
    anchor = rows[first_active]
    x0, y0 = anchor["ego_position_xy_m"]
    heading = anchor["ego_heading_rad"]
    world_path = anchor["frozen_world_path_m"]
    tx, ty = world_path[-1]

    print(f"identity                = {identity}")
    print(f"first active row (0-based) = {first_active} (line {first_active + 1}) "
          f"t={anchor['simulation_time_s']}")
    print(f"start position (row)     = ({x0:.12f}, {y0:.12f})")
    print(f"start heading (row)      = {heading:.12f}")
    print(f"frozen path[0]           = ({world_path[0][0]:.12f}, {world_path[0][1]:.12f})")
    print(f"|path[0] - start|        = {math.hypot(world_path[0][0] - x0, world_path[0][1] - y0):.3e} m")
    print(f"frozen path[-1] (target) = ({tx:.12f}, {ty:.12f})  points={len(world_path)}")
    print(f"frozen path chord        = {math.hypot(tx - x0, ty - y0):.6f} m")

    # Cross-check: heading implied by the first path segment (quintic tangent is
    # exactly +x at t=0, so it must agree with the recorded start heading).
    seg_heading = math.atan2(world_path[1][1] - world_path[0][1],
                             world_path[1][0] - world_path[0][0])
    print(f"heading from first segment = {seg_heading:.12f} "
          f"(delta {seg_heading - heading:+.3e} rad)")

    c, s = math.cos(heading), math.sin(heading)
    print()
    print(f"length_m = {LENGTH_M}, completion threshold = length - "
          f"{PROGRESS_MARGIN_M} = {LENGTH_M - PROGRESS_MARGIN_M}, "
          f"lateral tolerance = {LATERAL_TOL_M}")
    print()
    header = (f"{'idx':>5} {'line':>5} {'state':>9} {'phase':>8} {'t_s':>7} "
              f"{'progress':>10} {'short_by':>9} {'lat_err':>9} {'complete':>8} "
              f"{'lat_off':>9}")
    print(header)
    for index in range(start_index, end_index + 1):
        row = rows[index]
        px, py = row["ego_position_xy_m"]
        dx, dy = px - x0, py - y0
        progress = dx * math.cos(heading) + dy * math.sin(heading)
        lx, ly = px - tx, py - ty
        lateral_error = abs(-math.sin(heading) * lx + math.cos(heading) * ly)
        complete = (progress >= LENGTH_M - PROGRESS_MARGIN_M
                    and lateral_error <= LATERAL_TOL_M)
        offset = row.get("lateral_offset_m")
        print(f"{index:>5} {index + 1:>5} {str(row.get('planner_state')):>9} "
              f"{str(row.get('lane_change_phase')):>8} {row['simulation_time_s']:>7.2f} "
              f"{progress:>10.6f} {LENGTH_M - PROGRESS_MARGIN_M - progress:>9.6f} "
              f"{lateral_error:>9.6f} {str(complete):>8} "
              f"{('-' if offset is None else format(offset, '.6f')):>9}")


if __name__ == "__main__":
    main()
