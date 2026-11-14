# Apply the obstacle envelope only to obstacles on the planned path

Labels: behaviour change, planning, follow-up to #31 (A) and #29 round 4.

## Problem

`BasicPlanner.obstacle_envelope_decel_mps2` (default `None`, demo passes 2.5)
caps a non-zero obstacle speed at

    sqrt(2 * a * max(0, clearance - stop_distance_m))

The cap is applied to `nearest_clearance`, which is the minimum over *every*
detection the cycle treats as an overlap - including the ones that overlap only
because the path geometry could not decide them (`fail_closed_*`). A camera
detection past the end of the planned path therefore gets a kinematic limit even
though nothing is on the path there.

## Measured cost (issue #31 comment, round-4 `normal_F_left`)

45 cycles with `obstacles_mps < 25` (t = 13.05-24.94 s), replayed per cycle:

* 45/45 have `geometry_source = camera`, forward **27.157-41.407 m**, clearance
  **23.479-37.729 m**;
* 45/45 are **beyond the end of that cycle's planned path** (40 cycles have a
  16.70-19.32 m path; 5 cycles at t = 24.90-24.94 have a 1.75-1.82 m path), so
  `_obstacle_overlaps_path` keeps them by fail-closed;
* the recorded `obstacles_mps` equals `sqrt(2 * 2.5 * (clearance - 5))` cycle by
  cycle, range **9.612-12.792 m/s**;
* **0/45** of those limits is below the target speed that applied at the time, so
  no cycle actually decelerated, and there was no 0 m/s cycle and no HOLD.

With the 8 m/s navigation cap the envelope starts to bite at a **17.8 m**
clearance. The direction is conservative, but it means a far-away camera detection
past the path end can depress the target for reasons unrelated to the path.

## What issue #31 already added (no behaviour change)

PR for #31 adds the diagnostics this change needs, without changing any decision:

* `Detection` overlap decisions now carry a reason:
  `corridor_confirmed`, `path_projection`, `lane_filter`,
  `fail_closed_no_bounds`, `fail_closed_short_path`, `fail_closed_beyond_path_end`;
* `planner.last_obstacle_nearest["overlap_reason"]`;
* `planner.last_speed_limit_sources["fail_closed_overlap_count"]`.

Both fields are written into the demo trace automatically, so this issue can be
evaluated against recorded runs before changing anything.

## Proposed change (needs a decision first)

Keep the **stop / slow / hysteresis** rules exactly as they are - they must stay
fail-closed, because dropping an undecidable detection there is a safety
regression. Change only the **envelope** input: compute it from the nearest
overlap whose reason is `corridor_confirmed` or `path_projection`, and leave the
fail-closed overlaps out of the envelope. If no such overlap exists, the envelope
is not applied (the stop / slow rule still is).

## Acceptance criteria for that change

1. Every one of the 45 cycles above reports `obstacles_mps = 25.0` again, because
   none of them has a path-projected overlap.
2. The round-4 approach runs (5 m/s and 8 m/s) keep their measured final bumper
   gaps, since their in-corridor targets are `corridor_confirmed` lidar clusters.
3. `fail_closed_overlap_count` is > 0 in exactly the cycles whose target is now
   no longer envelope-limited; the two numbers must reconcile cycle by cycle.
4. No change to `stop_distance_m`, `slow_distance_m`, hysteresis or the
   missed-frame rule.

## Evidence

* `docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md` section 7
  (the round-5 correction that added this analysis);
* `docs/issue29-evidence/issue29-postmerge-20261023-e1/recheck_round4_limited_cycles.py`
  and its output, which produced the 45-cycle table;
* `docs/issue31-evidence/issue31-r1-20261024-a1/PHASE2_OVERLAP_REASON.md` for the
  diagnostic fields this issue depends on.
