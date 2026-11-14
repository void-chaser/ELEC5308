# Decide the stop line / stop sign distance convention

Labels: decision needed, planning, follow-up to #31 item 5.

## Problem

The planner now mixes two distance conventions in the same decision.

* **Bumper clearance.** Since #29 round 3, every *obstacle* comparison subtracts
  `front_overhang_m` first: `clearance = distance_m - front_overhang_m`, and
  `stop_distance_m = 5.0` is a bumper-to-bumper gap
  (`src/group2_autonomy/planning/basic_planner.py::_speed_from_obstacles`, and the
  round-3 analysis section 3.2).
* **Distance to the line.** Stop signs and stop lines are still compared as a
  range to the painted line or the sign: `_speed_from_traffic_conditions` reads
  `stop_line_distance_m` and `stop_sign_slow_distance_m` and compares them against
  the same `stop_distance_m` stop band. The demo sets
  `STOP_SLOW_DISTANCE_M = 45.0` (`group2_demo.py`).

So one rule says "the front bumper is 5.0 m from the object" and the other says
"the line is 5.0 m ahead of the ego origin", which is a 3.6775 m difference with
the demo's `FRONT_SWEEP_M`. Nothing is broken today - the demo's stop-sign band is
45 m, far outside the 1.75 m of ambiguity - but the two cannot both be right if
the band is ever tightened.

Evidence: `docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md`
section 5.4 item 5; `docs/issue29-evidence/issue29-round3-20261023-c1/FOLLOWUP_ISSUE.md`
section 5.

## Option A - unify on the bumper clearance

Subtract `front_overhang_m` from `stop_line_distance_m` and from the stop-sign
distance before comparing, exactly as the obstacle rule does. The reported
`.distance_m` on the traffic condition could stay raw and the subtraction happen
in the planner, which keeps the perception module's units unchanged.

* Effect: every stop-line and stop-sign stop point moves **3.6775 m later** with
  the demo geometry (the bumper reaches the line when the ego origin is 3.6775 m
  behind it).
* Tests to update: the stop-sign / stop-line expectations in
  `tests/unit/test_basic_planner.py` and any scenario that asserts a stopping
  position relative to a line.
* Risk: all existing stop-line evidence becomes incomparable unless the runs are
  repeated.

## Option B - keep distance-to-line and say so

Leave the behaviour, and make the split explicit: rename or document the
stop-line path as "distance to the line from the ego origin", keep
`stop_distance_m` for it, and use a separate, differently named threshold
(`stop_clearance_m`) for the obstacle rule so the two cannot be confused. No
behaviour change.

* Effect: none on the vehicle; the ambiguity becomes a naming problem.
* Tests: none need to change; a doc-comment test or a schema note would pin the
  convention.

## Recommendation

Option B first (cheap, no evidence churn), and Option A only if a scenario is
added that needs the two bands to agree. Whichever is chosen, the decision should
be recorded next to `docs/known-limitations/range-and-camera-channels.md`
section 3, which currently describes the split as a known limitation.
