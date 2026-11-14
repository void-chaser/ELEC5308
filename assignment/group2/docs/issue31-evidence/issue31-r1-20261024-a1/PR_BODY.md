Refs #31 (not `Closes`: items 3, 5, (A) and (B) stay open as separate issues).

## What this PR does

Three changes, in three commits, plus the evidence that justifies each.

### 1. `fix`: the corridor when the planned path degenerates (item 6)

`RangeObstacleExtractor.extract()` used to read "no corridor" as "cannot rule it
out" and mark **every** cluster `in_corridor`; `_obstacle_overlaps_path` did the
same for every camera detection. A one-point path therefore turned every lidar
return into a stop - visible in the round-3 N2 run, whose last 77 cycles report
`obstacles_mps = 0.0` for a car parked in the *adjacent* lane.

* new `fallback_corridor_path(path, extension_m, *, front_overhang_m)`: a path with
  fewer than two usable points (empty, all-duplicate, or carrying NaN) becomes the
  straight line along the ego +x axis, `((0, 0), (extension + front_overhang, 0))`,
  anchored at the ego origin - the anchor that keeps the near field inside the
  corridor. A real path is returned unchanged; the tangent extension is not
  applied twice.
* `RangeObstacle.corridor_source` is `planned_path` or `ego_heading_fallback`; the
  fusion diagnostics carry the same field. **The corridor half width is unchanged**
  (`1.75 + 0.35` m).
* `BasicPlanner(degraded_path_speed_cap_mps=...)`, default `None` (no change). When
  set and the cycle has fewer than two waypoints, `target_speed = min(target_speed,
  cap)`; `last_speed_limit_sources` reports `degraded_path` and
  `degraded_path_cap_mps`. An empty path still forces `0.0`.
* `_obstacle_overlaps_path` projects a short path onto the same +x line instead of
  returning `True`; missing bounds/distance and anything beyond the fallback
  horizon are still fail-closed.
* the demo passes `DEGRADED_PATH_SPEED_CAP_MPS = 2.0`, documented as matching
  `BasicPlanner.lane_change_exit_speed_mps`'s default and deliberately *not*
  `MINIMUM_SPEED_MPS` (a floor, not a ceiling).

### 2. `feat`/`obs`: why an overlap counted (item A diagnostics, no behaviour change)

Every overlap decision now carries `corridor_confirmed`, `path_projection`,
`lane_filter`, `fail_closed_no_bounds`, `fail_closed_short_path` or
`fail_closed_beyond_path_end`, surfaced as
`last_obstacle_nearest["overlap_reason"]` and
`last_speed_limit_sources["fail_closed_overlap_count"]`. `_obstacle_overlaps_path`
keeps its signature and its `bool`; the reason comes from a detail function. A
parametrised test compares the target speed against a verbatim copy of the pre-#31
predicate and demands bit equality.

### 3. `feat`: record the IMU pitch in the trace (item 4, shadow)

`VehicleState` has no attitude field and the adapter discards roll and pitch, so
the demo reads `adapter.imu.getRollPitchYaw()[1]` and writes `imu_pitch_rad` next
to `simulation_time_s`. `None` when the device is missing, raises, or returns
something unusable. `rg imu_pitch_rad` finds no reader in the planner, the gate,
the analyzer or the #22 verifier.

## Behaviour change, stated plainly

Only for a path with fewer than two usable points. Two things change: adjacent-lane
obstacles stop being counted as threats, and a target the planner can still emit
is capped at 2.0 m/s instead of running at cruise.

The round-3 N2 replay quantifies the first: 77 one-point cycles and 196 zero-point
cycles all move from `obstacles_mps = 0.0` to `25.0`. It also shows the second
does not bite there: **all 273 cycles already recorded `emergency_stop = True`**
from downstream of the planner, so `final_target_after` is 0.0 in 273/273
(77/77 in the one-point stratum).

* the 77 one-point cycles are overridden by the navigation bridge's infeasible
  approach stop (`navigation_planner_bridge.py:583`); the planner's own
  conditions are all false (`lane_change_hold = False`, `perception_stale =
  False`, `not waypoints` false for one point);
* the 196 zero-point cycles come from `_empty_path()` while navigation is not
  active (`navigation_planner_bridge.py:484`).

So N2's vehicle behaviour is expected to be unchanged. See
`PHASE1_CORRIDOR_FALLBACK.md` section 5 and the `final_target_check` block in
`phase1_n2_replay.json`.

> An earlier revision of this description claimed the ego would creep at 2.0 m/s
> in those 77 cycles. That was wrong; the obstacle-channel numbers were not. See
> the correction comment on #31.

## Tests

* `tests/unit/test_issue31_degraded_path_corridor.py` - 25 tests: one-point path
  with a cluster dead ahead (in corridor) and 5 m aside (not), 5 degenerate path
  shapes, both channels' fail-closed branches, the cap's semantics and its
  `ValueError`s.
* `tests/unit/test_issue31_overlap_reason.py` - 29 tests: every reason, the
  diagnostics, and the bit-identical target vs the pre-#31 predicate.
* `tests/unit/test_issue31_imu_pitch_trace.py` - 7 tests: the field, `None`
  handling, the reader's failure modes.

```
$ python -m ruff check .
All checks passed!
$ python -m pytest -q
2262 passed in 50.14s
```

One existing test changed: `tests/unit/test_issue29_completion_label.py` lines
114-119, because its fixture predates `imu_pitch_rad` and the test enumerates the
trace fields the builder adds. Its `differing == set()` assertion is untouched, so
the set stays exhaustive. The two regression files the task protects
(`test_issue29_range_fusion_hardening.py`, `test_basic_planner.py`) are unchanged.

## Evidence

`docs/issue31-evidence/issue31-r1-20261024-a1/`:

| file | contents |
|---|---|
| `PHASE0_RESOLVED.md` | items 1a, 1b, 2 and (C) re-verified in code and by test; the scenario matrix regenerates with zero diff |
| `PHASE1_CORRIDOR_FALLBACK.md` | the change, the tests, and the N2 replay interpretation |
| `phase1_n2_replay.py`, `phase1_n2_replay.json` | the replay itself, before from `git show 5a901d1:...` |
| `PHASE2_OVERLAP_REASON.md` | the reason vocabulary and the no-behaviour-change proof |
| `PHASE3_IMU_PITCH.md` | the shadow field, the grep proving nothing reads it, the one-line test change |
| `ISSUE31_COMMENT.md` | the per-item status comment |
| `NEW_ISSUE_envelope_on_path_only.md`, `NEW_ISSUE_straight_high_speed_approach.md`, `NEW_ISSUE_stop_line_semantics.md` | drafts, deliberately not opened |

Also `docs/known-limitations/range-and-camera-channels.md`, which records items 3,
4 and 5 with the measured numbers and their source sections.

## Known gaps (not fixed here)

* **The two channels define a degenerate path slightly differently.** The planner
  tests `len(waypoints) < 2` on the resampled path; the range extractor tests the
  point count *after* dropping adjacent duplicates and non-finite points. They
  agree today because `_resample_path` collapses a zero-length path to exactly
  one point, so a duplicate pair never survives into the planner's path. If
  resampling ever changes, the two definitions must be unified deliberately
  rather than by accident.
* The IMU pitch is recorded but not used for anything; there is no pitch
  compensation in the fusion (see `NEW_ISSUE_*` drafts and
  `docs/known-limitations/range-and-camera-channels.md`).
* The envelope still acts on fail-closed overlaps (issue draft
  `NEW_ISSUE_envelope_on_path_only.md`); this PR only makes that visible.

## Out of scope, on purpose

Stop / hysteresis / missed-frame rules, the envelope formula,
`_range_scan_skip_reason`, the fusion drop conditions and every lane-change gate
decision are untouched. Items 3, 5, (A) and (B) are documentation plus issue
drafts only.

## Checklist

- [x] `ruff check .` clean
- [x] `pytest -q` green (2262 passed)
- [x] `git diff upstream/main --stat` limited to the files this issue allows
- [x] regression files unchanged
- [x] evidence under `docs/issue31-evidence/issue31-r1-20261024-a1/`
