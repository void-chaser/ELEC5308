# Issue #31 — Phase 1: the corridor when the planned path degenerates

This phase changes behaviour, and only for one situation: a planned path with
fewer than two usable points. Everything else keeps its pre-#31 path.

## 1. The defect

`RangeObstacleExtractor.extract()` computed the corridor from the planned path and
judged a cluster by its distance to that polyline. A path with fewer than two
points produced no polyline, `point_to_polyline_distance` returned `None`, and
`extract()` read "no corridor distance" as "cannot rule it out", i.e.
`in_corridor=True` for **every** cluster. The camera channel did the same thing
more directly: `BasicPlanner._obstacle_overlaps_path` returned `True` for every
detection when `len(path) < 2`.

So a degenerate path silently turned every lidar return and every camera
detection into a threat. The round-3 N2 run is the recorded instance: its last
77 cycles have a one-point path, and `obstacles_mps` was 0.0 while the only
cluster in the scan was a car parked in the **adjacent** lane (§4).

## 2. What changed

### `src/group2_autonomy/perception/range_obstacles.py`

| line | change |
|---|---|
| 87, 93 | `CORRIDOR_SOURCE_PLANNED_PATH = "planned_path"`, `CORRIDOR_SOURCE_EGO_HEADING_FALLBACK = "ego_heading_fallback"` |
| 96 | `_usable_path_points()`: finite points with adjacent duplicates removed. This is the degeneracy test used everywhere below, so an empty path, an all-duplicate path and a path carrying NaN all count as degenerate. |
| 117 | `fallback_corridor_path(path, extension_m, *, front_overhang_m=0.0)`: a normal path is returned cleaned and otherwise unchanged; a degenerate path returns the straight ego-heading line `((0, 0), (extension_m + front_overhang_m, 0))`. |
| 147 | `corridor_source_for_path(path)`: the label, so the fusion diagnostics can report it without recomputing obstacles. |
| 333-336 | `extract()` calls it first and only then applies `path_with_tangent_extension` when the path was real, so the fallback line is not extended a second time. |
| 380 | every `RangeObstacle` carries `corridor_source`. |
| 590 | `fuse_range_scan` diagnostics carry `corridor_source` next to `corridor_half_width_m`. |

**Anchor choice.** The line is anchored at the ego-frame origin `(0, 0)`, not at
the lone path point, and the docstring says why: the origin *is* the ego, so the
near field between the ego and any displaced point stays inside the corridor and
the line always spans the documented horizon. Anchoring at a displaced point
would translate the whole corridor away from the ego and could judge an obstacle
right in front of the bumper as "outside", which is the dangerous direction to be
wrong in. In every degenerate case observed so far the lone point is `(0, 0)`
anyway, so the two anchors coincide.

**The corridor half width does not change**: still `lane_half_width_m + margin_m`
= `1.75 + 0.35` = 2.10 m. The fallback only replaces the *centreline*.

### `src/group2_autonomy/planning/basic_planner.py`

| line | change |
|---|---|
| 92 | new constructor parameter `degraded_path_speed_cap_mps: float | None = None` |
| 231-238 | rejected when it is not a finite positive number (0, negative, NaN, inf, bool) |
| 669-671 | when the cycle has fewer than two waypoints **and** a cap is configured, `target_speed = min(target_speed, cap)` |
| 682-683 | `last_speed_limit_sources` reports `degraded_path` and `degraded_path_cap_mps` |
| 1781-1785 | `_obstacle_overlaps_path` projects a short path onto the same +x line instead of returning `True`. The line is not imported from the perception package because that package pulls in the vision stack, which a planner-only consumer does not install; the horizon is written as `slow_distance + 2 * front_overhang`, the same `extension + front_overhang` the extractor uses. Anything outside it (behind the ego, or beyond the horizon) is still fail-closed. |

Unchanged on purpose: `lateral_bounds_m is None` or `distance_m is None` still
returns `True` (fail-closed), the stop / hysteresis / missed-frame rules are
untouched, and `not waypoints` still forces `target_speed = 0.0` — an empty path
therefore stays a standstill whatever the cap is.

### `examples/webots_demo/controllers/group2_demo/group2_demo.py`

| line | change |
|---|---|
| 92-100 | `DEGRADED_PATH_SPEED_CAP_MPS = 2.0`, next to `MINIMUM_SPEED_MPS`, with the maintainer-approved comment: it applies only while the plan has fewer than two points; 2.0 m/s matches `BasicPlanner.lane_change_exit_speed_mps`'s default because both are the low speed used when the information behind the plan is incomplete; it deliberately does not reuse `MINIMUM_SPEED_MPS`, which is the *floor* of an obstacle slow zone and therefore the opposite semantic. |
| 1446 | `degraded_path_speed_cap_mps=DEGRADED_PATH_SPEED_CAP_MPS` |

## 3. Tests

New file `tests/unit/test_issue31_degraded_path_corridor.py`, 25 tests, nothing
else modified. It covers, in the order of the task:

| requirement | test |
|---|---|
| one-point path + cluster 8 m dead ahead -> in corridor, `ego_heading_fallback` | `test_a_cluster_straight_ahead_stays_in_the_fallback_corridor` |
| one-point path + cluster 5 m to the side -> **not** in corridor (the fix) | `test_a_cluster_in_the_neighbouring_lane_leaves_the_fallback_corridor` |
| the fallback is the ego axis out to `extension + front overhang`, half width unchanged | `test_the_fallback_line_is_the_ego_axis_out_to_the_forward_horizon` |
| a real path is returned unchanged and labelled `planned_path` | `test_a_planned_path_is_returned_unchanged_and_labelled` |
| empty / duplicate / all-duplicate / NaN / infinite paths all fall back without raising | `test_a_degenerate_path_falls_back_without_raising` (5 parametrisations) |
| the fusion diagnostics report the source | `test_fusion_diagnostics_record_the_corridor_source` |
| camera channel: `lateral_bounds_m=None` + one-point path -> still an overlap | `test_the_camera_channel_stays_fail_closed_without_lateral_bounds` |
| camera channel projects the short path onto the ego axis | `test_the_camera_channel_projects_a_single_point_path_onto_the_ego_axis` |
| camera channel stays fail-closed beyond the fallback horizon | `test_the_camera_channel_stays_fail_closed_beyond_the_fallback_horizon` |
| `None` (default) keeps the previous target | `test_no_cap_by_default_keeps_the_previous_target` |
| `2.0` bounds the degraded target, `degraded_path=True` | `test_a_configured_cap_bounds_the_degraded_target` |
| the cap never raises a target | `test_the_cap_never_raises_a_target` |
| a normal path is not marked degraded | `test_a_normal_path_is_not_marked_degraded` |
| an empty path still stops | `test_an_empty_path_still_stops` |
| 0, negative, NaN, +/-inf, bool -> `ValueError` | `test_an_invalid_cap_is_rejected` (7 parametrisations) |

The degenerate plan in those tests is produced through the real planner: two
identical goal waypoints give a zero-length path, which `_resample_path`
collapses to exactly one point — non-empty, so the empty-path stop does not fire,
but degenerate.

### Regression, unchanged old tests

```
$ $env:PYTHONPATH='src'; python -m pytest tests/unit/test_issue31_degraded_path_corridor.py -q
25 passed

$ python -m pytest tests/unit/test_issue29_range_fusion_hardening.py tests/unit/test_basic_planner.py \
      tests/unit/test_issue29_range_obstacles.py tests/unit/test_issue29_camera_frame.py -q
160 passed
```

`test_issue29_range_fusion_hardening.py` and `test_basic_planner.py` were not
edited: `git diff` on both is empty for this branch. Only one existing test calls
`_obstacle_overlaps_path` directly (`test_issue29_camera_frame.py:124,138`) and
it passes a real multi-point path, so the short-path branch is not pinned by any
old test.

## 4. Offline replay of the round-3 N2 trace

Script `phase1_n2_replay.py`, output `phase1_n2_replay.json`.

The trace records the full raw scan per cycle (`lidar_scan.range_mm`, 180 beams,
plus angles and mounting), so the scan is rebuilt exactly. It does **not** record
the camera detections (only the nearest overlapping one), so both passes replay
the lidar channel alone: identical fused detections, identical speed rule, only
the corridor rule differs. The "before" implementation is not a re-typed copy —
it is loaded from git.

```
trace:    docs/issue29-evidence/issue29-round3-20261023-c1/phase4-neg-front-gap-below-15-F-left/ego_trace.jsonl
before:   git show 5a901d1:src/group2_autonomy/perception/range_obstacles.py
          blob 6795e48c61cfc036f2657fb54e58b6979c1a6b83, 500 lines
after:    the working tree of this branch
```

### Result

| stratum | cycles | before: in-corridor clusters | before: `obstacles_mps` | after: in-corridor clusters | after: `obstacles_mps` |
|---|---|---|---|---|---|
| path 0 points | 196 | 3-5 | 0.0 (196/196) | 0 | 25.0 (196/196) |
| path 1 point | 77 | 4 | 0.0 (77/77) | 0 | 25.0 (77/77) |

273 of the 277 trace rows have a degenerate path and a scan; the four rows
without a scan are `t = 0.01-0.04 s`, where the lidar had not produced a new
sample yet and the recorded obstacle channel is `None`.

**The replay reproduces the recording exactly**: for all 273 cycles the
"before" pass returns the `obstacles_mps` the run recorded
(`replay_mismatches_against_recorded = 0`). That is what makes the "after"
column trustworthy rather than a second model of the same rule.

### Why the clusters are outside the corridor

At `t = 2.01 s` (the first one-point cycle) the scan has 31 usable beams of 180
and three clusters:

```
n=22  forward  7.83..9.01  lateral 2.53..4.36
n= 5  forward  9.53..10.31 lateral 2.52..2.68
n= 3  forward 11.19..11.87 lateral 2.66..2.72
```

They are one parked car in the **left** lane: the adjacent lane centre is 3.5 m
away and the body spans roughly 2.5-4.4 m. The ego corridor edge is 2.10 m, so
the nearest obstacle face is 0.43 m outside it. Nothing is on the ego axis
within the 17.355 m fallback horizon. The old code called that car a stop
because the path was degenerate, not because it was in the way.

## 5. What this changes in N2: the obstacle channel changes, the vehicle does not

**Obstacle channel.** For the 77 one-point cycles `obstacles_mps` moves from
`0.0` to `25.0`; the 196 zero-point cycles move the same way. That part stands.

**Final target.** It does not follow the obstacle channel in N2, because the
planner's own output never reached the vehicle in either stratum. The replay now
records `recorded_emergency_stop`, `recorded_target_speed_mps` and a recomputed
`final_target_after` per cycle:

| stratum | cycles | recorded `emergency_stop` | why the final target is 0 | `final_target_after` |
|---|---|---|---|---|
| path 1 point | 77 | 77/77 | the navigation bridge replaces the path with `PlannedPath(..., 0.0, ..., emergency_stop=True)` when the approach stop is infeasible (`navigation_planner_bridge.py:583`). The planner's own three conditions are all false: `lane_change_hold = False`, `perception_stale = False`, and `not waypoints` is false for a one-point path | 0.0 (77/77) |
| path 0 points | 196 | 196/196 | the bridge returns `_empty_path()` while navigation is not active (`navigation_planner_bridge.py:484`, gate reason `navigation_not_active`), which is already `waypoints=(), target_speed_mps=0.0, emergency_stop=True` | 0.0 (196/196) |

`final_target_after = 0.0 if recorded_emergency_stop else min(recorded other
limits, after obstacles_mps, 2.0)`; the script exits non-zero if the one-point
stratum is not all zero, and `final_target_check.passed` is `true` in
`phase1_n2_replay.json` (77 of 77).

Consequence: **N2's vehicle behaviour is expected to be unchanged.** The
2.0 m/s cap only acts on a degenerate-path cycle whose planner output is *not*
overridden downstream, and no such cycle has been recorded yet.

### Correction

An earlier version of this section said the ego would "creep at up to 2.0 m/s"
and that N2 had to be re-run. That was wrong: it assumed the planner's obstacle
target decided the cycle, when the bridge had already forced an emergency stop.
The obstacle-channel numbers above were never in question; the consequence drawn
from them was. See the correction comment on issue #31.

### Remaining caveat

The camera channel is replayed only to the extent the trace records it. Both
passes therefore isolate the corridor rule; they do not re-derive the
`dropped_detections` count of the original run.
