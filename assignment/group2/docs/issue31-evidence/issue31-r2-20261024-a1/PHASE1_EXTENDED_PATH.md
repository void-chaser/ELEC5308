# Phase 1 — (A) the obstacle envelope only acts on the extended path

## What changed

`src/group2_autonomy/planning/basic_planner.py`

* `_obstacle_overlaps_path_detail` now handles a detection whose forward distance
  is past the end of a real (>= 2 point) path by projecting it onto the same
  tangent extension the range channel uses:
  `slow_distance_m + front_overhang_m` along the last segment's direction. The
  new helper `_project_onto_tangent_extension` does the projection; the caller
  keeps `fail_closed_beyond_path_end` when the helper returns `None`.
* New reason constant `OVERLAP_REASON_PATH_PROJECTION_EXTENDED =
  "path_projection_extended"`, added to the documented `OVERLAP_REASON_*` list at
  the top of the module. It does not start with `fail_closed`, so
  `last_fail_closed_overlap_count` does not count it.
* Unchanged on purpose: `corridor_confirmed` still wins first; missing lateral
  bounds or distance still gives `fail_closed_no_bounds`; a path with fewer than
  two points still uses the PR #37 ego-heading fallback; a detection behind the
  path start still fails closed with `fail_closed_beyond_path_end`; a detection
  past the end of the extension still fails closed with the same reason.
* The extension arithmetic is repeated in the planner instead of imported, for
  the same reason as #37: importing `group2_autonomy.perception` pulls in the
  vision stack. The docstring records that
  `perception.range_obstacles.path_with_tangent_extension` (used with
  `RangeObstacleExtractor.extension_m = slow_distance_m + front_overhang_m`) is
  the other half and must stay identical.

## Tests

New `tests/unit/test_issue31_envelope_extended_path.py` — 27 tests:

| Case | Expectation |
|---|---|
| beyond the end, on the extension, outside the lateral corridor | not an overlap, reason `path_projection_extended`, `_speed_from_obstacles` returns cruise (8.0 m/s), fail-closed count 0 |
| beyond the end, on the extension, inside the corridor | overlap, speed == min(rule value, sqrt(2 a max(0, clearance - stop))) |
| past the extension end | overlap, `fail_closed_beyond_path_end`, fail-closed count 1 |
| no lateral bounds beyond the end | overlap, `fail_closed_no_bounds` |
| behind the path start | overlap, `fail_closed_beyond_path_end` |
| in-path detections (5 distances x 4 lateral intervals) | boolean and speed bit-identical to the pre-change planner loaded with `git show upstream/main:src/group2_autonomy/planning/basic_planner.py` (no hand copy); 20 parametrisations |
| 45 degree final segment | the corridor follows the last tangent: (15 m, lateral 8.5..9.5) overlaps, (15 m, lateral 3.5..4.5) does not |

The pre-change module is executed from the git snapshot at test time. When no
git revision is readable (a depth-1 CI checkout has no `upstream/main`) the
comparison skips with the reason instead of silently passing; locally it runs
and passes.

### Three existing tests changed

`tests/unit/test_issue31_overlap_reason.py` encoded the pre-(A) answer for
detections past the path end. They are not one of the two protected regression
files, and the behaviour change is the point of (A), so they were updated
minimally:

1. `test_a_detection_beyond_the_path_end_is_reported_as_fail_closed` became
   `..._is_reported`: inside the extension it now expects
   `path_projection_extended`; past the extension end it still expects
   `fail_closed_beyond_path_end`.
2. The bit-equality test dropped the `(15.0, (5.0, 6.0))` case: a 15 m detection
   with a path ending at 10 m and lateral bounds 5..6 m is now correctly *not* an
   overlap, which is exactly the new rule.
3. `test_the_envelope_still_applies_to_a_fail_closed_overlap` became
   `..._to_a_beyond_end_overlap` and asserts the new reason; the envelope value
   it checks is unchanged.

## Replay of the round-4 limited cycles

Script: `phase1_extended_path_replay.py` (this directory). Output:
`phase1_extended_path_replay.json`.

* Input trace: `docs/issue29-evidence/issue29-round4-20261023-d1/phase4-normal-F-left-run/webots/ego_trace.jsonl`
  (4500 rows, 41 MB, not committed).
* Method: the same field selection as
  `docs/issue29-evidence/issue29-postmerge-20261023-e1/recheck_round4_limited_cycles.py` — `speed_limit_sources.obstacles_mps < 25`, then
  `speed_limit_sources.obstacle_nearest` (`forward_m`, `lateral_bounds_m`,
  `corridor_confirmed`, `geometry_source`) against `planned_local_path_m`.
* Both planners are the real classes: the old one is loaded from
  `git show upstream/main:src/group2_autonomy/planning/basic_planner.py`, the new
  one is the working tree. Each cycle gets a fresh instance and
  `_speed_from_obstacles` is called with the recorded path as both the planned
  path and the corridor path.
* Validation: the old rule reproduces the recorded `obstacles_mps` in **45 of
  45** cycles (bit-identical), so the replay is faithful before the change is
  compared.

### Summary

| Quantity | Value |
|---|---|
| cycles with `obstacles_mps < 25` | 45 |
| replayable | 45 |
| old rule reproduces the recorded limit | 45 / 45 |
| cycles that recover to 25.0 m/s | **0** |
| still limited | 45, all `fail_closed_beyond_path_end` |
| detections past the extension end | 45 (6.56 m to 11.73 m past it) |
| cycles whose path has 3 points / 1.75-1.82 m length | 5 |
| recorded clearance range | 23.48 m .. 37.73 m |
| recorded lateral bounds range | 4.91 m .. 7.94 m |

### Why nothing recovered

All 45 detections sit 6.56-11.73 m beyond the end of the tangent extension, and
5.0-7.9 m to the left of the ego axis: they are adjacent-lane vehicles about
39 m ahead, not objects on the planned path. The rule specified for (A) keeps
`fail_closed_beyond_path_end` past the end of the extension, so these cycles are
bit-identical before and after. The change is real but narrower than the round-4
symptom: it reclassifies detections between the path end and the end of the
extension, and the 45 recorded cycles are all outside that window. This is
reported rather than worked around — widening the window would contradict the
specified rule.

## Table (45 cycles)

| t (s) | forward (m) | path end (m) | ext. end (m) | lateral bounds (m) | pts | old speed | new speed | new reason |
|---:|---:|---:|---:|---|---:|---:|---:|---|
| 13.05 | 39.56 | 19.32 | 32.99 | 4.91 .. 7.02 | 21 | 12.43 | 12.43 | fail_closed_beyond_path_end |
| 13.06 | 39.56 | 19.29 | 32.97 | 4.91 .. 7.02 | 21 | 12.43 | 12.43 | fail_closed_beyond_path_end |
| 13.07 | 39.56 | 19.27 | 32.94 | 4.91 .. 7.02 | 21 | 12.43 | 12.43 | fail_closed_beyond_path_end |
| 13.08 | 39.56 | 19.24 | 32.92 | 4.91 .. 7.02 | 21 | 12.43 | 12.43 | fail_closed_beyond_path_end |
| 13.09 | 39.56 | 19.22 | 32.90 | 4.91 .. 7.02 | 21 | 12.43 | 12.43 | fail_closed_beyond_path_end |
| 14.10 | 40.89 | 17.92 | 31.60 | 5.22 .. 7.56 | 19 | 12.69 | 12.69 | fail_closed_beyond_path_end |
| 14.11 | 40.89 | 17.91 | 31.59 | 5.22 .. 7.56 | 19 | 12.69 | 12.69 | fail_closed_beyond_path_end |
| 14.12 | 40.89 | 17.90 | 31.58 | 5.22 .. 7.56 | 19 | 12.69 | 12.69 | fail_closed_beyond_path_end |
| 14.13 | 40.89 | 17.89 | 31.57 | 5.22 .. 7.56 | 19 | 12.69 | 12.69 | fail_closed_beyond_path_end |
| 14.14 | 40.89 | 17.88 | 31.56 | 5.22 .. 7.56 | 19 | 12.69 | 12.69 | fail_closed_beyond_path_end |
| 14.15 | 41.36 | 17.87 | 31.55 | 5.30 .. 7.64 | 19 | 12.78 | 12.78 | fail_closed_beyond_path_end |
| 14.16 | 41.36 | 17.86 | 31.54 | 5.30 .. 7.64 | 19 | 12.78 | 12.78 | fail_closed_beyond_path_end |
| 14.17 | 41.36 | 17.85 | 31.53 | 5.30 .. 7.64 | 19 | 12.78 | 12.78 | fail_closed_beyond_path_end |
| 14.18 | 41.36 | 17.84 | 31.52 | 5.30 .. 7.64 | 19 | 12.78 | 12.78 | fail_closed_beyond_path_end |
| 14.19 | 41.36 | 17.83 | 31.51 | 5.30 .. 7.64 | 19 | 12.78 | 12.78 | fail_closed_beyond_path_end |
| 14.20 | 41.41 | 17.82 | 31.50 | 5.31 .. 7.66 | 19 | 12.79 | 12.79 | fail_closed_beyond_path_end |
| 14.21 | 41.41 | 17.81 | 31.49 | 5.31 .. 7.66 | 19 | 12.79 | 12.79 | fail_closed_beyond_path_end |
| 14.22 | 41.41 | 17.80 | 31.48 | 5.31 .. 7.66 | 19 | 12.79 | 12.79 | fail_closed_beyond_path_end |
| 14.23 | 41.41 | 17.79 | 31.47 | 5.31 .. 7.66 | 19 | 12.79 | 12.79 | fail_closed_beyond_path_end |
| 14.24 | 41.41 | 17.78 | 31.46 | 5.31 .. 7.66 | 19 | 12.79 | 12.79 | fail_closed_beyond_path_end |
| 14.30 | 40.66 | 17.71 | 31.39 | 5.17 .. 7.49 | 19 | 12.64 | 12.64 | fail_closed_beyond_path_end |
| 14.31 | 40.66 | 17.70 | 31.38 | 5.17 .. 7.49 | 19 | 12.64 | 12.64 | fail_closed_beyond_path_end |
| 14.32 | 40.66 | 17.69 | 31.37 | 5.17 .. 7.49 | 19 | 12.64 | 12.64 | fail_closed_beyond_path_end |
| 14.33 | 40.66 | 17.68 | 31.35 | 5.17 .. 7.49 | 19 | 12.64 | 12.64 | fail_closed_beyond_path_end |
| 14.34 | 40.66 | 17.66 | 31.34 | 5.17 .. 7.49 | 19 | 12.64 | 12.64 | fail_closed_beyond_path_end |
| 14.50 | 38.75 | 17.44 | 31.12 | 5.01 .. 7.15 | 19 | 12.26 | 12.26 | fail_closed_beyond_path_end |
| 14.51 | 38.75 | 17.43 | 31.11 | 5.01 .. 7.15 | 19 | 12.26 | 12.26 | fail_closed_beyond_path_end |
| 14.52 | 38.75 | 17.41 | 31.09 | 5.01 .. 7.15 | 19 | 12.26 | 12.26 | fail_closed_beyond_path_end |
| 14.53 | 38.75 | 17.40 | 31.07 | 5.01 .. 7.15 | 19 | 12.26 | 12.26 | fail_closed_beyond_path_end |
| 14.54 | 38.75 | 17.38 | 31.06 | 5.01 .. 7.15 | 19 | 12.26 | 12.26 | fail_closed_beyond_path_end |
| 14.55 | 38.84 | 17.36 | 31.04 | 5.02 .. 7.16 | 19 | 12.28 | 12.28 | fail_closed_beyond_path_end |
| 14.56 | 38.84 | 17.35 | 31.03 | 5.02 .. 7.16 | 19 | 12.28 | 12.28 | fail_closed_beyond_path_end |
| 14.57 | 38.84 | 17.33 | 31.01 | 5.02 .. 7.16 | 19 | 12.28 | 12.28 | fail_closed_beyond_path_end |
| 14.58 | 38.84 | 17.31 | 30.99 | 5.02 .. 7.16 | 19 | 12.28 | 12.28 | fail_closed_beyond_path_end |
| 14.59 | 38.84 | 17.30 | 30.97 | 5.02 .. 7.16 | 19 | 12.28 | 12.28 | fail_closed_beyond_path_end |
| 14.85 | 39.71 | 16.79 | 30.47 | 5.19 .. 7.44 | 18 | 12.46 | 12.46 | fail_closed_beyond_path_end |
| 14.86 | 39.71 | 16.77 | 30.45 | 5.19 .. 7.44 | 18 | 12.46 | 12.46 | fail_closed_beyond_path_end |
| 14.87 | 39.71 | 16.75 | 30.42 | 5.19 .. 7.44 | 18 | 12.46 | 12.46 | fail_closed_beyond_path_end |
| 14.88 | 39.71 | 16.73 | 30.40 | 5.19 .. 7.44 | 18 | 12.46 | 12.46 | fail_closed_beyond_path_end |
| 14.89 | 39.71 | 16.70 | 30.38 | 5.19 .. 7.44 | 18 | 12.46 | 12.46 | fail_closed_beyond_path_end |
| 24.90 | 27.16 | 1.82 | 15.50 | 5.26 .. 7.94 | 3 | 9.61 | 9.61 | fail_closed_beyond_path_end |
| 24.91 | 27.16 | 1.80 | 15.48 | 5.26 .. 7.94 | 3 | 9.61 | 9.61 | fail_closed_beyond_path_end |
| 24.92 | 27.16 | 1.78 | 15.46 | 5.26 .. 7.94 | 3 | 9.61 | 9.61 | fail_closed_beyond_path_end |
| 24.93 | 27.16 | 1.76 | 15.44 | 5.26 .. 7.94 | 3 | 9.61 | 9.61 | fail_closed_beyond_path_end |
| 24.94 | 27.16 | 1.75 | 15.42 | 5.26 .. 7.94 | 3 | 9.61 | 9.61 | fail_closed_beyond_path_end |

No Webots run was made for phase 1.
