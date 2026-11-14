# Issue #31 — Phase 2: why an overlap counted (diagnostics only)

This phase adds a reason to every overlap decision. It changes **no** decision:
the boolean is the same, the order is the same, the stop / hysteresis /
missed-frame rules are untouched, and the envelope still applies to exactly the
same detections. The tests below prove the target speed is bit-identical to the
pre-#31 rule.

## 1. Vocabulary

Module-level constants in `basic_planner.py` (lines 35-44):

| constant | value | meaning |
|---|---|---|
| `OVERLAP_REASON_CORRIDOR_CONFIRMED` | `corridor_confirmed` | the producer already applied the corridor rule over the extended path (the range obstacles do) |
| `OVERLAP_REASON_PATH_PROJECTION` | `path_projection` | this planner projected the detection onto the path — or, for a degenerate path, onto the ego-heading fallback line of phase 1 |
| `OVERLAP_REASON_LANE_FILTER` | `lane_filter` | no planned path this cycle, so the lane-boundary rule (or a producer-supplied hazard subset) decided |
| `OVERLAP_REASON_NO_BOUNDS` | `fail_closed_no_bounds` | no lateral bounds or no distance |
| `OVERLAP_REASON_SHORT_PATH` | `fail_closed_short_path` | degenerate path, and the ego-heading line cannot place the detection (non-finite distance) |
| `OVERLAP_REASON_BEYOND_PATH_END` | `fail_closed_beyond_path_end` | nothing on the path covers that forward distance (past the end, before the start, or beyond the fallback horizon) |
| `FAIL_CLOSED_REASON_PREFIX` | `fail_closed` | prefix, so "how many overlaps were undecidable" is a prefix count |

`fail_closed_short_path` is deliberately narrow. `Detection.__post_init__`
rejects a negative `distance_m`, so "behind the ego" cannot be constructed; a
non-finite distance is the only reachable way for the short-path fallback to be
unable to place a detection. The constant exists so the reason is exhaustive
rather than silently folded into another one.

## 2. Code map

| line | change |
|---|---|
| 1807 | `_obstacle_overlaps_path_detail(detection, path, half_width_m=1.75) -> (bool, reason)` holds the rule, unchanged, and returns the reason next to it |
| 1787-1805 | `_obstacle_overlaps_path` keeps its signature and its `bool` return, delegating to the detail function |
| 1550-1592 | `_speed_from_obstacles` builds `overlapping` as `(detection, reason)` pairs in the same order as before; `distances` is unchanged; `last_fail_closed_overlap_count` counts the `fail_closed*` ones |
| 1614 | `last_obstacle_nearest["overlap_reason"]` |
| 715 | `last_speed_limit_sources["fail_closed_overlap_count"]` |
| 283-284 | the counter is initialised in `__init__` and reset on every cycle |

The demo needs no change: it already writes the whole `speed_limit_sources` dict
and `obstacle_nearest` into the trace row, so both fields appear in the trace
automatically.

## 3. No schema update was needed

`examples/webots_demo/schemas/issue22_scenario.schema.json` is the only JSON
schema in the repository and it validates *scenario* definitions, not trace rows.
Nothing in `examples/webots_demo/tools/` references `speed_limit_sources` or
`obstacle_nearest` (checked with grep over the whole tools directory), and
`analyze_lane_change_trace.py` does not read them, so an added key cannot break a
consumer. No schema file, no analyzer change.

## 4. Tests

New file `tests/unit/test_issue31_overlap_reason.py`, 29 tests, no existing test
edited.

* `test_a_detection_beyond_the_path_end_is_reported_as_fail_closed` — 7
  parametrised cases. For a real 10 m path, a detection past its end returns
  `True` with `overlap_reason == "fail_closed_beyond_path_end"`, and the boolean
  is asserted equal to the pre-#31 reference for every case.
* `test_a_detection_behind_the_path_start_is_also_beyond_the_end` — a path from
  x = 5 to x = 10 with a detection at 2 m: same reason, still an overlap.
* `test_every_reason_is_reported_for_a_real_path` — 4 parametrised cases covering
  `path_projection` (in and out of the corridor) and `fail_closed_no_bounds`
  (missing bounds, missing distance).
* `test_the_corridor_confirmed_flag_is_reported_first`, and
  `test_a_degenerate_path_reports_the_short_path_reason`.
* `test_the_reason_reaches_last_obstacle_nearest`,
  `test_the_fail_closed_count_is_exposed_by_the_planner`,
  `test_the_fail_closed_count_is_zero_for_a_confirmed_overlap`,
  `test_the_camera_channel_without_a_path_reports_lane_filter`.
* `test_the_target_speed_is_bit_identical_to_the_pre_issue31_rule` — 10
  parametrised cycles (distance 0-60 m, in and out of the corridor, with and
  without bounds). Each cycle is scored twice: once by a planner whose overlap
  predicate is `pre_issue31_overlaps_path`, a verbatim copy of the base
  revision's predicate, and once by the new planner. The test asserts the
  booleans match **and** that `_speed_from_obstacles` returns the identical
  float (`==`, not `approx`).
* `test_the_envelope_still_applies_to_a_fail_closed_overlap` — a fail-closed
  overlap at 12 m with `obstacle_envelope_decel_mps2 = 2.5` still produces
  `sqrt(2 * 2.5 * (clearance - 5.0))`, i.e. the reason did not quietly exempt it.

## 5. Results

```
$ python -m ruff check .
All checks passed!

$ python -m pytest -q
2255 passed in 50.41s
```

`2255` is the whole suite (both `tests` and `examples/webots_demo/tests`, per
`[tool.pytest.ini_options] testpaths`). `tests/unit/test_issue29_range_fusion_hardening.py`
and `tests/unit/test_basic_planner.py` are byte-identical to `upstream/main`
(`git diff --stat upstream/main -- <both files>` is empty), so the normal-path
regression is demonstrated by unmodified tests.
