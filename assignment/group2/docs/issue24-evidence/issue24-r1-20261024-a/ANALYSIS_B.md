# Issue #24 Phase B — analysis and evidence

Run: `issue24-r1-20261024-a`  
Branch: `fix/issue24-target-lane-observation-contract`  
Baseline: 1345 passed → **2164 passed** (pytest exit code 0, captured separately from the PowerShell wrapper)  
Lint: `ruff check --no-cache .` → All checks passed  
Map precondition: `check_lane_change_map.py` → PASS, exit 0

## B1 — freshness clocks (documentation only)

Added `## Freshness clocks` to `docs/lane_change_data_contract.md`: the full
source/consumer table, the fact that the builder's `MAX_STATE_SKEW_S` check is
only meaningful with an independent `now_s`, and the residual limitation that
`VehicleState` has no sensor-acquisition timestamp. No production clock change.
The residual limitation is repeated in the PR description as an issue-#20
follow-up candidate.

## B2 — lane-normal offset (text only)

- `docs/lane_change_data_contract.md` now states the exact formula:
  `d = n·(ego - p)`, `lateral_offset_m = -d`, with `n` the target lane's left
  normal at the nearest projection; positive means the target is left.
- It names the vehicle-frame alternative `d / cos(Δψ_lane)`, the measured
  5.8 cm maximum difference on the traces, and the 7.7 cm bound for 3.5 m at
  the 12° start limit.
- `TargetLaneObservation` (`lane_change.py:18-27`) and
  `_lane_change_target_matches_observation` (`basic_planner.py:733-744`) now
  say the observation is lane-normal, not the vehicle-frame intercept, and
  explain why the `/cos` conversion leaves only that second-order residual
  inside the 0.5 m tolerance. No numerical logic changed.

## B3 — denied observations no longer carry a plausible offset

### Code

- `lane_change_observation.py`: the pre-projection default is `math.nan`
  (was `0.0`); it becomes finite only at the target projection.
- The builder diagnostics write `None` for a non-finite offset.
- `LaneChangePlanner.denial_reason` now checks `lane_geometry_valid` directly
  after the lane-pair check and before offset finiteness/sign. Every other
  check and its order is unchanged. **Scope of that reorder:** a builder
  denial before the truth block has `observation_timestamp_s = None`, so the
  planner's timestamp check still fires first and reports
  `observation_timestamp_invalid`; the geometry-before-offset order only
  changes samples that carry a fresh timestamp but invalid geometry (for
  example `visual_map_conflict`). The authoritative builder cause is always
  the trace's `builder_denial_reason`; the planner reason is not a substitute
  for it.
- The trace writer was already safe: `_lane_change_trace_record` wraps its
  record in `_json_safe`, which maps every non-finite float to `null`
  (`group2_demo.py:143-155,325`), before
  `json.dumps(..., allow_nan=False)` at `:1726`.

### Serialization audit (all `json.dump*` call sites that could see the offset)

| Location | Carries `lateral_offset_m`? | Handling |
|---|---|---|
| `group2_demo.py:1726` trace | yes (field at `:378`) | `_json_safe` → `null`; strict dump cannot throw |
| `group2_demo.py:1794` gate log | no (no offset key) | strict dump unchanged |
| `issue22_startup.py:32` | no | `default=str`, startup records only |
| `lane_change_truth.py:478,488` | no | actor packets, strict dump |
| `lane_change_scenario_runtime.py:164,503` | no | events/motion, strict dump |
| `perf.py:347,412` | no | profiler records |
| `analyze_lane_change_trace.py`, `verify_issue22_scenario.py`, `tools/*` | no | grep finds no `lateral_offset_m` consumer; only scenario `start_offset_m` config |
| `lane_change_observation.py:1051` diagnostics | yes | non-finite → `None` |

Only one serialization point exists, so the "more than three places" stop
condition was not triggered.

### Safety under NaN

- `lane_change.py:206` `_finite_number(NaN)` is false → denial.
- Sign comparisons `NaN <= x` / `NaN >= x` are false, i.e. they could only
  fail to detect a wrong sign, never create an acceptance; they are reached
  only after the finite check, so NaN never reaches them.
- `abs(NaN) <= arrival_sign_tolerance` is false → `arrival_confirmed` false.
- `plan()` (`:311`) is called only after `is_safe`, which denies NaN; a
  standalone caller that skipped `is_safe` would still receive a denial, not a
  path.
- `basic_planner.py:569` stores the offset only after `plan()` returned a path.
- `basic_planner.py:747` has its own `math.isfinite` guard → target mismatch,
  i.e. HOLD.
- `_lane_change_truth_only_target_safe` uses
  `replace(observation, lane_geometry_valid=True)` and calls `is_safe`; it is
  only invoked when `geometry_internally_valid` is true
  (`basic_planner.py:891-899`), which is set after the projection assigned a
  finite offset. Even a hypothetical NaN would be denied by `is_safe`.
- Fault injection only replaces timestamp/identity/boundary fields; it never
  writes the offset.

### Tests and assertion changes

- `test_denied_observation_offset_is_nan_and_trace_serialises_null`
- `test_idle_denial_reports_geometry_before_offset_and_sign`
- `test_pose_skew_guard_uses_the_independent_now_argument`
- `test_geometry_denial_precedes_offset_validity_and_sign`

**Existing assertion changes: none.** The full suite passed without editing a
pre-existing expected value or reason code.

## B4 — strict clearance truth table

`_clearance_reason` now requires strict booleans, `gap=None` only with
`clear=True` and `closing=None`, and a numeric gap only with `clear=False`.
Contradictions return `{side}_clearance_inconsistent` before the original
finite/floor/closing/TTC chain.

- 784-row parameterized test:
  `tests/unit/test_lane_change_clearance_contract.py`.
- Negative control: the copied legacy function differs on exactly **146** rows
  and agrees on **638**; every difference is a
  `{side}_clearance_inconsistent` rejection.
- Fixture migration (5 places, 4 files):
  - `tests/unit/test_issue29_range_obstacles.py:446-447`: gap 40, clear True → False.
  - `examples/webots_demo/tests/test_navigation_planner_bridge.py:584,628`: gap 30, clear True → False.
  - `examples/webots_demo/tests/test_lane_change_test_faults.py:27-28`: gap 30, clear True → False.
  - `examples/webots_demo/tests/test_lane_change_closed_loop_model.py:202`: gap None, closing 0.0 → None.

### R3 replay over all `docs/issue2[1-9]-evidence/**/ego_trace.jsonl`

Artifact: `artifacts/b4_replay_all_traces.json`  
Script: `scripts/b4_replay_all_traces.py`

| Metric | Value |
|---|---:|
| trace files scanned | 63 |
| files with authorized rows | 43 |
| authorized rows (`accepted`/`maintained` or `planner_accepted_exact_edge`) | 32,352 |
| side rows recomputed (front + rear) | 64,704 |
| **changed rows** | **0** |
| rows from older traces without `observation_constructed` (listed, still evaluated) | 640 |
| decode errors | 0 |
| missing/changed rows still unexplained | 0 |

The replay makes **two independent checks**, because deriving `clear` from
`*_ttc_status` would otherwise make the recomputed combination consistent by
construction:

1. **status-derived clearance recomputation** — `derive()` reconstructs
   `(gap, clear, coverage, closing)` from the status and feeds the old/new
   `_clearance_reason`; result: 64,704 side rows, 0 changed.
2. **raw-column consistency** — `raw_status()` reads the original
   `*_ttc_status`, `*_gap_m` and `*_closing_speed_mps` columns directly and
   checks that they agree (clear ⇒ both None; finite ⇒ numeric gap and
   numeric positive closing; no_closing ⇒ numeric gap and numeric zero
   closing; unknown ⇒ gap None). Result: **64,704 rows, 0 inconsistent**.
   The raw authorized-row combinations are exactly three:
   `(clear, None, None)` 56,859; `(finite, numeric, numeric)` 4,625;
   `(no_closing, numeric, numeric)` 3,220.

Both checks are reported in `artifacts/b4_replay_all_traces.json`
(`changed_rows`, `raw_status_inconsistent_rows`, `raw_status_combinations`).
The trace does not store `front_clear`/`front_coverage_valid`; check 1
derives them and records the derivation. Per-file
`(gap, clear, coverage, closing)` distributions are in the same JSON. Older
traces without `observation_constructed` are counted in
`observation_constructed_absent_rows` and are not silently skipped.

## B5 — freshness test matrix

New `tests/unit/test_lane_change_freshness_contract.py`:

| Site | stale | future (>+0.02 s) | missing | non-finite |
|---|---|---|---|---|
| Builder construction | `vehicle_pose_stale` | `truth_snapshot_stale` | `truth_coverage_missing` | `truth_timestamp_invalid` |
| Bridge gate | `observation_stale` | `observation_from_future` | `observation_missing` | `observation_timestamp_invalid` |
| BasicPlanner start | `observation_stale` | `observation_from_future` | `observation_missing` | `observation_timestamp_invalid` |
| BasicPlanner active HOLD | `observation_stale` | `observation_from_future` | `observation_missing` | `observation_timestamp_invalid` |

The builder row lives in `test_lane_change_observation.py` (it needs the real
map fixture); the bridge row in `test_navigation_planner_bridge.py`; the two
BasicPlanner rows in the new file.

Also added:

- `planning_timestamp_invalid` for NaN and infinity.
- `observation_timestamp_invalid` for `max_age_s` negative and NaN.
- Five active-identity replacement cases (route_epoch, edge_key, from_lane_id,
  to_lane_id, boundary_permission_key): the frozen path, active identity and
  EXECUTING state are retained, the phase becomes HOLD, and the path is an
  emergency stop. No other identity is resumed.
- Explicit `vehicle_pose_stale` proof with `now_s != state.timestamp`.

Existing coverage reused (not duplicated):
`test_executing_change_holds_fixed_world_path_on_evidence_loss_and_recovers`,
`test_stale_or_wrong_evidence_holds_then_correct_evidence_recovers`,
`test_lane_change_gate_uses_planning_time_not_camera_time`,
`test_route_replacement_does_not_reauthorize_old_active_change`,
`test_recovery_with_a_different_identity_never_resumes`.

## B6 — documentation

`docs/lane_change_data_contract.md`:

- offset formula and lane-normal/vehicle-frame distinction (B2);
- fresh clock table and residual limitation (B1);
- strict clearance combinations and the new
  `{side}_clearance_inconsistent` reason code (B4);
- 15 m centre gap = 10.6225 m bumper gap; the 10.02 s → 10.23 s B-right
  timeline, 0.481 m further coasting and −0.0168 m HOLD-start offset (R1);
- two named heading errors: lane-tangent (13.15° worst) and
  trajectory-relative (2.16° maximum), plus the 12° / 7.7 cm planning bound
  (R2);
- B start window [52.0, 59.0] (7.00 m) and the source-waypoint rule (H8).

`docs/lane_observation_contract.md` repeats the offset formula, the strict
clearance rule and the planning-clock rule at the perception boundary.

API docs: `scripts/generate_api_docs.py` was run; it produced only pre-existing
drift in `docs/guide/api` unrelated to these changes, which was reverted.
The generator reads public declaration names, not these field comments or the
private planner docstring, so no API page is affected. `mkdocs` is not
installed in this environment, so `mkdocs build --strict` could not be run;
no generated page changed.

## R1/R2 correction locations

- `STATUS_MATRIX.md` W5 and H6 rows; new out-of-scope paragraph for the
  arrival-phase following/braking policy.
- `ANALYSIS_A.md` §A6/H6 timeline and §H7 wording; §A3 now names the 13.15°
  value as lane-tangent and cross-references the 2.16° trajectory-relative
  value.
- Contract docs use the same two names and the corrected execution-time
  recheck wording.

## C-0 — independent trace analyzer

`examples/webots_demo/tools/analyze_issue24_offset_trace.py` implements its own
projection, left-normal sign and lane-tangent heading calculations from the map
JSON; it does not import `lane_change_observation` or any `src/` projection
helper. Per run it reports:

1. offset consistency for every non-null offset (lane-normal, threshold 1e-6 m);
2. execution convergence (start |offset| 3.2–3.8 m, end ≤0.35 m, correct sign
   until the zero crossing when one occurs, ≤5 mm single-step increase before
   the crossing, ≤0.35 m after it), with increase count and maximum step. A
   valid arrival may approach the centre from one side and stop within the
   tolerance without crossing; crossing is not required and `crossed_zero`
   reports which case occurred;
3. authorized-row freshness (observation age and packet age in [−0.02, 0.15],
   coverage true, offset non-null);
4. authorized-row clearance raw-column consistency and numeric gap ≥15 m;
5. null semantics: a pre-projection denial must not carry any offset, and a
   denied row must not carry 0.0. The projection-ran signal is
   `observed_source_road_s_m`; a truth-stale denial after projection may keep
   a finite offset for HOLD classification;
6. lane-tangent heading error, reported only.

`--convergence-mode report` is used for the two fault cases, where convergence
is not expected. Historical B3-era traces fail check 5 by design because their
denial rows carry 0.0.

Tests: `examples/webots_demo/tests/test_analyze_issue24_offset_trace.py`
(8 tests) with fixture
`tests/fixtures/issue24_offset_trace_normal_F_left.jsonl` (197 rows, 131 KB,
derived from the r3 normal_F_left execution segment). Negative controls:
negated offset (checks 1+2), stale authorized age (3), `clear` status with a
numeric gap (4), and a denial row forced to 0.0 (5).

## Test and lint totals

| Item | Baseline | Final |
|---|---:|---:|
| pytest passed | 1345 | **2164** |
| new tests | — | 819 |
| ruff | pass | pass |
| map check | pass | pass |
