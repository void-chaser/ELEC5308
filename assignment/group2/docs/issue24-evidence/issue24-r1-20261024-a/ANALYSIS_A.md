# Issue #24 Phase A — analysis (A2–A7)

Run: `issue24-r1-20261024-a`  
All scripts: `scripts/`; all machine-readable results: `artifacts/`.  
Re-run everything with the bundled interpreter:

```powershell
$py='C:\Users\ziyan\miniconda3\envs\elec5308\python.exe'
& $py docs/issue24-evidence/issue24-r1-20261024-a/scripts/a2_freshness.py
& $py docs/issue24-evidence/issue24-r1-20261024-a/scripts/a3_offset_check.py
& $py docs/issue24-evidence/issue24-r1-20261024-a/scripts/a4_clearance_table.py
& $py docs/issue24-evidence/issue24-r1-20261024-a/scripts/a6_real_scene_metrics.py
& $py docs/issue24-evidence/issue24-r1-20261024-a/scripts/a7_start_window.py
```

## A2 — freshness chain (H1)

Deliverable: `freshness_chain.md` and `artifacts/freshness_chain.json`.

- The builder's pose-skew guard (`lane_change_observation.py:1193`) is a tautology in production: the controller passes `now_s = state.timestamp` (`group2_demo.py:1534`).
- The state itself is fresh: `adapter.py:577` stamps `timestamp = driver.getTime()` in the same call that reads GPS/gyro/IMU, once per cycle (`demo_pipeline.py:93`).
- Six offline cases: state frozen + truth advancing is rejected as `truth_snapshot_stale` after 0.02 s; state + truth frozen is accepted indefinitely; a stale state with a real-time `now_s` is rejected as `vehicle_pose_stale`. All 6/6 and 5/5 planner cases matched the pre-declared expectation.
- Residual limitation: no sensor-acquisition timestamp in `VehicleState`, so a device freeze while simulation time advances is undetectable. This is a device fault mode, not normal-cycle behaviour, and B1 is **not** triggered.

## A3 — offset reference frame (H2)

Deliverables: `scripts/offset_oracle.py` (independent; no business imports), `scripts/a3_offset_check.py`, `artifacts/offset_frame_check.json`.

Definitions compared:

- **Lane-normal** (shipped): perpendicular signed distance from the ego to the target centreline, positive when the target is to the ego's left. `lateral_offset_m = -ego_left_of_target` (`lane_change_observation.py:1205`).
- **Vehicle-frame transverse intercept** (the contract's words): signed left-positive `y` where the target centreline crosses the ego's transverse axis; equals `d / cos(Δheading)`.

Synthetic grid (F/B × left/right × heading error {0, ±5, ±12, ±14.7}° × progress {0,25,50,75,100}%):

- max |business − lane-normal| = **0.000e+00 m**
- max |business − vehicle-frame| = **0.1184 m** at F/left, 14.7°, 100% progress (offset 3.5 m)
- the analytic gap `3.5 / cos(14.7°) − 3.5 = 0.1184 m` matches exactly.

Real traces (2,462 qualified execution rows):

| Run | rows | max abs business − lane-normal | max abs business − vehicle-frame |
|---|---:|---:|---:|
| `normal_F_left` (r3) | 780 | 4.44e-16 m | 0.0577 m |
| `front_and_rear_far_B_right` (r3) | 823 | 4.44e-16 m | 0.0573 m |
| `open_lane_B_left` (r2) | 859 | 4.44e-16 m | 0.0580 m |

Worst real row: `open_lane_B_left` t=13.60 s, offset 2.1521 m, vehicle-frame 2.2100 m, **lane-tangent heading error** (ego heading − target lane tangent) 13.15°. This is not the same quantity as `ego_heading_error_rad` (relative to the frozen trajectory's expected heading), whose execution maximum is 2.16° in H7; both numbers are correct and are named separately from here on.

Negative control (the oracle is independent — it imports only `math`): tampering the business offset by negating the sign gives a 7.0002 m maximum difference; +1 cm gives 0.0100 m; +10 cm gives 0.1000 m. All three are detected well above the 1e-6 m comparator threshold, so the 4.4e-16 agreement is a real match, not a comparator that cannot fail.

Conclusion: the code is lane-normal; `docs/lane_change_data_contract.md:128` is wrong. Keeping lane-normal is safe for `plan()`: with the 12° start limit, the lateral residual from placing `d` along the start heading is `d·(1−cos 12°) = 7.7 cm` for d=3.5 m (not the 0.73 m longitudinal component), well inside the 0.5 m target-match and 1.5 m completion tolerances. B2 will fix text/comments only; no numerical change to the planner.

## A4 — clearance truth table (H3/H4)

Deliverable: `artifacts/clearance_truth_table.json` (784 rows).

Current semantics (`lane_change.py:71-85`):

1. `coverage is not True` → `coverage_invalid` (strict identity, so `1` is rejected);
2. `gap is None` → clear iff `clear is True`; `closing_speed` is ignored;
3. numeric gap → `clear` is ignored entirely; then finite, non-negative, ≥15 m, finite closing, TTC ≥ 3 s.

Proposed semantics (B4):

1. same coverage rule;
2. `clear` must be a strict `bool`;
3. `gap is None` requires `clear is True` **and** `closing is None`;
4. a numeric gap requires `clear is False`;
5. contradictions → new `{side}_clearance_inconsistent`; then the existing floor/closing/TTC checks.

Result: **146 of 784 rows differ**, in six current-result classes: `gap_invalid` (42), `gap_below_minimum` (42), accepted (24), `closing_speed_invalid` (18), `clearance_unproven` (14), `ttc_below_3s` (6).

Builder production check: `_lane_clearance` only emits

- `(gap=None, closing=None, clear=True, coverage=True)` when no actor occupies the lane, or
- `(gap=numeric, closing=numeric, clear=False, coverage=True)` when one does.

Ambiguity or projection failure returns before the observation is built. Three real traces contain only these two shapes (823 numeric-gap rows, 1,639 gap-None/clear rows, 2,839 coverage-invalid rows from denied cycles), so tightening B4 cannot reject a builder-qualified observation.

Test-fixture migration impact (needed for B4): five synthetic observation constructors currently encode the old contradictory semantics and must be made consistent — `tests/unit/test_issue29_range_obstacles.py:434` and `examples/webots_demo/tests/test_navigation_planner_bridge.py:578,622` and `test_lane_change_test_faults.py:15` use numeric gaps with `front_clear=True`/`rear_clear=True`; `test_lane_change_closed_loop_model.py:192` uses `gap=None` with `closing_speed=0.0`. No production builder path and no real trace row has either shape, so the migration changes test fixtures only.

H3: the denial-path default `lateral_offset = 0.0` (`lane_change_observation.py:940`) is visible in traces because the trace writer copies the diagnostics even when `observation_constructed` is false (`group2_demo.py:378,388`). In the idle path the planner's sign check (`lane_change.py:204-224`) returns `observation_lateral_sign_invalid` before `lane_geometry_invalid`, masking the builder reason. Trace serialization uses `json.dumps(..., allow_nan=False)` (`group2_demo.py:1726`), so B3 cannot simply write NaN; it must sanitize the trace field or use a non-float sentinel.

## A5 — observation cache and active rejection path (H5)

Lifecycle in the controller:

1. At the top of every loop iteration, the cache is cleared: `group2_demo.py:1644-1646`.
2. `run_autonomy_step` reads frame/state, runs perception, then calls the factory with this cycle's state (`demo_pipeline.py:90-119`).
3. The factory drains the truth receiver, builds the observation with `now_s=float(state.timestamp)` (`group2_demo.py:1531-1539`), applies the optional test fault, and replaces the cache (`:1552-1556`); it returns the same observation to the pipeline.
4. Planning consumes the **return value**, not the cache (`demo_pipeline.py:125-136`); the cache is only read afterwards for the trace and gate log (`group2_demo.py:1674-1779`).
5. If there is no change edge the factory returns `None` before building (`:1495-1496`); if the factory raises, the pipeline logs and passes `None` (`demo_pipeline.py:120-124`). The cache stays cleared.

Conclusion: no cross-cycle observation reuse. H5 is refuted.

Active rejection path when the change is already executing:

1. Bridge sees `planner_state in (EXECUTING, RETURNING)` (`navigation_planner_bridge.py:410-453`) and calls `_observation_matches_edge(..., active_change=True)`.
2. Any identity/interval/planner denial sets `last_lane_change_gate_reason`, returns False, and the bridge replaces the observation with `None` while passing the denial to `BasicPlanner.plan(observation_denial=...)` (`:454-460`).
3. `BasicPlanner._lane_change_hold_denial` returns that denial (or `observation_missing`), and `_update_lane_change_hold` enters HOLD, brakes, and accumulates recovery samples (`basic_planner.py:796-866`).
4. Recovery needs consecutive fresh, same-identity samples on new camera frames; otherwise the deadline exit chooses `return_to_source`, `complete_under_truth_after_visual_timeout`, or `wait_in_place` (`basic_planner.py:902-918`).

Existing tests: `test_executing_change_holds_fixed_world_path_on_evidence_loss_and_recovers`, `test_stale_or_wrong_evidence_holds_then_correct_evidence_recovers`, `test_route_replacement_does_not_reauthorize_old_active_change`, `test_recovery_with_a_different_identity_never_resumes`, `test_hold_never_replans_or_moves_the_frozen_path`, `test_deadline_before_the_divider_returns_to_the_source_lane`, `test_deadline_beyond_the_divider_completes_on_truth_evidence`, `test_deadline_with_neither_side_safe_waits_in_place`.

Missing tests (B5): the full stale/future/missing/non-finite set at each of the four sites (builder construction, bridge gate, BasicPlanner start, BasicPlanner active HOLD); `planning_timestamp_invalid` has no test at all.

## A6 — real-scene metrics (H6/H7/H9)

Deliverable: `artifacts/real_scene_metrics.json`.

### H6 — centre vs bumper gap

From `tools/generate_issue22_city_matrix.py:40-47`: ego front 3.6775 m, ego rear 0.8775 m (length 4.555 m); Prius front 3.50 m, rear 0.70 m (length 4.20 m).

| Quantity | Value |
|---|---:|
| 15 m centre gap → front bumper gap (Prius ahead) | **10.6225 m** |
| 15 m centre gap → rear bumper gap (Prius behind) | **10.6225 m** |
| B-right authorization row | 38.0014 m centre |
| Minimum centre gap during the B-right execution | 14.5036 m at t=10.22 s (bumper 10.1116 m) |
| Minimum centre gap over all B-right rows | 14.4891 m |

The 15 m floor is rechecked **every execution cycle**, and the trace shows the barrier working. On the B-right run:

| time | front gap | gate result | phase | brake | offset |
|---:|---:|---|---|---:|---:|
| 10.00 | 15.0357 | maintained | ACTIVE | 0.0 | −0.0203 |
| 10.01 | 15.0025 | maintained | ACTIVE | 0.8 | −0.0186 |
| 10.02 | 14.9701 | `front_gap_below_minimum` | HOLD | 1.0 | −0.0168 |
| 10.22 | 14.5036 | `front_gap_below_minimum` | HOLD | 1.0 | +0.0030 |
| 10.23 | 14.4891 | completed | IDLE | 0.0 | +0.0035 |

From the first below-minimum sample (14.9701 m) to completion (14.4891 m) the gap fell a further **0.4810 m** while brake was 1.0; the HOLD lasted 0.20 s and the HOLD-start offset was **−0.0168 m** (already essentially at the target centre). This is coasting during full braking, not a missing execution-time check. Recorded, not changed.

### H7 — execution tracking (three acceptance runs)

| Run | exec rows | start offset | end offset | arrival residual (last 5 mean) | max abs trajectory-relative heading error |
|---|---:|---:|---:|---:|---:|
| `normal_F_left` | 779 | +3.5000 | −0.0023 | +0.0004 | 2.16° |
| `front_and_rear_far_B_right` | 822 | −3.5000 | +0.0030 | +0.0019 | 2.16° |
| `open_lane_B_left` | 858 | +3.5001 | −0.0042 | −0.0016 | 2.14° |

`front_and_rear_far_F_left` and `front_gap_below_15_B_right` have no execution in the r3 evidence (the latter is correctly denied by the gap gate). The only F_right execution anywhere in #22 evidence is 138 rows of `insert_unregistered_vehicle_during_execution_F_right` at −3.50 m, i.e. no completed F_right change. This is the A2 acceptance gap that phase C case 2 must close.

### H9 — offset growth

Growth is defined as `|offset_i| − |offset_{i−1}| > 1 mm` between consecutive EXECUTING rows.

| Run | growth steps | magnitude | interpretation |
|---|---:|---:|---|
| `normal_F_left` | 1 | 1.27 mm | post-arrival overshoot after the sign crossed zero |
| `open_lane_B_left` | 3 | 1.28–1.35 mm | post-arrival overshoot |
| `front_and_rear_far_B_right` | 0 | — | clean convergence |
| `issue29 approach-8mps` (supplementary) | 16 | 2.3–4.3 mm per step, total 5.41 cm | real post-arrival overshoot at 8 m/s, not jitter |

In every case the heading changes smoothly and monotonically (≈0.07°/step at normal speed, ≈0.13–0.16°/step at 8 m/s), the offset has already changed sign, and the magnitude stays far inside the 1.5 m completion and 0.35 m sign tolerances. H9 is explained: a small physical overshoot past the target centreline at arrival, not a sign error or trace noise. No threshold change is proposed.

## A7 — B-direction start window (H8)

Deliverable: `artifacts/start_window.json`.

| Case | dir/side | change source waypoint road_s | start window | width | waypoint in window | ego initial road_s |
|---|---|---|---:|---:|---|---:|
| `open_lane_F_left` | F/left | 47.54 | [27.0, 59.0] | 32.00 | yes | 32.69 |
| `open_lane_F_right` | F/right | 47.54 | [27.0, 59.0] | 32.00 | yes | 32.69 |
| `open_lane_B_left` | B/left | 56.46 | [52.0, 59.0] | 7.00 | yes | 71.31 |
| `open_lane_B_right` | B/right | 56.46 | [52.0, 59.0] | 7.00 | yes | 71.31 |
| `publisher_pause_before_edge_execution_F` | F/left | 47.54 | [27.0, 59.0] | 32.00 | yes | 44.54 |
| `publisher_pause_during_execution_B_left` | B/left | 56.46 | [52.0, 59.0] | 7.00 | yes | 71.31 |

All selected change edges are inside their directed start window, so a "no available change edge" result would be a scenario fault. The B ego starts upstream of the window by design and drives into it; the builder denies `outside_permitted_road_s_range` until the ego is within 5.5 m of the source, which is the intended wait.

## Artifact index

| File | Content |
|---|---|
| `artifacts/freshness_chain.json` | six builder cases, five planner cases, clock table |
| `artifacts/offset_frame_check.json` | 140 grid rows + 2,462 real rows, per-run diffs, negative controls |
| `artifacts/clearance_truth_table.json` | 784-row table, 146 differences, trace combination counts |
| `artifacts/real_scene_metrics.json` | execution stats, gap conversion, H9 growth rows, all-run scan |
| `artifacts/start_window.json` | six selected matrix cases against the directed start window |
| `baseline_pytest.log` | 1345 passed baseline |
