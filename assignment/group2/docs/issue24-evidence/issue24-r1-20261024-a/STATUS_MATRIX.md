# Issue #24 — Phase A status matrix

Run: `issue24-r1-20261024-a`  
Branch: `fix/issue24-target-lane-observation-contract` from upstream/main `3787198`  
Baseline suite: **1345 passed** (`baseline_pytest.log`); phase C final: **2164 passed** (`phase_c_pytest.log`, exit 0)  
Map precondition: `python examples/webots_demo/tools/check_lane_change_map.py` → **PASS, exit 0**  
Scope rule: this round only reviews and fixes the #24 runtime observation/planner contract. Map policy constants and thresholds are frozen by #23.

Status vocabulary: **SATISFIED** (evidence this round), **IMPLEMENTED / TEST GAP** (mechanism exists, missing required test or live evidence), **DEFECT CONFIRMED** (fix required), **OUT OF SCOPE** (belongs to another issue; recorded, not changed).

## 1. Issue #24 Work items

| # | Work item | Status | Evidence and gaps |
|---|---|---|---|
| W1 | Review world-to-vehicle transforms, left-positive sign, current-pose updates, F/B lane station handling | **SATISFIED** | Builder projects the *current* pose each cycle: `lane_change_observation.py:1196-1205`; `lateral_offset_m = -ego_left_of_target`. Tests: `test_city_target_lane_offset_sign_and_current_pose_update`, `test_world_to_vehicle_transform_matches_left_positive_convention`, `test_offset_approaches_zero_from_each_side_as_ego_moves`, `test_ego_relative_offset_decreases_during_lane_change`. This round's independent oracle (no business imports) reproduced 2,462 qualified rows from three real runs with max |business − lane-normal| = 4.4e-16 m; its negative controls (sign flip, +1 cm, +10 cm) are all detected (`artifacts/offset_frame_check.json`). |
| W2 | Check same-direction adjacency, source localization, target centreline continuity, heading limits, visual/map disagreement | **SATISFIED** | Adjacency `lane_change_observation.py:1174-1184`; source localization `:1281-1283`; station match `:1287-1289`; continuity and 3° bend `:1291-1310`; 3.5 ± 0.3 m spacing `:1311-1319`; 12° heading `:1223-1235`; visual conflict `:1320-1354,1438-1440`. Positive/negative tests: `test_invalid_or_conflicting_lane_geometry_fails_closed`, `test_junction_range_and_curved_road_are_rejected`, `test_active_change_heading_is_checked_against_frozen_trajectory`, `test_pre_execution_heading_still_requires_lane_alignment`, `test_active_change_vision_accepts_either_lane_and_a_merged_band_only`, `test_execution_rejects_a_third_lane_lock`. |
| W3 | Document and test the exact meaning of `gap=None`: clear only when the corresponding coverage and clear flags are valid | **SATISFIED (B4)** | `_clearance_reason` (`src/group2_autonomy/planning/lane_change.py:71-85`) accepts `gap=None, clear=True` regardless of `closing_speed`, and ignores `clear` completely when `gap` is numeric. A numeric gap with `clear=True` is self-contradictory but is treated as a normal finite gap. Non-bool `clear` values are not rejected. The truth table has 784 rows and **146 differ** from the strict semantics (`artifacts/clearance_truth_table.json`). Five synthetic test fixtures also encode the old contradiction and must be migrated with B4 (numeric gap with `clear=True`: `test_issue29_range_obstacles.py:434`, `test_navigation_planner_bridge.py:578,622`, `test_lane_change_test_faults.py:15`; `gap=None` with closing 0.0: `test_lane_change_closed_loop_model.py:192`); no builder path or real trace row has these shapes. Contract text at `docs/lane_change_data_contract.md:130` says "coverage and clear are both true", which the code does not fully enforce for contradictions. Fix: B4. |
| W4 | Verify freshness at construction, bridge gating, and `BasicPlanner`, including an active manoeuvre | **SATISFIED (B5)** | Builder: pose validity/skew `lane_change_observation.py:1185-1194`, truth age `:1379-1385`, `observed_at = min(state, packet)` `:1387`. Bridge: `navigation_planner_bridge.py:407` uses the planning clock; test `test_lane_change_gate_uses_planning_time_not_camera_time` covers stale and future. Planner: `lane_change.py:97-114,190-196`; active hold `basic_planner.py:810-818`; test `test_executing_change_holds_fixed_world_path_on_evidence_loss_and_recovers` and `test_stale_or_wrong_evidence_holds_then_correct_evidence_recovers`. **Gaps:** no test for `planning_timestamp_invalid`; no complete stale/future/missing/non-finite matrix for all four sites. H1 shows the pose-skew guard is a tautology in production (see `freshness_chain.md`); no production clock change is justified. Tests: B5. |
| W5 | Examine centre-to-centre gap and straight-road trajectory limits in the real scene | **SATISFIED (B6)** | Gap is centre-to-centre along the lane (`lane_change_observation.py:725`). At the 15 m floor the bumper gap is **10.62 m** in front and behind a Prius (ego front 3.6775, ego rear 0.8775, Prius front 3.50, rear 0.70; `tools/generate_issue22_city_matrix.py:40-47`). Real B-right run: authorized at 38.00 m centre gap. The 15 m floor is **rechecked every execution cycle**: at 10.01 s fg=15.0025 m with brake 0.8; at 10.02 s it first reports `front_gap_below_minimum` (fg=14.9701 m), enters HOLD and commands brake 1.0, with offset −0.0168 m; the vehicle then coasts to fg=14.4891 m at 10.23 s completion, a further **0.481 m** reduction under full braking. Straight-road: max **trajectory-relative** heading error (`ego_heading_error_rad`) 2.16° in the three acceptance runs, while the worst **lane-tangent** heading error in A3 is 13.15°; arrival residual ≤ 4.2 mm (normal speed) and 5.4 cm at the #29 8 m/s approach (`artifacts/real_scene_metrics.json`). Numbers must be written into the contract: B6. |

## 2. Acceptance criteria

| # | Criterion | Status | Evidence and gaps |
|---|---|---|---|
| A1 | Invalid, stale, conflicting, or mismatched observations fail closed | **SATISFIED (B3/B4/B5/C-1)** | Builder truth/registry/pose/geometry/identity all return denials (`lane_change_observation.py:1081-1440`); bridge identity gate `navigation_planner_bridge.py:167-264`; planner timestamp/sign/geometry `lane_change.py:190-239`; active HOLD `basic_planner.py:796-866`. The single confirmed fail-open case is the W3 clearance contradiction. After B4 this criterion is met by the unit truth table plus a replay of the three real traces. |
| A2 | Offset shrinks correctly as the vehicle approaches the target lane in both directions | **SATISFIED (C-1)** | Four complete phase-C executions, one per quadrant: F_right −3.5001 → +0.0051; F_left +3.4999 → +0.0025; B_left +3.5001 → −0.0042; B_right −3.4999 → −0.0010. All four pass analyzer check 2 (start 3.2–3.8 m, end ≤0.35 m, correct sign, no >5 mm increase; one-sided arrival without a zero crossing is accepted). Run dirs: `issue24-r1-20261024-c1/<case>/`; analyzer JSON in each. |
| A3 | Unit tests and Webots trajectories support the documented contract | **SATISFIED (B2/B6/C-0/C-1)** | `docs/lane_change_data_contract.md:128` says the offset is "signed in the vehicle frame". The shipped value is the **lane-normal perpendicular distance**: identical to the independent oracle to 4.4e-16 over 2,462 real rows, but up to **5.8 cm** different from the vehicle-frame transverse intercept in the real traces (11.8 cm in the synthetic 14.7° grid). Fix: B2 + B6. |

## 3. Handover from #23 (five recorded items)

| # | Item | Status this round | Disposition |
|---|---|---|---|
| 1 | Two independent lower bounds on the start station (`LANE_CHANGE_NO_GO_M = 20` plus `directed_permission_ranges`) | **OUT OF SCOPE** | Map policy owned by #23/#20. No drift observed on the shipped matrix: F start lower bound 27 m, B 52 m, both above 20 m. Recorded only. |
| 2 | `None` from `directed_permission_ranges` means deny but is undocumented | **OUT OF SCOPE** | Behaviour is fail-closed (`lane_change_map.py:413-446`; filter `navigation_route_planner.py:86-104`). Recommend a doc-only follow-up in the map layer; not changed in #24. |
| 3 | `boundary_record` denies on an ambiguous `(from,to,side)` triple instead of failing the build | **OUT OF SCOPE** | Existing test `test_lane_change_policy_fail_closed.py::test_boundary_record_returns_none_when_the_triple_is_ambiguous`. Recorded; no change. |
| 4 | B-direction start window is only about 7 m wide, so a B scenario placed too early finds no change edge | **VERIFIED** | All selected B cases have the change-edge source waypoint inside the window: `open_lane_B_left`/`open_lane_B_right` source `road_s = 56.46` in `[52.0, 59.0]` (width 7.00 m); `publisher_pause_during_execution_B_left` the same. The ego's initial pose (road_s 71.31) is upstream and enters the window during the approach, which is the designed scenario. `artifacts/start_window.json`. |
| 5 | Runtime observation and bridge modules were not reviewed in #23 | **ADDRESSED THIS ROUND** | `lane_change_observation.py`, `navigation_planner_bridge.py`, `planning/lane_change.py`, `basic_planner.py` reviewed in A2–A6; defects and test gaps above. |

## 4. Hypothesis adjudication (planning-session H1–H9)

| # | Hypothesis | Verdict | Basis |
|---|---|---|---|
| H1 | Pose freshness check is a no-op; old GPS/state cannot be detected | **PARTIALLY CONFIRMED** | The guard is a tautology in the controller (`now_s = state.timestamp`), but the adapter stamps every state from `driver.getTime()` each cycle, so a normal cycle cannot carry stale state. State frozen + truth advancing is caught as `truth_snapshot_stale`; both frozen is undetectable. No production change (B1 not triggered); tests and residual limitation recorded. |
| H2 | Offset reference frame differs from the documentation | **CONFIRMED** | Code and oracle agree to 4.4e-16 on 2,462 rows; vehicle-frame definition differs by up to 5.8 cm real / 11.8 cm synthetic. Doc line 128 is wrong. Fix: B2/B6 (keep lane-normal). |
| H3 | 0.0 on denial paths is misleading | **FIXED (B3)** | `lane_change_observation.py:940`; idle sign check `lane_change.py:202-224` runs before geometry, so a denial such as `truth_snapshot_stale` is reported as `observation_lateral_sign_invalid`. Safety is preserved by `lane_geometry_valid=False`; the active path already maps back to `evidence_status` (`basic_planner.py:814-818`). Fix: B3. |
| H4 | Clearance truth table is incomplete | **FIXED (B4)** | 146/784 rows differ from strict semantics; contradictions accepted. Fix: B4. |
| H5 | Cross-cycle observation caching can feed stale observations | **REFUTED** | Cache is cleared before every cycle (`group2_demo.py:1644-1646`), rebuilt by the factory (`:1479-1562`), and the factory return value is what planning consumes. No cross-cycle reuse. Full lifecycle in `ANALYSIS_A.md` §A5. |
| H6 | Centre-to-centre gap overstates bumper clearance | **CONFIRMED (documented only)** | 15 m centre → 10.62 m bumper. The floor **is** rechecked every execution cycle: B-right at 10.02 s reported `front_gap_below_minimum` at 14.9701 m, entered HOLD with brake 1.0 and offset −0.0168 m, then coasted to 14.4891 m at completion (a further 0.481 m, not a missing check). Record in B6; changing the threshold is out of scope. |
| H7 | Straight-road plan can leave a lateral residual | **QUANTIFIED, acceptable** | During execution max **trajectory-relative** heading error (`ego_heading_error_rad`) is 2.16° in the three runs; the worst **lane-tangent** heading error is 13.15° (A3 worst row, `open_lane_B_left` t=13.60 s). These are different definitions and both are correct. Arrival residual ≤ 4.2 mm; plan() lane-normal residual bound at the 12° start limit is 3.5·(1−cos 12°) = 7.7 cm, inside the 0.5 m target-match and 1.5 m completion tolerances. Record both definitions in B6. |
| H8 | B-direction start window can make a scenario look like a safety denial | **VERIFIED / AVOIDED** | See handover item 4 and `artifacts/start_window.json`. |
| H9 | Offset sometimes grows during execution | **EXPLAINED** | Every growth step is a post-arrival overshoot after the sign has crossed zero: 1 step in `normal_F_left` (1.3 mm), 3 in `open_lane_B_left` (1.3–1.4 mm), none in `front_and_rear_far_B_right`; the #29 `approach-8mps` run has 16 steps totalling 5.4 cm at 8 m/s. Heading changes smoothly (≈0.07°/step normal, ≈0.13–0.16°/step at 8 m/s); no reverse motion. Within the 1.5 m arrival and 0.35 m sign tolerances. |

### Out-of-scope observation recorded for #20

The B-right run brakes at 1.0 while the ego is already at offset −0.0168 m (essentially the target lane centre) because a registered vehicle sits 15 m ahead in the target lane. The stop itself is the intended clearance rule; the **arrival-phase following-distance / braking policy** (whether to abort or continue at that lateral progress) is outside #24 and is recorded as an issue-#20 follow-up candidate.

## 4b. Phase B completion

| Item | Result |
|---|---|
| B1 | Contract clock table and sensor-time residual limitation added; no production code change. |
| B2 | Lane-normal formula documented in the contract, `TargetLaneObservation` and `_lane_change_target_matches_observation`; no numerical change. |
| B3 | Denial default is NaN; diagnostics/trace serialise it as null; planner checks geometry before offset/sign. **0 pre-existing assertions changed**; 4 new tests. |
| B4 | Strict 784-row clearance table, 146 legacy differences, 5 fixtures migrated. R3 replay: 63 files, 32,352 authorized rows, 64,704 side rows, **0 changed**. |
| B5 | 4 sites × 4 freshness failures with explicit reason codes, planning-timestamp/max-age cases, and 5 active identity replacement cases. |
| B6 | Contract and observation docs updated; R1/R2 corrected; API pages unaffected. |
| C-0 | Independent analyzer + 6 tests + 197-row fixture; N1 raw-column check (0 inconsistent) and N2 reason-code wording folded into the same append commit. |

Phase C verification: **2164 passed** (`phase_c_pytest.log`; pytest exit 0), ruff clean,
map check PASS/exit 0. Full details in `ANALYSIS_B.md`.

## 4c. Phase C — Webots acceptance

Run-id `issue24-r1-20261024-c1`; log in
`docs/issue24-evidence/issue24-r1-20261024-c1/RUN_LOG.md`.

| Case | verifier | analyzer 1–5 | key result |
|---|---|---|---|
| `open_lane_F_right` | PASS | 1–5 PASS | −3.5001 → +0.0051, missing quadrant closed |
| `open_lane_F_left` | PASS | 1–5 PASS | +3.4999 → +0.0025 |
| `open_lane_B_left` | PASS | 1–5 PASS | +3.5001 → −0.0042; source road_s 56.4571 |
| `open_lane_B_right` | PASS | 1–5 PASS | −3.4999 → −0.0010; source road_s 56.4571 |
| `publisher_pause_before_edge_execution_F` | PASS | 3,5 PASS | 0 authorized rows in [1.8,2.4); first denial 2.01 s; recovery 2.41 s |
| `publisher_pause_during_execution_B_left` | PASS | 3,5 PASS | HOLD 10.17–10.69 s on the same identity; recovery 10.70 s |

All `runtime.ini` files were restored after every run and no Webots process
remained. No threshold, business logic, verifier or map constant was changed.

## 5. Phase B backlog confirmed by this review

| Task | Trigger | Owner action |
|---|---|---|
| B2 | H2 | Keep lane-normal; fix contract text and the two comments; state the formula and the 7.7 cm plan residual. |
| B3 | H3 | Stop emitting a "reached" 0.0 on denial paths; handle the trace serializer (`allow_nan=False` at `group2_demo.py:1726`) and any consumer of `lateral_offset_m`. |
| B4 | H4 | Tighten `_clearance_reason`; add `{side}_clearance_inconsistent`; parameterized truth table + negative control against the old implementation. |
| B5 | W4 test gaps | Four-site stale/future/missing/non-finite tests; identity replacement tests; world→vehicle and convergence tests already exist. |
| B6 | W5/A3 | Contract documents: offset formula, gap=None meaning, clock table, centre-gap numbers, straight-road bound, B start window. |
| B1 | H1 | **Not triggered.** No production clock change; record residual limitation. |
## 4d. Phase D — acceptance re-statement (2026-10-24)

The A1/A2/A3 rows above were written before phase D re-checked them. The
statements below supersede them; the originals are kept for the record.

Run: `issue24-r1-20261024-d1` (offline re-analysis) and
`issue24-r1-20261024-d` (evidence map).

| # | Criterion | Phase D status | Evidence and remaining limits |
|---|---|---|---|
| A1 | Invalid, stale, conflicting, or mismatched observations fail closed | **Satisfied per condition, not globally** | Twelve contract conditions are mapped to their production rejection site and to a direct assertion or an explicit gap in `../issue24-r1-20261024-d/D5_FAIL_CLOSED_MATRIX.md`. The six Webots runs add end-to-end evidence for truth-age denial and authorised-row freshness/clearance consistency only. The state-skew guard is tautological in the live controller (`group2_demo.py:1534` passes `now_s = state.timestamp`); `lane_geometry_valid` is not traced; TTC < 3 s has no run-time acceptance evidence. |
| A2 | Offset shrinks correctly as the vehicle approaches the target lane in both directions | **Satisfied** | Four open-lane runs, one per quadrant, analyzer checks 1-2 PASS, reproduced byte-identically at `fd2b470` (`../issue24-r1-20261024-d1/D1_SUMMARY.md`). The criterion is coarse: start window 3.2-3.8 m, end <= 0.35 m, no > 5 mm growth step. |
| A3 | Unit tests and Webots trajectories support the documented contract | **Satisfied as an evidence map, not uniformly** | 2164 + 4 analyzer tests; six Webots runs; the mapping in D5 shows which conditions each layer actually covers. "Supported" is per row, not a blanket claim. |
| — | Case 5 null semantics | **Accepted by the phase-E planning review (E-A)**; literal condition still unmet | Original "fault window is all null" is not met literally (39 finite / 21 null / 0 zeros). The pre/post-projection semantic adjustment is accepted; it is not a maintainer merge approval and does not make the literal condition true. See `../issue24-r1-20261024-d/D3_CASE5_NULL_SEMANTICS.md`. |
| — | Case 6 "0 planner progress" | **Narrowed** | Not a measurable counter; the supported claim is frozen plan + zero commanded speed + 0.0839 m braking slide + same-identity recovery, no completion. See `../issue24-r1-20261024-d/D4_CASE6_PROGRESS.md`. |

Phase-C exit codes and the phase-C JSON now have a stated relationship: the
codes belong to the analyzer version that ran, and replaying each version
reproduces them exactly. The phase-C `*.analyzer.log` files are post-fix
regenerations and are not run-time output.
