# D5 — fail-closed evidence map

The claim this file replaces: *"six analyzer PASS results, therefore every
invalid, stale, conflicting or mismatched observation fails closed."*

That inference is not valid. The analyzer is an independent **trace checker**
for four specific things; it is not a safety oracle, and it does not read every
contract field. This file maps each contract condition to the place that
actually rejects it, to the test that pins the rejection, and to what the
verifier, the Webots runs and the analyzer do and do not cover.

## 0. Reading the coverage column

| mark | meaning |
|---|---|
| **direct** | a test asserts the denial reason (or the exact rejection) for this condition |
| **partial** | the condition is constrained indirectly, or only for a subset of rows |
| **not covered** | nothing in that layer exercises this condition |

Assertion citations are from the code as committed at `fd2b470`. Every row
below was read, not inferred from a test name.

## 1. The matrix

Columns: production rejection site · unit/offline test · verifier · Webots run ·
analyzer · residual limit.

### 1. Non-finite or unset `lateral_offset_m`

* **production**: builder defaults to `nan` and serialises `null`
  (`lane_change_observation.py:940,1054`); planner rejects non-finite offset at
  `lane_change.py:224-225` (`observation_lateral_offset_invalid`), **after** the
  geometry check.
* **unit**: direct —
  `test_geometry_denial_precedes_offset_validity_and_sign` asserts
  `observation_lateral_offset_invalid` for a NaN offset with valid geometry, and
  asserts geometry wins when both fail;
  `test_denied_observation_offset_is_nan_and_trace_serialises_null` asserts the
  builder's NaN, the diagnostics `None`, the trace `None`, and that
  `json.dumps(..., allow_nan=False)` succeeds.
* **verifier**: not covered (no offset field is read).
* **Webots**: partial — 0 rows with `offset == 0.0` across 9,778 trace rows; 0
  authorised rows with a null offset.
* **analyzer**: partial — check 3 fails an authorised row with a null offset;
  check 5 fails a pre-projection denial that carries an offset.
* **residual**: JSON cannot carry NaN, so "non-finite" is only observable as
  `null` in the trace.

### 2. Invalid target-lane geometry

* **production**: `lane_change.py:222-223` (`lane_geometry_invalid`). The builder
  sets it from pose validity, source-lane localisation, lane continuity, heading
  limits and visual/map conflict (`lane_change_observation.py:1185-1235,1320-1354`).
* **unit**: direct — `test_invalid_or_conflicting_lane_geometry_fails_closed`
  asserts `vehicle_pose_invalid`, `vehicle_pose_stale`,
  `vehicle_not_localized_in_source_lane` and `visual_map_conflict`, each with
  `lane_geometry_valid == False`;
  `test_junction_range_and_curved_road_are_rejected` asserts
  `lane_change_planner_requires_local_straight`.
* **verifier**: not covered.
* **Webots**: **not covered as a measurement** — the trace does not record
  `lane_geometry_valid` at all (the key is absent from the 119-field row, so
  `.get()` returns `None` on every row, authorised or not). That an authorised
  row passed the geometry gate is an argument from the gate order in
  `lane_change.py:222-223`, not a field anyone can check after the run.
* **analyzer**: partial — check 1 fails rows whose `to_lane_id` cannot be
  projected, so a missing/degenerate lane is caught indirectly.
* **residual**: the analyzer re-derives geometry from the map; it cannot see the
  builder's visual-conflict decision, and the trace gives it no validity flag to
  compare against.

### 3. Observation timestamp missing / stale / future / non-finite

* **production**: `lane_change.py:117-134` via `_timestamp_reason`
  (`observation_timestamp_invalid`, `planning_timestamp_invalid`,
  `observation_from_future`, `observation_stale`), called first in
  `denial_reason` (`:212-216`).
* **unit**: direct —
  `test_basic_planner_start_rejects_each_freshness_failure[stale|future|missing|non_finite]`
  and
  `test_basic_planner_active_hold_rejects_each_freshness_failure[...]` each
  assert the exact reason string, plus `test_planning_timestamp_must_be_finite`
  (NaN/inf planning clock) and `test_unusable_age_budget_fails_closed`
  (negative/NaN age budget).
* **verifier**: partial — the two fault cases require the expected gate branch
  `truth_snapshot_stale_or_future` to appear; it does not sweep the four modes.
* **Webots**: direct for one mode — case 5 and case 6 are a stale/future truth
  denial end to end (`final_gate_reason = observation_timestamp_invalid`).
* **analyzer**: partial — check 3 bounds `observation_age_s` and
  `packet_age_s` to `[-0.02, 0.15]`, but only for authorised rows.
* **residual**: denied rows are not age-checked by the analyzer.

### 4. Truth timestamp anomaly

* **production**: `lane_change_observation.py:1383-1389`
  (`truth_timestamp_invalid`, `truth_snapshot_stale`); the packet parser
  returns `truth_snapshot_stale_or_future` (`:164`), which the builder
  forwards when `coverage_valid` is false (`:1362-1364`).
* **unit**: direct —
  `test_truth_packet_schema_freshness_registry_and_receiver_fail_closed` asserts
  a future packet and a stale packet both yield `coverage_valid == False`, and
  that a stale packet read through the Webots receiver is invalid;
  `test_rear_vehicle_blocking_ttc_and_missing_stale_truth_reject` asserts
  `truth_snapshot_stale` and that coverage flags go false.
* **verifier**: partial — the expected branch must be observed in the two fault
  cases.
* **Webots**: direct for the stale/future direction (case 5, case 6).
* **analyzer**: partial — `packet_age_s` on authorised rows only.
* **residual**: a truth clock that freezes **with** the vehicle clock is not
  detectable (see row 5).

### 5. State (ego) time skew

* **production**: `lane_change_observation.py:1197-1198` with
  `MAX_STATE_SKEW_S = 0.05` (`vehicle_pose_stale`).
* **unit**: direct **only with an independent clock** —
  `test_pose_skew_guard_uses_the_independent_now_argument` passes
  `now_s = state.timestamp + 0.2` and asserts `vehicle_pose_stale`.
* **verifier / Webots / analyzer**: not covered.
* **three things that must not be conflated**:
  1. the check function **can** reject a stale state when it is given an
     independent `now_s` — proven by the unit test above;
  2. the live controller currently passes `now_s = float(state.timestamp)`
     (`group2_demo.py:1534`), so the measured skew is identically zero and the
     guard cannot fire — this is a **runtime wiring / clock-capability**
     limitation, not merely a missing test;
  3. the truth-age check compares a truth packet against the vehicle clock; it
     is **not** an independent measurement of the sensor sampling age, so it
     cannot stand in for (2).
* **residual, and the important one**: a frozen `VehicleState` while the truth
  advances is caught by the truth-age check; both frozen is undetectable. This
  row is the weakest guarantee in the table, and it is tracked as a production
  clock follow-up (§5, type C).

### 6. Edge / target-lane identity mismatch

* **production**: builder `route_edge_or_permission_identity_mismatch`
  (`lane_change_observation.py:1141-1166`); planner `observation_lane_pair_invalid`
  (`lane_change.py:217-221`); bridge `active_lane_change_identity_unknown`
  (`navigation_planner_bridge.py:430-435`); planner HOLD
  `observation_identity_mismatch` (`basic_planner.py:826-829`), and recovery
  requires the same identity with a new camera frame (`:850-866`).
* **unit**: direct —
  `test_invalid_or_conflicting_lane_geometry_fails_closed` (wrong `to_lane_id`
  yields an identity/permission denial),
  `test_same_lane_pair_at_a_different_map_edge_cannot_reuse_position_evidence`,
  and
  `test_recovery_with_a_different_identity_never_resumes` (a foreign identity
  never accumulates recovery samples: `lane_change_recovery_count == 0`, phase
  stays `HOLD`).
* **verifier**: direct for the fault case — `same_execution_resumed_after_recovery`
  compares the post-recovery identity with the pre-fault identity;
  `pre_fault_identity` is taken from the first `EXECUTING` row.
* **Webots**: direct — case 6 resumes the same identity
  (`same_execution_resumed_after_recovery: true`).
* **analyzer**: **not covered** (it never reads identity fields).
* **residual**: none identified for the tested paths.

### 7. Coverage missing

* **production**: packet parser `truth_coverage_incomplete`
  (`lane_change_observation.py:203`); builder returns it when
  `snapshot.coverage_valid` is false (`:1362`); planner
  `{side}_coverage_invalid` (`lane_change.py:85-86`).
* **unit**: direct —
  `test_rear_vehicle_blocking_ttc_and_missing_stale_truth_reject` (`truth_coverage_incomplete`,
  `rear_coverage_valid == False`),
  `test_full_truth_coverage_has_no_lidar_range_or_occlusion_gap`, and
  `test_invalid_truth_coverage_never_drives_in_any_branch` (six cycles of
  invalid coverage: `target_speed_mps == 0.0`, `emergency_stop`, frozen path
  unchanged, phase `HOLD`/`WAIT_IN_PLACE`).
* **verifier**: partial — `coverage_valid` is used to filter
  `fresh_complete_packets_after_recovery`, but that filter is not gating for the
  six cases.
* **Webots**: indirect — 0 authorised rows with `coverage_valid != true`
  (analyzer check 3 asserts this on every authorised row).
* **analyzer**: direct for authorised rows (check 3).
* **residual**: denied rows are not coverage-checked by the analyzer.

### 8. `clear` / finite-gap contradiction

* **production**: `_clearance_reason` (`lane_change.py:75-105`): strict bool
  `clear`, `gap=None` only with `clear=True` and `closing=None`, numeric gap
  only with `clear=False`; contradictions return `{side}_clearance_inconsistent`
  **before** the 15 m / closing / TTC checks.
* **unit**: direct —
  `test_clearance_truth_table_entry` (parametrised over the 784-row table),
  `test_legacy_implementation_differs_on_exactly_the_146_contract_rows`,
  `test_side_prefix_is_applied_to_every_reason`.
* **verifier**: partial — the traffic oracle cross-checks `(status, gap,
  closing)` against an independent geometry model, but only gates scenarios whose
  outcome is `deny`; none of the six issue-#24 cases is a `deny` scenario.
* **Webots**: partial — analyzer check 4 passes on every authorised row of all
  six traces.
* **analyzer**: direct — `_raw_status_reason` implements the same rule.
* **residual**: the analyzer implements the rule again; agreement between two
  implementations is evidence of consistency, not of correctness against the
  physical scene.

### 9. Gap below 15 m

* **production**: `lane_change.py:99-100` (`{side}_gap_below_minimum`).
* **unit**: direct, **including the boundary** — the parametrised truth table
  in `tests/unit/test_lane_change_clearance_contract.py` runs
  `GAPS = [None, nan, -1, 0, 14.99, 15, 30]` and asserts the production
  `_clearance_reason` equals an independently written `_expected` for all 784
  combinations, so `gap = 14.99` (reject) and `gap = 15` (pass the floor) are
  both pinned. The module-level test
  `test_clearance_exactly_15m_passes_gap_floor_and_14m_rejects` is the
  coarser builder+planner variant and uses 15.5 / 14.0.
* **verifier**: partial — gating only for `deny` outcomes.
* **Webots**: direct for one case — B-right reported `front_gap_below_minimum` at
  14.9701 m and entered HOLD (STATUS_MATRIX W5/H6), i.e. the floor is rechecked
  during execution, not only at request time.
* **analyzer**: direct — check 4 rejects an authorised row with a numeric gap
  below 15 m.
* **residual**: no Webots scenario exercises the exact 15.0 m boundary; the
  boundary evidence is unit-level. Centre-to-centre gap is 10.62 m bumper gap at
  the 15 m floor (documented, unchanged).

### 10. TTC below 3 s

* **production**: `lane_change.py:101-104` (`{side}_ttc_below_3s`), only when
  closing speed is positive.
* **unit**: direct —
  `test_gap_over_15m_with_2s_ttc_independently_denies_front_and_rear` builds a
  20 m gap with a 2 s TTC and asserts `front_ttc_below_3s` / `rear_ttc_below_3s`
  while the builder itself accepts the observation (so the TTC rule is isolated,
  not masked by an earlier denial). The truth table also pins the **boundary**:
  `gap = 15` with `closing = 5` is exactly 3.0 s and passes, while
  `closing = 20` (0.75 s) returns `{side}_ttc_below_3s`.
* **verifier**: partial — `rear_ttc_below_3s` is gated only for a `deny`
  scenario with that expected branch; none of the six cases is one.
* **Webots**: **not covered for the six acceptance cases** — no authorised row
  in them violates TTC, because a violation would have been denied.
* **analyzer**: **not covered** — it reads `{side}_ttc_status` but never
  `{side}_ttc_s`, so it cannot detect a row that was authorised with TTC < 3 s.
* **residual**: this is the clearest gap between "analyzer PASS" and "the TTC
  contract holds in the acceptance runs". The rule itself is protected by the
  production check and the unit boundary rows above; what is missing is an
  independent *post-hoc* check of the acceptance traces. Per the phase-E
  decision E-C this gap does **not** block closure; it is listed as a tooling
  follow-up in §5.

### 11. HOLD after the evidence becomes invalid during execution

* **production**: `basic_planner.py:803-873` (`_lane_change_hold_denial`,
  `_update_lane_change_hold`): a denial reason enters HOLD, commands brake, and
  only a fresh-frame count of safe samples with the same identity exits it.
* **unit**: direct —
  `test_observation_loss_holds_then_resumes_the_same_frozen_path`
  (`lane_change_phase == "HOLD"`, `emergency_stop`, `target_speed_mps == 0.0`,
  frozen path unchanged, then resumption),
  `test_basic_planner_active_hold_rejects_each_freshness_failure`,
  `test_invalid_truth_coverage_never_drives_in_any_branch`.
* **verifier**: direct for pause faults — the fault oracle requires the expected
  denial branch **and** a row in the fault window with `emergency_stop`,
  `brake > 0` and `|throttle| < 1e-6` (`verify_issue22_scenario.py:854-858`).
* **Webots**: direct — case 6 HOLD is 53 rows of `target_speed 0`, `brake 1.0`,
  `emergency_stop true`, 0 authorised rows.
* **analyzer**: partial — it checks the authorised rows around the hold but does
  not assert that a HOLD occurred.
* **residual**: the verifier requires braking, not the `HOLD` phase or a zero
  *target speed*.

### 12. Recovery on the same identity

* **production**: `basic_planner.py:826-829` (identity must match),
  `:850-866` (recovery needs `lane_change_recovery_cycles` consecutive safe
  samples, each from a new camera frame).
* **unit**: direct —
  `test_observation_loss_holds_then_resumes_the_same_frozen_path` (resumes after
  the required count, same frozen path),
  `test_recovery_with_a_different_identity_never_resumes` (foreign identity never
  resumes).
* **verifier**: direct — `same_execution_resumed_after_recovery` also requires
  the post-recovery frozen-path hash to be one of the pre-fault hashes
  (`verify_issue22_scenario.py:886-903`).
* **Webots**: direct — case 6: one path hash, `path_preserved_during_fault: true`,
  `same_execution_resumed_after_recovery: true`.
* **analyzer**: **not covered**.
* **residual**: recovery is proven up to the first ACTIVE row; completion after
  recovery is not (see `D4_CASE6_PROGRESS.md`).

## 2. Coverage summary

| condition | production | unit/offline | verifier | Webots | analyzer |
|---|---|---|---|---|---|
| 1 non-finite / unset offset | yes | direct | — | partial | partial |
| 2 invalid target-lane geometry | yes | direct | — | **not covered** (flag not traced) | partial |
| 3 observation timestamp | yes | direct | partial | direct (stale/future) | partial |
| 4 truth timestamp | yes | direct | partial | direct (stale/future) | partial |
| 5 state time skew | yes (tautological in production) | direct (with an independent clock) | — | — | — |
| 6 edge / lane identity | yes | direct | direct | direct | **not covered** |
| 7 coverage missing | yes | direct | partial | indirect | direct (authorised only) |
| 8 clear / finite contradiction | yes | direct | partial | partial | direct |
| 9 gap < 15 m | yes | direct, incl. 14.99 / 15 boundary | partial | direct (one case) | direct |
| 10 TTC < 3 s | yes | direct, incl. 3 s boundary (15/5) and 15/20 | partial (deny only) | **not covered** | **not covered** |
| 11 HOLD after invalidation | yes | direct | direct (brake, not phase) | direct | partial |
| 12 same identity recovery | yes | direct | direct | direct | **not covered** |

## 3. The three acceptance conclusions, rewritten

**A1 — "invalid, stale, conflicting or mismatched observations fail closed."**
Supported for the twelve conditions above at the production layer, with a
direct unit assertion for each except condition 5, whose guard is tautological
in the live controller (`now_s = state.timestamp`). The six Webots runs add
end-to-end evidence for exactly two conditions: truth-age denial (5, 6) and
authorised-row freshness/clearance consistency (3, 4, 7, 8 on the 764-845
authorised rows of each open-lane run). They add **no** end-to-end evidence for state skew, target-lane
geometry validity (the flag is not in the trace), identity mismatch before
execution, gap/TTC denials, or contradiction handling. The six
analyzer PASS results support only the subset the analyzer implements
(conditions 1, 3, 4, 7, 8, 9, and partially 11); they say nothing about
conditions 2, 5, 6, 10, 12.

**A2 — "the offset shrinks correctly as the vehicle approaches the target lane in
both directions."**
Supported by the four open-lane runs, one per quadrant, each passing analyzer
checks 1 and 2 (independent reprojection to 4.4e-16 m; start within [3.2, 3.8];
end within 0.35 m; no >5 mm growth step; one-sided arrival accepted). The
criterion is coarse by design: it bounds the approach, it does not prove the
controller tracked a continuous trajectory.

**A3 — "unit tests and Webots trajectories support the documented contract."**
Supported per condition, not uniformly: the table above is the evidence map.
The contract text is supported where a row says "direct"; the analyzer's
coverage is narrower than the contract, and two conditions (TTC < 3 s, state
skew) have no run-time acceptance evidence at all.

## 4. Follow-up ownership, and what does not block closure

Three different kinds of follow-up, with different risk. They must not be
bundled into one "later" bucket:

| type | examples here | can it change production vehicle behaviour? | status |
|---|---|---|---|
| **A. analysis tooling** | analyzer check for TTC < 3 s; analyzer identity / recovery check | No. It only re-reads recorded traces. | optional; **not** a closure precondition (phase-E decision E-C) |
| **B. test enhancement** | a Webots scenario sitting exactly on the 15.0 m boundary; extra assertions at a specific layer | No. It adds evidence, not behaviour. | optional; **not** a closure precondition |
| **C. production clock capability** | an independent sensor-acquisition time on `VehicleState`; separating sampling time / state-generation time / planning "now"; changing the `now_s` wiring | **Yes.** It can change what the planner rejects. | needs its own design and acceptance; recorded as an issue-#20 follow-up: https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/20#issuecomment-6378768665 |

Two consequences:

* The analyzer's missing coverage (TTC, identity, same-identity recovery) is
  type A. It stays marked "not covered" here; it is **not** a production defect
  and it does **not** block this round. The converse also holds: an analyzer
  PASS is not evidence that those properties hold.
* The state-skew row is **not** merely a missing test, so it cannot be closed by
  adding one. Type C changes behaviour and must be designed separately.

**Boundary statement for state / sensor freshness.** #24 supports the freshness
checks defined under the established simulation state and observation clock
contract. It does **not** guarantee independent detection of stale sensor
samples. Independent sampling time and the production clock wiring are managed
as an explicit follow-up (type C) and are not claimed here.

**Boundary statement for case 6.** The interrupted during-execution pause does
not reach completion and is not required to (phase-E decision E-B); see
`D4_CASE6_PROGRESS.md`.
