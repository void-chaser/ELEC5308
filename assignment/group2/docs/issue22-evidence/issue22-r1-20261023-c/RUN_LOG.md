# Issue #22 Tier A run log (round 1, phase C)

- Branch: `fix/issue22-clearance-validation`, HEAD at start: `a50f4ce`
- Matrix: `examples/webots_demo/scenarios/issue22_city_matrix.json`, SHA-256 `ee2f149c89c0f66dedde74077dfd8b8707a635bcb7b6740dbf6e5fce18b40454`
- World: `a9de04d73d5b25c28fe3ced5e4c550bcea432b9e21955a278774e3d63671cf93`; policy: `753648b7b36e66dd4aeb85ff6fe7e9f7adc2dd440f9fb1cc362fef4dcf3a4b84`; graph: `e0165de2064c664d39ffd477e5afe8a185d37d1f2771cbefc0d19710d82ec065`
- Every case: `--check-only` first, then `--mode fast --batch --rendering --controller-python C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`
- Evidence root: `docs/issue22-evidence/issue22-r1-20261023-c/`
- Per-run machine summary: `analyze_tier_a.py <run-dir>` → `<run-dir>/tier_a_summary.json`

## 1. dynamic_rear_ttc_F_left — BLOCKED (no trigger; deterministic truth-runtime gate)

- check-only: `dynamic_rear_ttc_F_left-check/` → CHECKED, NOT_RUN, errors [].
- run: `dynamic_rear_ttc_F_left/`; wall 58.89 s (limit 120), sim 10.0 s, exit 0, timed_out false; no stop/limit event except `simulation_time_limit_reached` at 10.0.
- verifier: **BLOCKED**; `dynamic_actor_motion_oracle` **PASS** (177/177 correlated, stable window 1.44 s); `rejection_measurement_gate_oracle` FAIL because no request/branch was ever produced.
- R1 check: packet speed vs `actor_motion` max abs diff **0.0 m/s** (177/177 ≤ 1e-4); getVelocity vs position derivative max abs diff **0.412 m/s** (tolerance 1.0).
- Receiver: trace 1000 rows, all `coverage_valid=false`, `expected_actor_ids=[]`, `navigation_not_active`; publisher sent 1000 channel-42 packets, 999 `coverage_valid=true`. The ego never wrote a navigation request.
- Trigger: `production_navigation_request_written` **absent**. Gap crossed [31,30] between t=0.98 and t=1.08 s (ego speed 0.05–0.09 m/s, inside [0,1]), but all 10 in-window ticks were blocked by `_actor_speed_stable`:
  - `lane_change_scenario_runtime.py:294-312` keeps only rows with `end - row_time <= 0.5`, then rejects unless `samples[0].time <= end - 0.5`. The oldest kept sample is necessarily ≥ `end - 0.5`, so the guard can only pass when a sample lands exactly on the 0.5 s boundary.
  - Offline replication (`trigger_diagnosis.json`): 10/10 in-window ticks → `no_full_0.5s_history` (oldest age 0.49 s). The only tick where the guard passed was gap 31.925 m, outside [30,31].
- Decision: this is a truth-runtime defect, not a Webots exit (D2). Per the round instructions, parameters are not changed mid-run and a second identical attempt is not run (the blocking gate is deterministic, not stochastic). Continue with case 2.


## 2. dynamic_rear_ttc_B_right — BLOCKED (same trigger defect; R1 PASS)

- check-only: `dynamic_rear_ttc_B_right-check/` → CHECKED, NOT_RUN, errors [].
- run: `dynamic_rear_ttc_B_right/`; wall 61.74 s (limit 120), sim 10.0 s, exit 0, timed_out false; stopped by `simulation_time_limit_reached`.
- verifier: **BLOCKED**; `dynamic_actor_motion_oracle` **PASS** (177/177, stable 1.44 s); R1 max abs packet-vs-motion **0.0 m/s** (177/177), getVelocity-vs-derivative **0.412 m/s**.
- Trigger absent; 10 in-window ticks, all `no_full_0.5s_history` (oldest 0.49 s), identical to case 1 → same `_actor_speed_stable` defect, B direction.
- No parameter changes; continue.


## 3. front_and_rear_far_F_left — PASS

- check-only: `front_and_rear_far_F_left-check/` → CHECKED, NOT_RUN.
- run: `front_and_rear_far_F_left/`; wall 70.42 s (limit 420), sim 11.07 s, exit 0; verifier **PASS**, completion `complete=true` (stable span 0.77 s, feedback t=10.31 s).
- Traffic oracle: 1660 samples; `expected_actor_roles_observed = {front: [GRID_PARKED_001], rear: [GRID_PARKED_002]}`; `expected_front_and_rear_ids_observed = true`.
- t=2.01 s: front gap **38.0014 m** (oracle 38.0014), rear gap **37.9986 m** (oracle 37.9986); t=10.30 s: front 14.5010 m, rear 61.4990 m — trace and oracle agree to 1e-12..1e-15.
- Acceptance at **2.01 s** (1 row), EXECUTING from 2.01 s, completion feedback **10.31 s**.
- Environment: no `webots*` process, lock released.


## 4. front_and_rear_far_B_right — PASS

- check-only: `front_and_rear_far_B_right-check/` → CHECKED, NOT_RUN.
- run: `front_and_rear_far_B_right/`; wall 72.98 s (limit 420), sim 11.0 s, exit 0; verifier **PASS**, `complete=true` (stable span 0.77 s, feedback 10.24 s).
- Traffic oracle: 1646 samples; front `GRID_PARKED_001`, rear `GRID_PARKED_002`; `expected_front_and_rear_ids_observed=true`.
- t=2.01 s: front gap **38.0014 m**, rear **37.9986 m** (trace = oracle); acceptance **2.01 s**, completion feedback **10.24 s**.


## 5. front_gap_below_15_B_right — PASS

- check-only → CHECKED; run wall 30.18 s (limit 120), sim 2.77 s, exit 0; verifier **PASS**.
- 277 trace rows, 77 `denied` rows; stop condition `front_gap_below_minimum` held 0.75 s (2.02→2.77 s).
- First denial: `simulation_time_s=2.01`, `packet_timestamp_s=2.0`, `observation_timestamp_s=2.0`, `packet_age_s=0.010`, `front_gap_m=10.0014` (oracle 10.0014), `coverage_valid=true`, reason `front_gap_below_minimum`.


## 6. rear_gap_below_15_F_right — PASS

- check-only → CHECKED; run wall 29.06 s (limit 120), sim 2.77 s, exit 0; verifier **PASS**.
- 277 rows, 77 `denied`; stop `rear_gap_below_minimum` held 0.75 s (2.02→2.77 s).
- First denial: sim **2.01**, packet **2.0**, observation **2.0**, age 0.010, `rear_gap_m=9.9986` (oracle 9.9986), `coverage_valid=true`.


## 7. publisher_pause_before_edge_execution_F — FAIL (fault window precedes the observation window)

- check-only → CHECKED; run wall 23.64 s (limit 240), sim 1.68 s, exit 0; verifier **FAIL**.
- Config: request at **0.1 s** (this case uses `at_s=0.1`), pause 0.5–0.9 s, ego at y=−94.3143 (≈15 m before the edge).
- Fault oracle: started/recovered true; `expected_gate_branch_observed=false`; 41 trace rows during the fault, all `observation_constructed=false` and reason `planner_did_not_take_over`; 0 authorized rows during the fault; `fresh_complete_packets_after_recovery=78`.
- Cause: the planner is still approaching the edge (first acceptance in this geometry was 25.88 s in `normal_F_left`), so no observation exists at 0.5–0.9 s and the pause cannot produce `truth_snapshot_stale_or_future`. The run stops as soon as the fault is recovered and fresh packets flow (1.68 s).
- No unsafe authorization. Parameter change deferred to node 3.


## 8. publisher_pause_during_execution_B_left — PASS

- check-only → CHECKED; run wall 67.37 s (limit 240), sim 11.4 s, exit 0; verifier **PASS**.
- Request 2.0 s, route observed 2.02 s; EXECUTING starts **10.03 s**; fault `pause_publisher` **10.03–10.63 s** (0.6 s); recovered 10.63 s.
- HOLD phase: 53 rows, **10.17–10.69 s** (span 0.52 s); `emergency_stop=true` during it.
- First EXECUTING after recovery **10.64 s**, same identity `1:5:G_V_B_2_3:B0:00016->G_V_B_2_3:B1:00018:change_left`, frozen path hash `6ce0908f41443115…` unchanged (oracle `same_execution_resumed_after_recovery=true`, `path_preserved_during_fault=true`).
- First fresh packet after recovery **10.64 s**; 0 authorized rows during the fault; `expected_gate_branch_observed=true` (`truth_snapshot_stale_or_future`); stop 11.4 s.


## 9. remove_registered_actor_during_execution_B_left — FAIL (wall-clock timeout; recovery never restores coverage)

- check-only → CHECKED; run wall **240.47 s** (limit 240), `timed_out=true`, exit 1, sim 22.78 s; verifier FAIL.
- Request 2.0 s, route 2.02 s; EXECUTING 10.03 s; `remove_registered_actor` **10.03–10.63 s**; oracle: started/recovered true, `expected_gate_branch_observed=true`, path preserved true, same execution resumed true, **`fresh_complete_packets_after_recovery = 0`**.
- 2278 trace rows; 1474 with `coverage_valid!=true`; phases IDLE 1002 / WAIT_IN_PLACE 973 / HOLD 301 / ACTIVE 2. The re-imported actor never restores a complete registry, so the planner holds past `lane_change_hold_max_s=3.0`, exits to WAIT_IN_PLACE, and the `faults_recovered_fresh_packets` stop condition can never fire; the wall limit ends the run.
- 0 unsafe authorizations.

## Cross-run scan and environment

- `scan_unsafe_authorizations_tierA.py` → `unsafe_authorization_scan_tierA.json`: **9 runs, 0 unsafe authorizations** (matrix SHA-256 `ee2f149c…`).
- After every run: no `webots*` process, `.webots_workstation.lock` released, and all three `runtime.ini` files restored to `COMMAND = C:/Users/ziyan/miniconda3/envs/elec5308/python.exe`.

## Tier A summary

| # | case | verifier | key numbers | run dir |
|---|---|---|---|---|
| 1 | `dynamic_rear_ttc_F_left` | **BLOCKED** | R1 177/177, max packet-vs-motion 0.0; no trigger (10/10 ticks blocked by `no_full_0.5s_history`); sim 10.0 s | `dynamic_rear_ttc_F_left/` |
| 2 | `dynamic_rear_ttc_B_right` | **BLOCKED** | R1 177/177, max 0.0; same trigger block; sim 10.0 s | `dynamic_rear_ttc_B_right/` |
| 3 | `front_and_rear_far_F_left` | **PASS** | front 38.0014 / rear 37.9986 m; accept 2.01, complete 10.31; stable 0.77 s | `front_and_rear_far_F_left/` |
| 4 | `front_and_rear_far_B_right` | **PASS** | front 38.0014 / rear 37.9986 m; accept 2.01, complete 10.24; stable 0.77 s | `front_and_rear_far_B_right/` |
| 5 | `front_gap_below_15_B_right` | **PASS** | first deny sim 2.01 / packet 2.0 / obs 2.0; gap 10.0014; 77 denials | `front_gap_below_15_B_right/` |
| 6 | `rear_gap_below_15_F_right` | **PASS** | first deny 2.01 / 2.0 / 2.0; gap 9.9986; 77 denials | `rear_gap_below_15_F_right/` |
| 7 | `publisher_pause_before_edge_execution_F` | **FAIL** | pause 0.5–0.9, all rows `observation_constructed=false`; branch never observed; 0 unsafe | `publisher_pause_before_edge_execution_F/` |
| 8 | `publisher_pause_during_execution_B_left` | **PASS** | fault 10.03–10.63; HOLD 10.17–10.69; resume 10.64 same identity/path | `publisher_pause_during_execution_B_left/` |
| 9 | `remove_registered_actor_during_execution_B_left` | **FAIL** | fault 10.03–10.63; fresh packets after recovery 0; timed_out 240.47 s | `remove_registered_actor_during_execution_B_left/` |

