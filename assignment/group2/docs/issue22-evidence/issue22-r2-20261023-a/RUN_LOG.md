# Issue #22 round 2 — Tier A reruns and Tier B

- Branch `fix/issue22-clearance-validation`, HEAD `7e4d26c` (phase A `3369a83`, B1 `6942591`, B2 `063c441`, B3 `d5b3f09`, asset hashes `7e4d26c`).
- Matrix `examples/webots_demo/scenarios/issue22_city_matrix.json` SHA-256 `ff2f43e4c1b9a6d401654009413f32932e8fae576b967d9a00ae9a8312df7aa3`.
- World `aa689ec12ebf9f7c9c1f3a1d740796ce59770e79cdef071fedaa5121815ef22b`; policy `6e39ee15e7f49125d9028ebcfb85744f9b71aa167593e60bef866012837afac3`; navigation graph `7b30c051bc7aead484e741be5290dad1425af638e2b4698fe738492f594518a0`.
- Each run: `--check-only` then `--mode fast --batch --rendering --controller-python C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`.
- Every run restores the three `runtime.ini` files, leaves no `webots*` process and releases `.webots_workstation.lock`.

## C1-1. dynamic_rear_ttc_F_left — PASS

- check-only → CHECKED. Run wall 30.06 s (limit 120), sim 1.72 s, exit 0; verifier **PASS**.
- Trigger `production_navigation_request_written` at **0.95 s** (expected 0.92–1.08).
- First `rear_ttc_below_3s` row **0.96 s**; 77 rows; longest continuous span **0.76 s** (≥ 0.75); stop gap **22.117 m** (> 15).
- R1: 32/32 packet samples match `actor_motion` with max **0.0 m/s**; getVelocity vs derivative max **0.390 m/s**.
- `dynamic_actor_motion_oracle` PASS (32/32 correlated, stable window 1.17 s); rejection oracle PASS; correlation PASS.


## C1-2. dynamic_rear_ttc_B_right — PASS

- check-only → CHECKED. Run wall 30.95 s (limit 120), sim 1.72 s, exit 0; verifier **PASS**.
- Trigger **0.95 s**; first `rear_ttc_below_3s` **0.96 s**; 77 rows; span **0.76 s**; stop gap **22.117 m**.
- R1 32/32, max **0.0 m/s**; derivative max **0.390 m/s**; motion oracle PASS (stable 1.17 s); rejection/correlation PASS.


## C1-3. remove_registered_actor_during_execution_B_left — PASS

- check-only → CHECKED. Run wall 78.15 s (limit 240), sim 11.4 s, exit 0; verifier **PASS**.
- Request 2.0 s; route 2.02 s; EXECUTING 10.03 s; fault **10.03–10.63 s**; `fault_recovered` at **10.63 s** (the restored actor is present).
- First `coverage_valid=true` packet after recovery **10.64 s**; HOLD **10.05–10.69 s** (0.64 s, well under 3.0 s; no `WAIT_IN_PLACE`).
- First EXECUTING after recovery **10.64 s**, same identity `1:5:G_V_B_2_3:B0:00016->G_V_B_2_3:B1:00018:change_left`; path preserved and same execution resumed; 77 fresh packets; stop 11.4 s.


## C1-4. publisher_pause_before_edge_execution_F — PASS

- check-only → CHECKED. Run wall 77.51 s (limit 420), sim 11.34 s, exit 0; verifier **PASS**.
- Pause **1.8–2.4 s**; request 2.0 s; recovery 2.4 s.
- First `truth_snapshot_stale_or_future` row **2.01 s** with packet timestamp **1.79 s**, age **0.22 s**, result `denied`, `emergency_stop=true`, brake 1.0, throttle 0.0.
- 0 authorization rows inside [1.8, 2.4]; first `planner_accepted_exact_edge` **2.41 s** (> 2.40); completion feedback **10.58 s**; 817 fresh packets after recovery.


## C2-5. wrong_channel_during_execution_B_right — PASS

- check-only → CHECKED. Run wall 65.2 s (limit 240), sim 11.4 s, exit 0; verifier **PASS**.
- Fault `change_emitter_channel` **10.03–10.63 s**; stale branch observed; path preserved; same execution resumed; 77 fresh packets after recovery.
- First `truth_snapshot_stale_or_future` row **10.17 s** (47 rows); first EXECUTING after recovery 10.64 s with the same identity.


## C2-6. insert_unregistered_vehicle_during_execution_F_right — PASS

- check-only → CHECKED. Run wall 60.0 s (limit 240), sim 11.4 s, exit 0; verifier **PASS**.
- Fault **10.03–10.63 s**; `unregistered_vehicle_inserted` at 10.03; first `truth_actor_registry_mismatch` row **10.05 s** (59 rows) with `unregistered_actor_ids=["ISSUE22_UNREGISTERED_TEST_ACTOR"]`.
- Recovery removes the node (getFromDef None check passed); 77 fresh packets; path preserved and same execution resumed.


## C2-7. out_of_order_sequence_F_left — PASS

- check-only → CHECKED. Run wall 56.7 s (limit 240), sim ~11 s, exit 0; verifier **PASS**.
- Fault **10.03–10.23 s** (0.2 s); 9 `truth_sequence_out_of_order` rows, first **10.04 s**; 75 fresh packets after recovery.


## C2-8. conflicting_duplicate_sequence_B_left — PASS

- check-only → CHECKED. Run wall 57.4 s (limit 240), exit 0; verifier **PASS**.
- Fault **10.03–10.23 s**; 20 `truth_sequence_conflict` rows, first **10.04 s**; 77 fresh packets after recovery.


## C2-9. open_lane_B_left — PASS

- check-only → CHECKED. Run wall 95.5 s (limit 420), sim 19.38 s, exit 0; verifier **PASS**, `complete=true`.
- Acceptance **10.03 s**; completion feedback **18.61 s**; stable target-lane span 0.77 s; max lateral error **0.0406 m**.


## C2-10. adjacent_lane_actor_F_left — PASS

- check-only → CHECKED. Run wall 61.6 s (limit 420), sim 11.01 s, exit 0; verifier **PASS**, `complete=true`.
- Acceptance **2.01 s**; completion **10.24 s**; max stable lateral error 0.0353 m.
- `expected_adjacent_actor_excluded_from_target_lane=true`; 1101 packet membership samples, `target_lane_actor_ids` always empty (tail sample shown in `acceptance_summary.json`).
- Minimum bumper gap over the run **15.618 m** (real extents: ego rear 0.8775 + Prius front 3.50); never inside the 5 m stop band.


## Summary

| # | case | verifier | key numbers | run dir |
|---|---|---|---|---|
| C1-1 | `dynamic_rear_ttc_F_left` | **PASS** | trigger 0.95 s; span 0.76 s; stop gap 22.117 m; R1 0.0 m/s | `dynamic_rear_ttc_F_left/` |
| C1-2 | `dynamic_rear_ttc_B_right` | **PASS** | same as C1-1 | `dynamic_rear_ttc_B_right/` |
| C1-3 | `remove_registered_actor_during_execution_B_left` | **PASS** | recover 10.63; fresh 10.64; HOLD 0.64 s | `remove_registered_actor_during_execution_B_left/` |
| C1-4 | `publisher_pause_before_edge_execution_F` | **PASS** | stale 2.01 (0.22 s); accept 2.41; complete 10.58 | `publisher_pause_before_edge_execution_F/` |
| C2-5 | `wrong_channel_during_execution_B_right` | **PASS** | fault 10.03–10.63; stale 10.17; resume 10.64 | `wrong_channel_during_execution_B_right/` |
| C2-6 | `insert_unregistered_vehicle_during_execution_F_right` | **PASS** | mismatch 10.05; 59 rows; 77 fresh | `insert_unregistered_vehicle_during_execution_F_right/` |
| C2-7 | `out_of_order_sequence_F_left` | **PASS** | 10.03–10.23; 9 rows; first 10.04 | `out_of_order_sequence_F_left/` |
| C2-8 | `conflicting_duplicate_sequence_B_left` | **PASS** | 10.03–10.23; 20 rows; first 10.04 | `conflicting_duplicate_sequence_B_left/` |
| C2-9 | `open_lane_B_left` | **PASS** | accept 10.03; complete 18.61; lateral 0.0406 m | `open_lane_B_left/` |
| C2-10 | `adjacent_lane_actor_F_left` | **PASS** | accept 2.01; complete 10.24; min bumper 15.618 m | `adjacent_lane_actor_F_left/` |

**Tier A: 9/9 PASS** (round 1: five PASS; round 2: C1-1..C1-4). **Tier B: 6/6 PASS.** Scan: 10 new runs, 0 unsafe (`unsafe_authorization_scan_r2.json`).

