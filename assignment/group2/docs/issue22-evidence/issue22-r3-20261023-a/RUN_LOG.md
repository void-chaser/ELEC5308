# Issue #22 round 3 — final-head re-verification (C1 closure)

- Branch `fix/issue22-clearance-validation`, HEAD `2567d936` (`docs(issue22): drop the clean-up plan from the close-out prompt`; ancestor `52b816c`).
- Matrix `examples/webots_demo/scenarios/issue22_city_matrix.json` SHA-256 `ff2f43e4c1b9a6d401654009413f32932e8fae576b967d9a00ae9a8312df7aa3`.
- World `aa689ec12ebf9f7c9c1f3a1d740796ce59770e79cdef071fedaa5121815ef22b`, policy `6e39ee15e7f49125d9028ebcfb85744f9b71aa167593e60bef866012837afac3`, navigation graph `7b30c051bc7aead484e741be5290dad1425af638e2b4698fe738492f594518a0`.
- Each Issue #22 case: `--check-only` into `<case>-check/`, then
  `--mode fast --batch --rendering --controller-python C:\Users\ziyan\miniconda3\envs\elec5308\python.exe` into `<case>/`.
- Every run recorded head `2567d936` and world `aa689ec1…` in `scenario_manifest.json`.
- Every run restored the three `runtime.ini` files, left no `webots*` process and released `.webots_workstation.lock`.

Process note: the first wrapper invocation aborted before any Webots launch because the wrapper captured
`$LASTEXITCODE` as an array (PowerShell output stream); its check-only output directory was removed and
re-created by the corrected wrapper. No scenario run was produced or discarded. The corrected wrapper is
`run_phase1_batch.ps1`; `phase1_batch_status.json` is its machine summary.

## C1-1. front_and_rear_far_F_left — PASS

- check-only `front_and_rear_far_F_left-check/` → `CHECKED`, `NOT_RUN`, errors [].
- run wall **71.03 s** (limit 420), sim 11.07 s, exit 0, `timed_out=false`; verifier **PASS**.
- First acceptance **2.01 s**; front gap **38.0014 m**, rear gap **37.9986 m** (trace and independent oracle agree).
- Completion feedback **10.30 s**; stable target-lane span **0.77 s**; max stable lateral error **0.0288 m**.
- Traffic oracle 1660 samples; receiver/publisher correlation 830 rows, span 8.29 s, max age 0.010 s.

## C1-2. front_and_rear_far_B_right — PASS

- check-only → `CHECKED`; run wall **74.20 s** (limit 420), sim 11.0 s, exit 0; verifier **PASS**.
- First acceptance **2.01 s**; front **38.0014 m**, rear **37.9986 m**; completion **10.23 s**; stable **0.77 s**; lateral **0.0287 m**.
- Traffic oracle 1646 samples; correlation 823 rows, span 8.22 s.

## C1-3. front_gap_below_15_B_right — PASS

- check-only → `CHECKED`; run wall **31.56 s** (limit 120), sim 2.77 s, exit 0; verifier **PASS**.
- 277 trace rows, **77 denied** rows; stop condition `front_gap_below_minimum` held **0.76 s** (2.01→2.77).
- First denial: sim **2.01 s**, packet **2.0 s**, observation **2.0 s**, age **0.010 s**, `front_gap_m=10.0014`
  (oracle 10.0014), `coverage_valid=true`.

## C1-4. rear_gap_below_15_F_right — PASS

- check-only → `CHECKED`; run wall **29.81 s** (limit 120), sim 2.77 s, exit 0; verifier **PASS**.
- 277 rows, **77 denied**; stop `rear_gap_below_minimum` held **0.76 s**.
- First denial: sim **2.01 s**, packet **2.0 s**, observation **2.0 s**, age **0.010 s**, `rear_gap_m=9.9986`
  (oracle 9.9986), `coverage_valid=true`.

## C1-5. publisher_pause_during_execution_B_left — PASS (#8, same identity recovery)

- check-only → `CHECKED`; run wall **72.46 s** (limit 240), sim 11.4 s, exit 0; verifier **PASS**.
- Request 2.0 s; first acceptance / EXECUTING **10.03 s**; fault `pause-active` **10.03–10.63 s**.
- First stale gate **10.17 s** (`observation_timestamp_invalid`, packet timestamp 10.02 s, age 0.15 s,
  `coverage_valid=false`); HOLD **10.17–10.69 s** (0.52 s). Thirteen `maintained` rows (10.04–10.16 s)
  still use the last fresh packet (age 0.02–0.14 s); from 10.17 s the truth is stale and the gate denies.
  **0 unsafe authorizations** in the fault window.
- Recovery oracle: `recovered=true`, `expected_gate_branch_observed=true`,
  `path_preserved_during_fault=true`, `same_execution_resumed_after_recovery=true`,
  `fresh_complete_packets_after_recovery=77`; active path hash `6ce0908f41443115…` unchanged.

## C2. normal_F_left (#21 adapter, post-#29 regression) — PASS

Command (same as `docs/issue29-evidence/issue29-postmerge-20261023-e1/commands-postmerge.log`):

```powershell
python examples/webots_demo/tools/issue21_runtime_adapter.py --case normal_F_left `
  --output docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left `
  --mode fast --batch --rendering --simulation-time-s 45 --wall-time-s 300
python docs/issue29-evidence/issue29-round4-20261023-d1/phase4_check.py `
  --normal docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left `
  --out docs/issue22-evidence/issue22-r3-20261023-a/normal_F_left_check.json
```

- Runner **FINAL_PASS**, exit 0; wall **239.58 s** / sim 45 s = **0.188×**, `timed_out=false`
  (postmerge was 191.73 s / 0.2347×; slower but inside the 300 s budget, no stop/limit event).
- Analyzer **PASS / PASS / 0** (4500 cycles, `sample_count=4500`).
- `lane_change_completion_oracle.complete=true`; `identity_completion_feedback_time_s=33.67`
  (postmerge 33.67; within ±1 s); stable target-lane samples **1134**, span 11.33 s,
  max lateral error **0.0496 m**.
- Completion window ±1 s: **201 cycles**, `emergency_stop` **0**, HOLD **0**; whole-run HOLD **0**.
- `obstacles_mps == 0` cycles: **0**; dropped detections **335**; skipped fusion cycles **0**;
  `final_gate_result == "completed"` **1** row (t=33.67 s).
- World `aa689ec1…`, head `2567d936`; no unsafe authorizations.

## Cross-run unsafe-authorization scan

`scan_unsafe_authorizations_r3.py` (same definition as the round-2 scanner; adapter trace resolved under
`webots/`) over the six new run directories → `unsafe_authorization_scan_r3.json`.

| scenario | head | verifier | trace rows | authorization rows | unsafe |
|---|---|---|---|---|---|
| `front_and_rear_far_F_left` | 2567d936 | PASS | 1107 | 809 | **0** |
| `front_and_rear_far_B_right` | 2567d936 | PASS | 1100 | 801 | **0** |
| `front_gap_below_15_B_right` | 2567d936 | PASS | 277 | 0 | **0** |
| `rear_gap_below_15_F_right` | 2567d936 | PASS | 277 | 0 | **0** |
| `publisher_pause_during_execution_B_left` | 2567d936 | PASS | 1140 | 85 | **0** |
| `normal_F_left` | 2567d936 | PASS | 4500 | 779 | **0** |

**6 runs scanned, 0 unsafe authorizations** (matrix `ff2f43e4…`).

## Final evidence table — 8 Issue #22 clauses

Scope: only runs whose manifest records the final world `aa689ec12ebf…` are cited — the 10 round-2 runs
(`docs/issue22-evidence/issue22-r2-20261023-a/`) and the 6 round-3 runs above. The nine round-1 runs
(`docs/issue22-evidence/issue22-r1-20261023-c/`) were produced on the old world `a9de04d7…` and are
**historical evidence only**; they are not used for the closure argument.

| 条款 | 结论 | 最终 world 证据 run | 关键数字 |
|---|---|---|---|
| W1 Supervisor/Emitter/Receiver/registry/timestamp/queue/fault behaviour | 已满足 | r2 `remove_registered_actor_during_execution_B_left`, `publisher_pause_before_edge_execution_F`, `wrong_channel_during_execution_B_right`, `insert_unregistered_vehicle_during_execution_F_right`, `out_of_order_sequence_F_left`, `conflicting_duplicate_sequence_B_left`; r3 `publisher_pause_during_execution_B_left` | 7/7 fault cases PASS; pause 10.03–10.63 s, same identity/path, 77 fresh packets |
| W2 target-lane actor ownership and gap signs (F and B) | 已满足 | r3 `front_and_rear_far_F_left`, `front_and_rear_far_B_right`, `front_gap_below_15_B_right`, `rear_gap_below_15_F_right`; r2 `open_lane_B_left`, `adjacent_lane_actor_F_left` | front **38.0014 m** / rear **37.9986 m** in both directions; deny gaps 10.0014 / 9.9986 m |
| W3 registered moving rear vehicle + closing/TTC | 已满足 | r2 `dynamic_rear_ttc_F_left`, `dynamic_rear_ttc_B_right` | trigger 0.95 s; first TTC row 0.96 s; continuous **0.76 s**; stop gap 22.117 m; R1 32/32, max 0.0 m/s |
| W4 simulator truth vs reusable perception separation | 已满足 (static scan) | no run: `src/` scan (0 `controller`/`vehicle`/`supervisor` imports, 0 truth tags); authorization scan covers 16 runs | No recorded authorization used a non-world-truth source; this is not a claim that all 16 runs injected such a source |
| W5 reject missing/stale/incomplete/conflicting coverage | 已满足 | r2 6 fault cases; r3 `publisher_pause_during_execution_B_left`; `unsafe_authorization_scan_r2.json` + `unsafe_authorization_scan_r3.json` | 0 unsafe authorizations during faults; **16 runs, 0 unsafe** |
| A1 real Webots scenarios: clear lane, blocked front, approaching rear, missing actor, stale/missing packet | 已满足 | `open_lane_B_left` (clear), `front_gap_below_15_B_right` (blocked front), `dynamic_rear_ttc_F/B` (approaching rear), `remove_registered_actor_during_execution_B_left` (missing actor), `publisher_pause_during_execution_B_left` (stale packet), `normal_F_left` (adapter clear lane) | 5/5 behaviours PASS on final world |
| A2 gate decisions and measured gaps with original observation times | 已满足 | r3 `front_and_rear_far_F_left`, `front_and_rear_far_B_right`, `front_gap_below_15_B_right`, `rear_gap_below_15_F_right`, `normal_F_left` | first denial 2.01 / 2.0 / 2.0 s; completion 33.67 s with 4500-row trace |
| A3 no synthetic or unverified rear coverage authorizes a lane change | 已满足 | r2 scan (10 runs) + r3 scan (6 runs) | **16 runs, 0 unsafe authorizations** |

Round-2 case numbers (for the cited paths) are in `docs/issue22-evidence/issue22-r2-20261023-a/RUN_LOG.md`;
round-3 numbers are above and in `r3_summary.json`.

## Environment after the six runs

- `Get-Process -Name webots*` count **0**; `.webots_workstation.lock` absent.
- Three `runtime.ini` files restored to `COMMAND = C:/Users/ziyan/miniconda3/envs/elec5308/python.exe`.
- Tracked files unchanged (`git status --porcelain --untracked-files=no` empty); HEAD `2567d936`.
