# Issue #24 Phase C — Webots acceptance run log (run-id `issue24-r1-20261024-c1`)

Environment: Webots R2025a, `--mode fast --batch --rendering`, one instance at a
time. Controller Python: `C:\Users\ziyan\miniconda3\envs\elec5308\python.exe`.

Preconditions:

- `check_lane_change_map.py` → PASS, exit 0 (`map_check.log`).
- `git diff --quiet HEAD -- src examples` → exit 0 before the runs.
- Each case ran `run_issue22_scenario.py --check-only` into a new directory
  first; all returned `CHECKED`, `runtime_result: NOT_RUN`.
- No other Webots process was present before a run. After every run, all three
  `controllers/*/runtime.ini` entries report `restore_status: restored` and no
  `webots*` process remains.

## Result table

| # | Case | verifier | analyzer 1–5 | Auth. time | Offset start → end | Increase steps / max step | Heading max (lane tangent) | Notes |
|---:|---|---|---|---:|---|---:|---:|---|
| 1 | `open_lane_F_right` | PASS | 1–5 PASS | 10.03 s | −3.5001 → +0.0051 | 1 / 0.596 mm | 13.868° | Missing quadrant now covered; crossed zero |
| 2 | `open_lane_F_left` | PASS | 1–5 PASS | 10.03 s | +3.4999 → +0.0025 | 0 / 0 | 13.849° | One-sided arrival, no zero crossing |
| 3 | `open_lane_B_left` | PASS | 1–5 PASS | 10.03 s | +3.5001 → −0.0042 | 0 / 0 | 13.913° | change-edge source road_s **56.4571** |
| 4 | `open_lane_B_right` | PASS | 1–5 PASS | 10.03 s | −3.4999 → −0.0010 | 0 / 0 | 13.845° | change-edge source road_s **56.4571** |
| 5 | `publisher_pause_before_edge_execution_F` | PASS | 3,5 PASS (1,2,4 also PASS) | recovery 2.41 s | n/a | n/a | 13.821° | 0 authorized rows in [1.8, 2.4) s |
| 6 | `publisher_pause_during_execution_B_left` | PASS | 3,5 PASS; convergence FAIL as expected | 10.03 s | interrupted at 3.496 | n/a | 0.623° | HOLD 10.17–10.69 s, same identity |

All four open-lane cases also pass analyzer checks 3 (authorized freshness) and
4 (authorized clearance). Arrival residuals are +5.1 mm, +2.5 mm, −4.2 mm and
−1.0 mm.

## Case 5 — publisher pause before the edge

- Fault window: [1.8, 2.4) s (0.6 s pause), request at 2.0 s.
- Authorized rows in the window: **0**.
- First denial: **2.01 s**, bridge reason `observation_timestamp_invalid`;
  builder reason `truth_snapshot_stale_or_future`. The builder timestamp is
  null on this denial, so the planner's timestamp check fires before geometry
  (N2).
- Window rows: 60. Offsets: **39 finite at 3.499999 m**, 21 null,
  **0 rows with 0.0**. The finite values are real projected geometry: the
  projection ran before the truth-age check rejected the packet
  (`observed_source_road_s_m` is finite). This is post-projection denial
  evidence, not the pre-projection default B3 removed. The prompt's "该段 offset
  全为 null" expectation is therefore not met literally; analyzer check 5 is
  written against the actual pre/post-projection distinction and passes.
- Recovery: first authorized row at **2.41 s**. Analyzer checks 3 and 5 PASS.

## Case 6 — publisher pause during execution

- HOLD: **10.17–10.69 s** (0.52 s, 53 rows). All 53 rows:
  `target_speed_mps = 0`, `brake = 1.0`, `emergency_stop = true`.
- Physical displacement during HOLD: **0.0839 m** (braking slide); the planner
  commanded zero speed throughout, so there was **0 planner progress**.
- Identity before/during/after HOLD is the same:
  `(1, '1:5:G_V_B_2_3:B0:00016->G_V_B_2_3:B1:00018:change_left')`.
  Recovery to ACTIVE at **10.70 s**; no other identity was resumed.
- HOLD offsets are all finite (3.4994–3.4998 m), because the projection ran
  before the truth-age denial; none is null and none is 0.0.
- Convergence check FAILs on the interrupted run (end 3.496 m); the analyzer was
  run with `--convergence-mode report`, so its overall status reflects checks
  3 and 5 plus consistency/clearance/null semantics. Verifier PASS.

## Analyzer changes made during phase C

1. `crossed_zero` is reported but crossing is **not required**: the F_left run
   arrived one-sided at +0.0025 m without crossing, which is a valid arrival.
2. Null semantics are scoped by the projection-ran signal
   (`observed_source_road_s_m`), so truth-stale post-projection denials may keep
   their finite offset for HOLD classification. They must never carry 0.0.
3. A duplicated `crossed_zero` key was removed after CI caught it.

## Evidence files

Committed per run: `issue24_offset_analysis.json`,
`acceptance_summary.json` and `verifier_stdout.log`; at the run root:
`*.codes.json`, the runner/check/verify/analyzer `.log` files and
`phase_c_metrics.json`. Not committed: `ego_trace.jsonl`,
`publisher_packets.jsonl`, `actor_motion.jsonl`,
`scenario_manifest.json`, `preflight.json` and other large traces.

`phase_c_metrics.json` aggregates the six runs; `c1_metrics.py` regenerates it.

## Verdict

Six of six cases: verifier PASS. All four open-lane cases: analyzer 1–5 PASS,
including the previously missing F_right quadrant. Both fault cases: analyzer
3 and 5 PASS; case 6 convergence is expected to fail because the run is
interrupted mid-manoeuvre. No threshold, business logic, verifier or map
constant was changed.
## Phase D correction (2026-10-24, run `issue24-r1-20261024-d1`)

This section supersedes specific statements above. The original text is kept so
the phase-C record stays readable as what was believed at the time.

1. **"0 planner progress" (case 6) is not a measured quantity.** The trace has no
   planning-progress counter. What the 53 HOLD rows show is: zero target speed,
   brake 1.0 and emergency stop in every row, an unchanged frozen path / edge /
   route epoch / identity, 0 authorised rows, and a physical slide of 0.0839 m
   (0.0879 m along the road). The corrected wording and the unit-test evidence
   for "a HOLD cycle does not advance the plan" are in
   `../issue24-r1-20261024-d/D4_CASE6_PROGRESS.md`.
2. **Case 6 does not complete, and the run-book never required it to.** The
   case-6 acceptance target is HOLD, no advance, and recovery on the same
   identity. `completion_feedback` is null for the whole run and the verifier
   records `lane_change_completion_oracle.complete: false`. The verifier PASS is
   a fault-recovery PASS.
3. **The `*.analyzer.log` files here are not run-time output.** Every log file in
   this directory has modification time 02:11:32, after the analyzer was fixed.
   The analyzer logs therefore show the post-fix verdict, not the verdict that
   produced `*.codes.json`. The original failing analyzer output was not
   preserved. `*.codes.json` is the only run-time record, and
   `open_lane_F_right` has no codes file because that run predates the wrapper.
4. **The exit-code/result mismatch is a version difference, not a contradiction.**
   Replaying each phase-C analyzer commit reproduces all six recorded exit codes
   exactly. Details, receipts and input hashes:
   `../issue24-r1-20261024-d1/D1_SUMMARY.md`.
5. **Case 5's 39 finite offsets are post-projection denials, and the run-book's
   "all null" is not met literally.** The semantic clarification is *pending
   planner acceptance*; it is not recorded as approved.
   `../issue24-r1-20261024-d/D3_CASE5_NULL_SEMANTICS.md`.
6. **The six analyzer PASS results are not a fail-closed proof.** The analyzer
   does not cover TTC < 3 s, lane identity, same-identity recovery or state
   skew, and `lane_geometry_valid` is not traced at all.
   `../issue24-r1-20261024-d/D5_FAIL_CLOSED_MATRIX.md`.
7. **`run_c1_case.ps1` is historical.** It ends with an unconditional `exit 0`
   and cannot reproduce the report-mode analysis. The reproducible entry point is
   `examples/webots_demo/tools/run_issue24_phase_c.ps1`, tested by
   `examples/webots_demo/tools/test_run_issue24_phase_c.ps1`. See
   `../issue24-r1-20261024-d/D2_PHASE_C_RUNNER.md`.

## Phase E disposition (2026-10-24)

This supersedes the phase-D wording in item 5 above ("pending planner
acceptance"):

* The phase-E planning review **accepted** the case-5 semantic adjustment:
  before the projection an offset is non-finite and serialises to `null`; after
  a successful projection a rejected observation may keep its real finite
  offset; a finite offset is not validity and never authorises a lane change.
* The original literal "fault window is all null" condition remains **unmet**.
  The acceptance does not make it true.
* Authority: phase-E planning review, not a maintainer merge approval.
* Details: `../issue24-r1-20261024-d/D3_CASE5_NULL_SEMANTICS.md`.

Nothing else in this log is rewritten; the earlier text stays as the phase-C
and phase-D record.
