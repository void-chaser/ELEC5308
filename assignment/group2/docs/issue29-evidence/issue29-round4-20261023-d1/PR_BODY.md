## Summary

Refs #29 — **this PR does not close the issue.** Round 4 closes the loop:

* a real stationary lead vehicle is now approached **from 37 m away while driving** and
  stopped in the Webots city world, with the lane change already completed;
* the fusion only drops a camera detection when the range cluster actually explains the
  box, and a stale scan is no longer fused at all (fail-closed);
* the completion handshake row is no longer labelled `denied`, so #21's
  `wait_before_boundary` is **PASS** again;
* a pre-registered kinematic envelope was triggered by the offline model and is now on
  (tightening only), and `normal_F_left` still has **0** obstacle-stop cycles.

## What changed (four rounds)

* **Round 1 (e382fe4)** — the false stop at the end of `normal_F_left` was a camera
  calibration / frame error: camera height 1.40 m instead of 1.7178 m and a missing
  1.72 m camera-to-origin offset, reporting 4.877 m for a car 7.64 m ahead.
* **Round 2 (d3f60c7)** — one ground frame for every producer, an honest completion
  endgame, a shared trace contract; its negative control showed the real gap: an 8 m lead
  car did not stop the ego at all.
* **Round 3 (3a0dde2 .. 847885b)** — SickLms291 shadow channel, range obstacles, one
  fusion in one place, bumper-gap semantics, P1/P2/P3 offline evidence.
* **Round 4 (4f830dc, be6a4d0, f86dda8, + evidence)** — the trace contract, the fusion
  hardening, the scan-age gate, the approach matrix/model/envelope and the final-head
  regressions below.

## Round 4, part 1 — the completion handshake row is `completed` (#21)

`group2_demo._gate_result_label` now returns `"completed"` when the gate reason is
`change_completed_progress_feedback_pending` **and** the row's
`completed_lane_change_identity` equals the row's own epoch and edge. Missing or
mismatched identity stays `denied`, so every denial-based assertion keeps its meaning.
The analyzer and the issue #22 verifier accept the new value explicitly and never treat it
as an authorization or a denial.

Tests (`tests/unit/test_issue29_completion_label.py`, 8 cases, all driven by **four real
rows** of the round-3 `no_permission_runtime_deny` trace in
`tests/unit/fixtures/issue29_round4_completion_rows.json`):

* the real completion row is relabelled `completed` and is otherwise byte-identical to the
  recorded row (every other field compared);
* missing / wrong-edge / wrong-epoch / bool / string identities keep it `denied`;
* `wait_before_boundary` PASSes with the new label and still FAILs when the row stays
  `denied`;
* a row labelled `completed` with a mismatched identity is **not** completion evidence:
  the analyzer still reports `unauthorized_body_crossing`.

## Round 4, part 2 — fail-closed fusion and scan age

* **Drop rule.** A camera detection is resolved as a non-threat only if (a) no in-corridor
  cluster covers ≥ 50 % of the **bbox width**, (b) at least one out-of-corridor cluster
  does, and (c) that cluster is within the existing 2.0 m distance tolerance. An
  in-corridor cluster always supplies the geometry (threat priority); everything else keeps
  the camera detection. The old denominator was `min(cluster, bbox)`, so a narrow pole
  anywhere inside a wide vehicle box scored 1.0.
* **Scan age.** `perception.timestamp - scan.timestamp > max_perception_age_s` (or a scan
  stamped in the future) skips the fusion for that cycle: camera detections are kept
  untouched, no lidar-only obstacle is created, and the trace records
  `range_fusion.skipped_reason`. With `max_perception_age_s=None` the gate is disabled, so
  the default is unchanged.
* **Replays.** P1 lidar channel 0 / 4300 zero-speed cycles and P3 22/22 with the new rule
  **and** with the envelope enabled. The 410 dropped S1 cycles replay at 353–410 still
  dropped for a cluster/union box with 0–5 px margin (306 at union+10 px); the real number
  is measured in the run below.

## Round 4, part 3 — approach a real lead car (pre-registered)

Criteria A1–A4 and the envelope trigger were written into
`ROUND4_ANALYSIS.md` (06:45, head `f86dda8`) **before** the runs:

* A1 minimum bumper gap > 0; A2 final gap ≥ 2.0 m; A3 never released after the stop;
  A4 whether the lane change completed before the stop (recorded, not judged);
* if the offline model fails A1 or A2 at 5 or 8 m/s, implement
  `obstacle_envelope_decel_mps2` and re-predict before running Webots.

The model (production `_speed_from_obstacles` + demo controller law + calibrated
longitudinal dynamics) failed A2 at 8 m/s (final gap −0.23 m with the physical body), so the
envelope was implemented with the same 2.5 m/s² the traffic rules use, and the demo passes
it explicitly. Re-prediction: 4.19 / 4.15 m.

| case | completion | first `obstacles_mps==0` | final gap | A1 | A2 | A3 | A4 |
|---|---|---|---|---|---|---|---|
| `approach_static_F_left_5mps` | 10.18 s | 14.35 s / 4.957 m | **4.758 m** | PASS | PASS | PASS | yes |
| `approach_static_F_left_8mps` | 7.91 s | 10.85 s / 4.997 m | **4.764 m** | PASS | PASS | PASS | yes |

Curves: `approach_5mps_gap_speed.png`, `approach_8mps_gap_speed.png`.
Measured vs model: +0.57 / +0.61 m, explained by the demo's curvature cap (1.0 m/s²
commands in 1915 of 3000 cycles) lowering the real approach peak to 3.98 / 5.78 m/s.

## Round 4, part 4 — final-head regressions (verbatim)

**`normal_F_left`** (runner):

    {"status": "FINAL_PASS", "bounded_runner_exit_code": 0, "final_analysis_status": "PASS",
     "assertions": [{"assertion": "expected_edge_in_a_star_route", "status": "PASS"},
                    {"assertion": "exact_permission_identity", "status": "PASS"},
                    {"assertion": "lane_change_complete", "status": "PASS"}]}

analyzer **PASS / PASS / 0** (4500 samples); verifier `lane_change_complete` PASS at
33.68 s; 0 emergency stops and 0 HOLD within ±1 s of completion; **0 cycles with
`obstacles_mps == 0`**; `dropped_detections = 335` (was 410) and **0** skipped fusion
cycles; one `final_gate_result == "completed"` row at t = 33.67 s; **0.2228×** real time
(round 3: 0.2296×). The 75 detections the old rule dropped now survive, slow the target to
9.61 m/s in 45 cycles, and never stop or hold the car.

**`no_permission_runtime_deny`** (runner):

    {"status": "RUNNER_FAILED", "bounded_runner_exit_code": 2, "final_analysis_status": "PASS",
     "assertions": [{"assertion": "gate_denies_missing_map_authorization", "status": "PASS"},
                    {"assertion": "wait_before_boundary", "status": "PASS"},
                    {"assertion": "no_takeover_during_fault", "status": "PASS"}]}

analyzer **PASS / PASS / 0** (4433 samples); `wait_before_boundary` **PASS** (2037 denied
samples); `minimum_waiting_body_clearance_to_permission_boundary_m` = **0.88499 m**.
The runner still exits 2 because the issue #22 verifier fails its
`independent_traffic_geometry_oracle` (`sample_count = 0`, 100 rows
`"trace row has no valid packet identity"` after the truth stream ends at t ≈ 44.3 s). That
is reported as-is; no assertion was changed.

**N2** `front_gap_below_15_F_left`: the gate and bridge code were not touched in round 4,
so the round-3 result (exit 0, verifier PASS, 77 denied rows, 0 accepted) is cited instead of
re-running it.

## Known limitations

Recorded in #31 (updated by this PR): the single-layer 0.79 m lidar, the camera near-field
limits, the degenerate-path fail-closed stop, the stop-sign distance semantics, the 30.5°
map kink at the lane-change edge, and the curvature-speed cap that keeps the demo's approach
slower than the commanded cap.

## Squash message

    Refs #29 #21 #20

Please also check that the existing commit `e382fe4` does not carry a `Fixes #29`
trailer before squashing; if it does, delete it from the squash message, otherwise GitHub
will close #29 on merge.
