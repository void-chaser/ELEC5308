## Summary

Refs #29 — **this PR does not close the issue.** It makes a real lead vehicle stop in the
Webots city world while keeping the parked car in the adjacent lane from stopping it, and it
records two acceptance criteria that are not met, with their geometry, instead of tuning
anything to pass.

Round 3 (commits 3a0dde2 .. 847885b) adds a real lidar channel to the ego, fuses it with the
camera detections, and redefines every obstacle stop / slow decision as a **bumper gap**. The
near-field safety goal is now met in closed loop; two criteria are not (see "Unmet").

## What changed

Round 1 (already on this branch, e382fe4): the false stop at the end of normal_F_left was a
camera calibration / frame error — camera height 1.40 m instead of 1.7178 m above the road and
a missing 1.72 m camera-to-origin offset. Together they reported 4.877 m for a car 7.64 m ahead.

Round 2 (d3f60c7): one ground frame for every producer, honest completion endgame, a shared
trace contract. Its negative control showed the real gap: a stationary car 8 m ahead did not
stop the ego at all.

Round 3 (this set):

* **Lidar shadow channel.** The ego carries a SickLms291 in sensorsSlotFront (world lines
  7420-7424; BmwX5.proto slot Pose 3.85 0 0.45 plus the world's 0.06 0 0). The adapter
  publishes a simulator-independent RangeScan (raw beam order, raw ranges, mounting) and the
  trace records one scan per lidar period. lidar_name=None keeps the old behaviour bit-identical.
* **Range obstacles** (src/group2_autonomy/perception/range_obstacles.py): ego-frame points,
  adjacent-beam clustering (0.45 m gap, one-beam clusters confirmed over two frames), and a
  point-to-polyline corridor over the frozen path extended along its final tangent by
  slow_distance_m + front_overhang_m. 25 m horizon = 10 m slow + 3.68 m overhang + 11 m margin.
* **One fusion, one place:** a camera detection associated with a cluster adopts the range
  geometry; an associated detection whose cluster is outside the corridor is resolved as a
  non-threat; an unassociated detection keeps its camera geometry (fail-closed); an in-corridor
  cluster that no camera detection explains becomes an obstacle of its own. Every cycle records
  the nearest in-corridor cluster, the association counts and the geometry source.
* **Bumper-gap semantics:** BasicPlanner(front_overhang_m=...) compares clearance =
  forward - front_overhang against stop / slow / hysteresis. The demo passes 3.6775 m
  (BmwX5 collision box). Zero keeps every legacy threshold bit-identical.
* **B3 tightened:** LaneChangePlanner(arrival_sign_tolerance_m=0.35) narrows the
  execution-phase sign relaxation (was the 1.5 m completion tolerance) well inside the
  0.885 m lane-edge margin; completion still uses 1.5 m.

## Phase 1 — is PR #30 a safety regression versus main? (open loop, no Webots)

Replaying the round-2 negative-control trace through **main's own** BasicPlanner (snapshot of
upstream/main, one import rewrite), with every camera distance rewound to main's calibration:

| quantity | main | PR #30 (before round 3) |
|---|---|---|
| first obstacles_mps == 0 | t = 3.05 s, bumper gap +2.418 m | never (0 cycles) |
| stop duration | 31 cycles (0.31 s) | 0 |
| released after YOLO loss | yes, at a 1.741 m gap | n/a |
| minimum bumper gap on the same trajectory | -0.196 m | -0.196 m |
| verdict | stop, release, still hit | never stop, hit |

So PR #30 is **not** a regression: neither version avoided the collision. main stopped for
0.31 s and then released when the camera lost the target; PR #30 never slowed at all because
the truncated range saturates at 7.373 m. The missing capability was the near-field channel.

## Phase 2 — lidar shadow (recorded only, decisions unchanged)

* S1 normal_F_left: FINAL_PASS, exit 0, Webots child 194.1 s for 45 s (0.232x; round 2 was
  0.204x on the whole-process basis), 4496/4500 cycles carry a scan, 0 zero-speed cycles.
* S2 adjacent_lane_actor_F_left with a private 15 s matrix copy (#22's matrix untouched): the
  run still hits the car, because the shadow scan is not consumed.
* **Extrinsics vs Supervisor truth:** nearest-point error median **0.0428 m** (S1,
  GRID_PARKED_006) and **0.0434 m** (S2, GRID_PARKED_001) against the 0.10 m requirement.
  Only the Tesla cabin box intersects the lidar plane, so the S1 comparison uses it.
* **Clutter inside the corridor:** 0 of 4496 cycles in S1; 8 cycles in S2, all within 0.3 m of
  contact and explained by braking pitch. Cycles after the ego is inside the parked car are
  reported separately (1105) — that is the failure this PR fixes.

## Phase 3 — offline replay on the real scans

* **P1 (S1, full run):** the range channel commands 0 m/s in **0 of 4300** cycles; the camera
  channel alone (recorded nearest overlap + bumper-gap semantics) would have stopped in 75
  cycles from t = 31.65 s (4.89 m gap) for GRID_PARKED_006. Those are exactly the detections
  the fusion resolves as outside the corridor.
* **P2 (S2):** the range channel commands 0 m/s in 1300/1300 cycles, first at t = 2.01 s with a
  **3.524 m** bumper gap, never released, predicted final gap 3.524 m, no contact.
* **P3 (truth-driven table at the lane-change stop pose):** a Tesla placed 2-12 m ahead in the
  ego lane and in the adjacent lane; scan by 2D ray casting, bbox by true projection, camera
  detection from the production ground-plane estimator. **22/22 agree** with the truth verdict
  (8 stop, 3 slow, 11 no effect). 2-5 m is lidar-only (camera cannot see the contact), and the
  adjacent lane 6-12 m is associated then resolved as a non-threat.

## Phase 4 — Webots acceptance (verbatim totals)

**normal_F_left** (runner):

    {"status": "FINAL_PASS", "bounded_runner_exit_code": 0, "final_analysis_status": "PASS",
     "assertions": [{"assertion": "expected_edge_in_a_star_route", "status": "PASS"},
                    {"assertion": "exact_permission_identity", "status": "PASS"},
                    {"assertion": "lane_change_complete", "status": "PASS"}]}

analyzer status/safety/invariants = **PASS / PASS / 0** (4500 samples); verifier **complete=true**
at 33.67 s. 0 HOLD cycles, 0 emergency stops within +-1 s of completion, **0 cycles with
obstacles_mps == 0**, range_fusion present with all required fields in 4300/4300 fused cycles,
0.2296x real time. The obstacle channel stays at 25.0 m/s for the whole run (not even a
slowdown) and 410 camera detections are resolved by the range corridor
(dropped_detections = 410).

**N1 adjacent_lane_actor_F_left** (near-field oracle, not the #22 verifier): runner exit 2 —
the #22 verifier still expects a completed lane change, which is physically impossible with an
8 m lead car and a 25 m lane change; stopping in place is the correct answer. Oracle verdicts:
minimum bumper gap **3.6217 m > 0**, stop gap **3.6239 m >= 2.0 m**, **never released**.

**N2 front_gap_below_15_F_left**: runner exit 0, verifier PASS, gate branch
front_gap_below_minimum observed, 77 denied rows, 0 accepted, 0 EXECUTING,
unsafe_accepted_or_maintained_rows = [].

**#21 no_permission_runtime_deny**: runner **RUNNER_FAILED**, exit 2 — wait_before_boundary
**FAIL** (the other two assertions PASS). The parking point itself is unchanged:
minimum_waiting_body_clearance_to_permission_boundary_m = **0.88499 m** versus the previous
0.88503 m.

## Unmet criteria (recorded, not worked around)

1. **P2's first-stop window [4.0, 6.0] m is 3.524 m.** The scenario places the actor 8.000 m
   from the rear axle; minus the Prius rear overhang 0.70 m and the ego front overhang
   3.6775 m, the gap is **3.6225 m at t = 0** — already inside the 5.0 m stop band. The window
   is unreachable for this scenario geometry; no threshold or semantic was changed.
2. **#21 wait_before_boundary is FAIL.** All 2037 waiting denied samples are >= 0.885 m, but
   the single completion-handshake row at t = 33.67 s
   (final_gate_reason = change_completed_progress_feedback_pending) is also labelled denied
   and has a negative body margin because the crossing already happened. That row exists in the
   round-2 normal_F_left trace too, so it predates this round; the assertion and the trace
   classification were deliberately left alone rather than adjusted to pass.

## Known limitations

Recorded in #31, not fixed here: the single-layer lidar at 0.79 m sees only the Tesla cabin
and misses anything lower than its plane; braking pitch can put ground returns inside the
corridor; the camera's lateral compression / far bias / near-field YOLO loss remain; a
degenerate path makes the range channel fail closed; and stop signs / stop lines still use the
old distance semantics.

## Tests and lint

python .pytest-workaround/run_pytest.py -q -p no:cacheprovider -> **1043 passed**
(964 at the round-1 baseline). python -m ruff check --no-cache . -> **All checks passed**.
No safety threshold was lowered: stop 5.0, slow 10.0, margin 0.35, hysteresis 1.0,
max_obstacle_missed_frames 1, the 12 degree gate, the 0.15 s freshness gate, the 15 m clearance
and the 3 s TTC floor are unchanged. src/ still has no Webots dependency outside
adapters/webots.

Evidence: docs/issue29-evidence/issue29-round3-20261023-c1/ (ROUND3_ANALYSIS.md is the
Chinese write-up; every number in this body is in the JSON files next to it).

---

## Merge note (squash)

Squash-merge this PR with exactly this commit message:

    fix(issue29): stop for real range obstacles and describe stops as bumper gaps

    The camera's near-field blind zone saturates its range model at 7.373 m and
    stop_distance_m was compared with a rear-axle distance, so a real lead
    vehicle could never be stopped. Add the ego lidar as a real sensor, fuse its
    clusters with the camera detections, and compare every obstacle threshold as
    a bumper gap.

    Associated camera detections adopt the range geometry, associated detections
    outside the planned corridor are resolved as non-threats, unassociated
    detections keep the camera geometry, and in-corridor clusters with no camera
    detection become obstacles of their own. normal_F_left completes with no
    zero-speed cycle and no hold; the 8 m lead car stops at a 3.62 m bumper gap
    and is never released.

    Refs #29 #21 #20

**Before merging, delete the "Fixes #29" line from e382fe4's commit message** in the squash
text: GitHub concatenates sub-commit messages by default and would close the issue. The
squash message above is the only text that should remain, and it references the issues with
"Refs" only.
