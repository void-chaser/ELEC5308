## Summary

**Refs #29 — this PR does not close the issue.** `normal_F_left` now passes the bounded runner
honestly (`FINAL_PASS`, exit 0, analyzer PASS/PASS/0 violations, verifier PASS), but the
near-field safety item that round 1 exposed is **BLOCKED**, not fixed: in the Webots negative
control a real lead vehicle still does not stop the car.

> **Merge note:** squash-merge this PR and **remove every issue-closing keyword from the squashed
> commit message** (the "fix/close/resolve + #29" forms). The round-1 commit `e382fe4` and the
> original PR body both carried one, which would have closed the issue automatically. History is
> not rewritten; the correction is recorded here and in
> `docs/issue29-evidence/issue29-rootcause-20261022-a1/ACCEPTANCE.md` ("更正" section).

### Round 1 (already on this branch)

The false obstacle stop at the end of `normal_F_left` was a camera calibration / frame error,
not the lane-change gate and not YOLO: `camera_height_m` was published as 1.40 m (height above
the *vehicle origin*) instead of **1.7178 m** above the road, and the camera→vehicle-origin
forward offset of **1.72 m** was not modelled at all. Together they reported 4.877 m for a car
that is 7.64 m ahead of the ego origin ⇒ below the unchanged `stop_distance_m = 5.0` ⇒ 0 m/s ⇒
the change could never finish. Decomposition: `docs/issue29-evidence/issue29-rootcause-20261022-a1/ROOT_CAUSE.md`.

### Round 2 (this PR's second commit set)

* **B1 — one ground frame.** `LaneDetector._pixel_to_local_ground` /
  `_project_points_to_local` / `_get_projection_metadata` now carry
  `camera_info["camera_forward_offset_m"]` (default 0.0, so adapters that do not publish it are
  bit-identical). `LaneResult`, hazard geometry, stop lines, the multitask and deep-lane
  detectors and the overlay inverse therefore all report **vehicle-frame** coordinates, which is
  what `core/types.py` documents and what the planner indexes its path with.
  `GroundPlaneDistanceEstimator` reuses the same convention.
* **B2 — near-field semantics: diagnostics only, the stop rule is BLOCKED.**
  `GroundPlaneDistanceEstimator` sets `ground_contact_visible=False` when the bbox bottom edge
  reaches the last image row (the contact is inside the camera's near blind zone) and reports
  `truncated_left` / `truncated_right`; `Detection` documents that `distance_m` is then an
  upper bound of `[front bumper, distance_m]`; `last_obstacle_nearest` and the trace carry the
  flags. **No planner rule consumes them**: see "Blocked" below.
* **B3 — completion endgame.** The lateral sign check is a start-of-manoeuvre precondition.
  While a frozen trajectory executes, an offset inside the manoeuvre's lateral completion
  tolerance is an arrival reading, so it no longer opens a HOLD. The bridge hands its rejection
  reason to the planner, so `lane_change_hold_reason` names the real denial, and a normal
  completion keeps the planner's path with a speed cap instead of a one-cycle emergency stop.
* **B4 — trace contract both oracles share.** The completion cycle records
  `completed_lane_change_identity`, and the active route epoch is no longer inferred from a
  candidate edge only. The analyzer and the issue22 verifier accept either completion carrier;
  the `unauthorized_body_crossing` rule is unchanged and still catches a crossing without
  completion evidence (negative control in the new tests).
* **B5 — recorded, not changed:** see "Pending decisions".

## A1 — stop-rule reachability (the acceptance baseline)

`a1_reachability.py` places a TeslaModel3Simple (4.5 × 1.8 m collision box) on the ego lane and
on the adjacent lane at the r3c stop pose, projects it with the measured camera, and runs the
**real** estimator and planner functions:

| lane | rear-to-origin | bottom clipped | old calib | new calib | obstacles_mps @25 | @8 | @5 | ground contact visible |
|---|---|---|---|---|---|---|---|---|
| ego | 2 m | yes | 4.607 | **7.373** | 11.865 | 3.797 | 2.373 | false |
| ego | 4 m | yes | 4.607 | **7.373** | 11.865 | 3.797 | 2.373 | false |
| ego | 6 m | yes | 4.607 | **7.373** | 11.865 | 3.797 | 2.373 | false |
| ego | 7 m | no | 5.361 | 8.298 | 16.488 | 5.276 | 3.298 | true |
| ego | 10 m | no | 8.406 | 12.034 | 25.0 | 8.0 | 5.0 | true |
| adjacent | 6 m | yes | 4.607 | 7.373 | 11.865 | 3.797 | 2.373 | false |

`stop_distance_m = 5.0` is unreachable for every lead car closer than 7.373 m, and the
navigation cap is 8 m/s, so **no lead car at any distance makes the car slow down**. Full table
(9 distances × 2 lanes, both calibrations, corridor verdict on the recorded and extended path):
`docs/issue29-evidence/issue29-round2-20261022-b1/ROUND2_ANALYSIS.md` §1.

## B2 offline preview — why the fail-closed rule is blocked

Replaying the recorded ego poses of the round-1 run against the true collision box of
`GRID_PARKED_006` (`b2_preview.py`):

* 471 bottom-clipped cycles, t = 31.79 … 36.49 s;
* under the specified rule (lateral bounds = union over the depth interval, corridor evaluated
  over the whole station interval) **471/471 would stop the car** for a car parked in the
  adjacent lane. Example t = 31.79 s: bbox `[0, 111.53, 127.25, 179]`, ray slopes
  k ∈ [0.112, 0.546], mapped to lateral `[0.219, 1.069]` m at station 3.678 m while the
  corridor is `[-2.268, 1.932]` m;
* dropping the union (lateral bounds at the saturation station only) does not false-stop, but
  misses a lead car 4 m ahead and 1.5 m off axis: its saturation-station interval is
  `[1.94, 4.02]` m against a corridor of `[-2.7, 1.5]` m.

A bounding box cannot separate the two cases (the visible silhouette's right edge belongs to a
4.5 m-long body's far corner), so **no bbox-only rule satisfies both "do not stop for the parked
car" and "stop for the real lead car"**. Neither side was weakened; the tracking-based proposal
is in "Pending decisions".

## Webots — quoted verdicts

`normal_F_left` (fast + batch + rendering, 45 s sim, 221 s wall, exit **0**):

```json
{"status": "FINAL_PASS", "bounded_runner_exit_code": 0, "final_analysis_status": "PASS",
 "assertions": [{"assertion": "expected_edge_in_a_star_route", "status": "PASS"},
                {"assertion": "exact_permission_identity", "status": "PASS"},
                {"assertion": "lane_change_complete", "status": "PASS"}]}
```

* analyzer `issue21_analysis/summary.json`: `status = PASS`, `safety_status = PASS`,
  `invariant_violation_count = 0` (4500 samples).
* verifier `webots/acceptance_summary.json`: `status = PASS`, exit 0,
  `lane_change_completion_oracle.complete = true`, `identity_completion_feedback_rows = 2`,
  completion at **33.67 s**, stable target-lane span 11.33 s, max lateral error 0.0496 m.
* all six round-2 criteria PASS (`acceptance_check.json`, `overall: true`): no `emergency_stop`
  and no HOLD within ±1 s of completion, **0 HOLD cycles in the whole run**, 0 cycles with
  `obstacles_mps == 0`, 315 rows carry `obstacle_nearest` with the new visibility field,
  `test_fault_injected` null throughout.

Negative controls (`NEGATIVE_CONTROLS.md`):

```
front_gap_below_15_F_left:      runner exit 0, verifier PASS,
  77 continuous front_gap_below_minimum rows (t = 2.010 … 2.770 s),
  0 accepted rows, 0 EXECUTING rows, unsafe_accepted_or_maintained_rows = []
adjacent_lane_actor_F_left:     runner exit 2, verifier FAIL
  (Webots child hit the harness 180 s wall budget: timed_out true, scenario reached t = 41.08 s,
   independent_traffic_geometry_oracle.sample_count = 0)
  geometry from the run's own scenario.json: at t = 4.04 s the ego's front bumper is
  0.177 m INSIDE the parked actor's collision box (8.000 m ahead at t = 0, lateral 0.129 m),
  while obstacles_mps = 25.0 and emergency_stop = false for the whole approach
```

So the gate behaviour is unchanged (PASS), and **the real-lead-vehicle negative control fails for
the reason B2 exists**. Per the round-2 brief the case is not retried.

## Blocked

`stop_distance_m = 5.0` cannot be reached by a bbox-only rule without false-stopping the parked
car in the same scenario. Proposed next step (not implemented here): keep a DeepSORT track of
the object and extrapolate its **last visible ground contact** with ego odometry, so the
near-field decision uses a tracked position instead of the current frame's truncated box.

## Pending decisions (recorded, not changed)

1. `stop_distance_m` is now measured from the rear axle, i.e. a front-bumper gap of
   **1.32 m** (round 1 measured ≈ 3.04 m in the camera frame). Should it be defined as a bumper
   gap instead?
2. Because of the 5.593 m near blind zone and the 8 m/s navigation cap, the 5–10 m slow-down
   band is effectively dead in Webots.
3. Truncation bias (≈ 1.1 m, ROOT_CAUSE §4) and the near-field undecidability above: suggest a
   new issue with the tracking proposal.
4. `VISUAL_BAND_STATIONS_M`'s 5.0 m station is not bracketed in either frame (the minimum
   projectable forward is 7.37 m), so the #21 band test always has exactly
   `VISUAL_BAND_MIN_SAMPLES = 2` valid stations — zero margin.

## Tests and lint

* `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider` → **988 passed**
  (964 at the round-1 baseline; +24 new tests in `tests/unit/test_issue29_frame_convention.py`
  and `tests/unit/test_issue29_completion_endgame.py`).
* `python -m ruff check --no-cache .` → **All checks passed**.
* **No safety threshold changed**: `stop_distance_m`, `slow_distance_m`,
  `obstacle_lane_margin_m`, the 12° heading gate, the 0.15 s freshness gate, the 15 m clearance
  and the 3 s TTC floor are untouched; obstacle judgement is never disabled while
  `lane_change_state == EXECUTING`. `src/` gains no Webots or Supervisor dependency.

Refs #29
Refs #20 #21