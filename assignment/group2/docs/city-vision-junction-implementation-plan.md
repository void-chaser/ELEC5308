# City demo: vision lane keeping with junction-only navigation

## Decision and scope

Use `ego_corridor` geometry for ordinary road lane keeping. Navigation plans a destination route and commits a straight/left/right maneuver at each junction; map connector geometry guides the vehicle only through the junction and its bounded handover region. No active lane changes or overtaking in this delivery. Retain the directed, lane-aware graph and legal turn-entry constraints: junction routing must not become an implicit lane-change mechanism.

Related: #16. This delivery narrows its lane-change requirements; it does not implement all of #16. Existing lane-change code can remain for separate modes/tests, but the new city mode must not invoke it.

## Stage 1 delivery (this branch: feat/issue49-vision-road-foundation)

Status: **the first three stage-1 items are accepted** (2026-11-05, candidate `3251663`),
and **item 4 is accepted on the specified junctions and routes** (2026-11-05, candidate
`cc51cb6`). Round 7 produced 4280 per-cycle exploration records. Round 8 found a real failure in
the small-offset convergence. Round 9 isolated the cause (a constant +0.0992 m lateral bias in
the ego-corridor output, not the camera, projection, pose clock or controller), applied a static
perception calibration fitted on six poses and validated on three held-out poses, and re-ran
four frozen-criteria acceptance runs. All four pass: centred start and test-end stop, left and
right 0.5 m offsets, and the explicit visual-loss stop.

Round 10 adds the junction phase machine and bounded visual handover: ROAD_LANE_KEEP,
JUNCTION_APPROACH, JUNCTION_TRAVERSE, LANE_REACQUIRE and STOP. Six runs on one candidate pass
(straight, left, right, two consecutive junctions, a forced reacquire failure and an operator
STOP), and the accepted road-only mode still passes its own regression run. Round 11 corrected
the reacquire acceptance expression (frames and time are separate fields) and reanalyzed the
same records without changing any verdict; see the round-11 subsection below.

Item 5 (recovery obstacles, traffic-light control and their combination with the visual /
junction path) was implemented on top of the merged mainline (67426b7, PR #50 / issue #47) and
accepted on the declared routes and scenes at candidate e199ce8. Parking into PARK bays, lane
changes, overtaking and the full city route product remain out of scope, and Issue #49 stays
OPEN for final review. The calibration remains test-lane-specific and is not a general model
retrain.

This stage covers three requested items: (1) an offline, explicit junction-connection
policy with route and geometry checks on the real city graph; (2) road-only vision
correctness (centreline validity and observation-time anchoring); (3) an opt-in road-only
drive mode in the demo with an isolated test world. Full junction control, visual handover
through junctions, recovery obstacles and traffic-light control are later stages.

### Requested items, verified facts, engineering assumptions and open items

Requested: the three items above, with road-only mode reusing the perception, planner and
controller cores, the test interval inside an obstacle-free lane, and no lane change or
overtaking in road-only mode.

Verified (by tests or recorded runs, listed in the delivery report):

- Generator allow-list: the two representative connectors (middle entry to left exit on a
  three-lane approach; left entry to middle exit) are generated and pass the geometry gates
  on the validation junction J3. Without the allow-list the generator output is unchanged
  (hashes match the baseline for both a pure and a mixed scene).
- Route: an unlisted lateral connector is removed before the search and is not used; a
  reverse-direction start and an exit-lane start cannot enter a connector; the first exit lane
  of a junction is the entry lane of the next junction's connector on a two-junction layout.
  Lane change between the junctions is refused.
- Road-only validity: a reversed centreline (0 to 10, back to 5, then 20 m) is rejected as
  `backtracking`; duplicate points, non-finite values and short forward extent are rejected;
  two recorded real frames remain valid.
- Observation time: a reused frame keeps its world anchor while the vehicle moves; the
  remaining distance in the vehicle frame shrinks; a new observation re-anchors; a missing
  observation pose is a fail-safe stop, not a fallback to the current pose; a reused frame
  does not add to the recovery count or refresh the stop budget.
- Test interval: `G_V_C_1_2:F0` is a straight 127 m lane, with 25 m before the junction
  boundary of G_C2 at s = 102 m. Parked vehicles are 10.5 m lateral from the lane centre.
- Authorisation and boundary arithmetic: both the mode argument and `GROUP2_ROAD_ONLY_AUTHORISED=1`
  are required; the boundary hook only lowers the planner target and never softens an
  emergency stop; a no-op hook fails the boundary tests (mutation check).
- Legacy behaviour: `BasicPlanner`/`BasicController` default outputs match the baseline
  commit `cc1778f` on the 12-scenario comparison. The controller file is no longer byte-identical:
  round 8 added the road-only heading/lateral logging and the default-off vision-loss injector,
  both inactive in legacy mode. The demo's legacy path remains AST-equivalent to the pre-change
  `main()` except the control-hook keyword, which is shown equivalent.
- Isolation: the road-only branches of the demo construct only the real lane detector,
  never read the optional perception components, never acquire the LiDAR and do not build
  the navigation, lane-change or overtaking objects. This is verified structurally (AST), not
  at run time.

Engineering assumptions (not vehicle data):

- Stop model: comfort deceleration 1.5 m/s^2, control delay 0.3 s, margin 2.0 m, front extent
  3.6775 m (the BmwX5 collision box). The stop distance at 5 m/s is 15.51 m. These are
  design values chosen before the run, not measured.
- Speed cap 5.0 m/s on the test interval, below the 13.89 m/s posted limit.
- Visual validity thresholds: minimum confidence 0.30 (existing default); lateral jump bound
  0.5 m (conservative engineering choice, not calibrated on recorded data); minimum forward
  extent 10 m; perception age 0.2 s (stricter than the demo's 0.30 s).
- Earlier stop-distance numbers (17.4 m) came from an explicit actuator model (full brake
  8 m/s^2, throttle 2 m/s^2 per command, 0.1 s step). That is a model result, not a vehicle
  result, and it is not Webots evidence.
- The derived test world assumes that removing the lane-change truth supervisor and moving
  the ego to the test start does not change road or junction geometry. This is checked by a
  line diff of the derived file (only the ego pose, its controller argument and the removed
  supervisor block differ), not by a Webots run.

Open items (not done in this round):

- Webots closed loop: all four frozen-criteria runs pass after the round-9 perception
  calibration (centred start/test-end stop, left and right 0.5 m offsets, explicit visual-loss
  stop). The calibration is test-lane-specific; other lane configurations need their own
  validation.
- The road-only `main()` has executed in Webots in rounds 7-11; the structural isolation check
  remains the evidence for which optional components were never constructed.
- The shorter-invalid-route versus longer-valid-route pair is not covered by a test. The
  pre-search removal is covered, but no graph was found that contains both a shorter invalid
  path and a longer valid alternative.
- Item 4 is implemented for the declared junction catalogue only. Item 5 (recovery obstacles and
  traffic-light control) is delivered in the later item-5 section below; parking into PARK bays
  remains outside this delivery.
- `checkpoints/road_perception/inference_fp32.pt` is tracked in git (57 MB) despite the
  CONTRIBUTING rule against committing weights. It is reported here; it is not removed in
  this round.

### Acceptance status (stage 1)

- Offline connection policy with route and geometry tests: **passed** (offline evidence above).
- Road-only validity and observation-time regression tests: **passed** (offline).
- Road-only drive mode in the demo, startup and isolation: **implemented; structural check
  passed; run-time start verified.** Rounds 7 and 8 ran the repository controller in
  `group2_road_only_test.wbt` and the stage records reach `first_step_returned`.
- Webots closed-loop on the real model: **passed** on the frozen criteria after the round-9 fix.
  - centred start, cruise, test-end stop and hold: **passed** (round 11, `r11-centre-confirm`);
  - small-offset convergence: **passed** both sides (round 11, `r11-offset-left` and
    `r11-offset-right`): entry 6.41 s / 6.02 s, held through the start of braking, late median
    0.0253 m / 0.0168 m;
  - explicit visual-loss stop: **passed** (round 11, `r11-vision-loss`);
  - the round-7 run remains exploration evidence only: its controller hash cannot be tied to a
    commit (see the correction note).
- Stage 1 first three items: **accepted.** Item 4: **accepted on the declared junction and
  route scope** (round 10, candidate `cc51cb6`). Item 5: **accepted on the declared routes and
  scenes** (candidate `e199ce8`; see the item-5 section below).

### Route policy (no lane change)

- Change edges are removed before A*; the search never falls back to a graph that
  contains change edges. Unreachability raises `VisionRoutePolicyError`.
- The start is snapped with the existing 5 m, 65 degree heading gate, never to a
  neighbouring lane. A reverse-lane pose starts on the reverse lane.
- Every connector on the returned path is re-checked against the rules above and
  any change edge in the returned path is an error.
- Each connector carries `connector_id`, junction, entry and exit lane ids, maneuver
  and policy id.
- Consecutive junctions: the route's exit lane of one connector is the entry lane of
  the next when the route joins them directly (verified on the real graph:
  `G_B2` right turn exits on `G_H_2_B_C:F2`, which is the entry of `G_C2` left).

### Terminal scope

Current EXIT destinations map to PARK bays. Parking into a bay is outside stage 1. The
policy reports the route to the bay's waypoint and makes no claim about bay entry. Vision
road tests use explicitly authored in-lane targets; they do not use PARK geometry as an
ordinary road.

### Road-only vision mode (stage-1 status)

Implemented as an explicit, opt-in mode. Default `BasicPlanner` and `BasicController`
behaviour is unchanged: a compatibility check compares the baseline commit and the working
tree on 12 planner/controller scenarios and finds identical `PlannedPath` and
`ControlCommand` values.

- Opt-in: `BasicPlanner(road_only_vision=True)`. Off by default.
- Path source: only the validated `ego_corridor` centreline. Navigation waypoints, navigation
  positions and the synthetic straight-line fallback are not returned in this mode, and the
  generic no-vision fallback speed is skipped so the stop curve decides the no-vision speed.
  `last_path_source` records the source of each cycle.
- Validity (strict, in order): presence, finite coordinates, minimum point count
  (`road_only_min_points = 3`), confidence at least `min_lane_confidence`, a lateral jump
  between consecutive points of at most `road_only_max_step_m = 0.5 m`, no point behind the
  vehicle, and a continuous forward extent of at least `road_only_min_forward_m = 10 m`.
  Confidence alone never makes a centreline valid.
  - Threshold provenance: `min_lane_confidence` is the existing planner default (0.3).
    The 0.5 m lateral-jump bound is a conservative engineering choice (about a quarter of the
    vehicle width). It was NOT calibrated on recorded data. A forward step bound was rejected
    because real centrelines legitimately space out with distance (measured 0.5 m near the camera
    to 4.9 m at 22 m on a recorded city frame).
- Freshness: `road_only_max_age_s = 0.2 s` when no explicit perception age limit is set.
  Staleness keeps the existing fail-closed stop (`emergency_stop = True`).
- Recovery: `road_only_recover_frames = 3` consecutive valid frames spanning at least
  `road_only_recover_hold_s = 0.5 s`. Any invalid frame resets the count. A zero start timestamp
  is handled explicitly (a falsy-zero bug was found and fixed by a test).
- Vision loss: the planner brakes along the last validated centreline, transformed into the
  current vehicle frame. The target is the minimum of the stopping-distance curve
  `sqrt(2 a (usable - margin - v * delay))`, the current speed less `a * delay`, and the external
  speed caps already applied. `a = road_only_stop_decel_mps2 = 1.5`, `margin = 2.0 m`,
  `delay = 0.3 s`. It is a controlled stop (`emergency_stop = False`). Map following is never
  reactivated while stopping.
- Speed bound while vision is valid: `v * delay + v^2/(2a) <= usable - margin` is solved for the
  largest `v`. A check confirms the bound fits the usable length exactly.
- Measured with the real planner and controller on an explicit actuator model (assumptions, not
  vehicle measurements: full brake 8 m/s^2, throttle 2 m/s^2 per unit command, 0.1 s control
  period): vision lost at 6.0 s from 6.9 m/s stops 17.4 m later, inside the 20 m usable length.
  This is a model result, not a vehicle result and not Webots evidence.
- A controller option `road_only_brake_gain` was tested in the actuator model and not used: values 0.5 and
  1.0 did not stop within the window, and 2.0 gave a peak deceleration of 6.4 m/s^2. It has been
  removed from the controller; the controller matches the baseline commit.
- Real model: the committed `checkpoints/road_perception/inference_fp32.pt` produces a valid
  metric centreline on two recorded city-camera frames (confidence 0.89, 10 points, forward
  7.3-22.6 m) when the camera metadata is complete. The metadata was taken from the measured
  Webots demo camera (`camera_geometry.py`: height 1.7178 m, pitch 0, forward offset 1.72 m,
  horizontal FOV 1.0 rad), and the vertical FOV is derived with the same relation the repository
  uses. The frames are a near-centred pose, so they test perception-to-planner, not tracking.
- Causal check on that real centreline: a synthetic lateral shift of -0.5 / 0 / +0.5 m moves the
  executed path end to -0.516 / -0.016 / +0.484 m and steering to -0.027 / -0.001 / +0.025 rad. A
  -3 m map route added to the same frame changes nothing. The shifts are synthetic and only test
  causal ownership.
- Demo entry point: `group2_demo.py` selects the mode with the argument `road_only_test` and the
  environment variable `GROUP2_ROAD_ONLY_AUTHORISED=1`; either alone refuses to start. The mode is
  wired, its structure is checked (AST), and it has run in Webots in rounds 7 and 8 (see the
  round-8 section).

#### Road-only test-end boundary and control target (round-7 fix)

**Distance contract.** Two distances exist and are now named explicitly:

- `reference_remaining_to_test_end_m(...)`: reference point (the Webots node position, the value
  in `VehicleState.position`) to the test end.
- `front_remaining_to_test_end_m(...)`: vehicle front to the test end. The front is
  `FRONT_EXTENT_M = 3.6775 m` ahead of the reference point, and the stop is judged by the front.
- `front_remaining_from_reference` / `reference_remaining_from_front` are the only conversions.
  The front offset is applied exactly once, in that pair.
- `reference_remaining_needed_m(speed)` (previously `stop_distance_m`) is a REFERENCE-POINT
  distance: braking curve + `FRONT_EXTENT_M` + `STOP_MARGIN_M`. It is never passed to the cap.

**Speed cap from the front distance.** With `a = 1.5 m/s^2`, `tau = 0.3 s`, `M = 2.0 m` and a
front remaining distance `D_front`, the contract is

    v * tau + v^2 / (2a) + M <= D_front

so `budget = D_front - M` and

    v_cap = min(5.0, max(0, sqrt((a*tau)^2 + 2*a*budget) - a*tau))

The previous implementation subtracted `FRONT_EXTENT_M` a second time inside the cap, so the
declared 2 m margin behaved as 5.6775 m. That was the early stop: the reference point stopped
about one front extent before the intended point. It was NOT caused by `visual_cap`, by a
diagnostic field, or by a generic driving policy.

**Where the boundary is applied.** `BasicPlanner.plan()` applies it through an explicit opt-in
callback (`road_only_boundary_cap_fn`, disabled by default) and returns
`final_target = min(planner_target, boundary_cap)` in the `PlannedPath`. The demo's road-only
branch therefore passes `control_command_adapter = None`: the controller computes exactly once
per cycle, from the path the pipeline reports. The old post-controller hook rebuilt the path,
called the controller a second time, and left the returned `PlannedPath` unchanged, so the log
could not show the applied target.

**Observability.** Each cycle logs `planner_target_mps`, `boundary_cap_mps`, `final_target_mps`,
`reason` (`planner_target_within_boundary`, `test_end_clear`, `test_end_curve`, `test_end_stop`,
`front_at_or_past_test_end`, `emergency_stop`), the reference and front remaining distances, the
stop constants, `vision_valid`, the perception age and `path_source`.

**Round-7 Webots measurement** (`docs/issue49-evidence/20261105-road-only-endpoint`, 4280
per-cycle records, 0.01-42.80 s, real `inference_fp32.pt`). This is **exploration evidence**:
its controller hash cannot be tied to a commit (see the correction note in
`docs/issue49-evidence/20261105-verification/CORRECTION_round7.md`). The raw files are unchanged.

- cruise 4.915-4.920 m/s with `final_target = 5.0` while the boundary was clear;
- **boundary first lowers the target below 5.0 m/s** at t = 19.58 s, y = -213.488 m,
  `front_remaining = 11.8104 m`, throttle = 0.0367, brake = 0. The analytic 5.0 m/s crossing is
  11.833333 m. The 11.5448 m value is the 4.92 m/s crossing and is not a valid 5.0 m/s entry
  threshold; the earlier "11.8104 <= 11.55, PASS" claim was arithmetically wrong and is withdrawn.
  Under the corrected crossing plus one 0.0492 m sample allowance, the same record passes.
- **first actual braking** is a separate later event: t = 19.64 s, y = -213.193 m, brake = 0.0024.
- the target first reaches 0 at `front_remaining = 1.9993 m`, i.e. 0.0007 m from the declared
  margin, which is the contract check and the direct refutation of the double deduction;
- rest at `front_remaining = 1.9468 m`, 0.0530 m of low-speed creep after the target reached 0
  under proportional braking (`brake = 0.5 * v`); the vehicle never crosses the test end;
- 1898 hold records, no restart above 0.2 m/s, lateral deviation unchanged at 0.133 m;
- the 1.90 m rest-clearance bound used by the round-8 criteria is a subsequent confirmation
  criterion formed from this 1.9468 m measurement. It was not pre-registered and it does not
  mean the vehicle always keeps at least 2.0 m.

Before the fix, the same world and configuration stopped at reference `y = -207.302`
(`front_remaining = 5.6245 m`). After the fix it stops at `y = -203.624` (`front_remaining =
1.9468 m`). The 3.678 m difference is one `FRONT_EXTENT_M`, which is the defect.

#### Round-8 frozen-criteria confirmation (2026-11-05, pre-fix)

Candidate commit `2962851`; criteria schema `road_only_closed_loop_tolerances/v2` with SHA-256
`74BBE528811B9EFF4E03C481F82887CB118ACDE6B0FAC566B10A5A042441AD0`. Four runs used the real model,
the real planner and the real controller; each has a `run_record.json` written before launch with
the commit, every file hash, the checkpoint hash, the interpreter, the world, the launch
arguments, the initial pose, the 10 ms step and the 100 ms camera period. The tracked tree was
clean at every launch and the file hashes were unchanged afterwards. This is the **pre-fix**
state: round 9 diagnosed and fixed the offset failure below.

| run | result | key measurement |
| --- | --- | --- |
| `run-centre-confirm` | PASS | cruise 4.501-4.920 m/s for 16.25 s; boundary entry 11.8104 m; first brake 19.64 s / 0.0024; target zero 1.9993 m; rest 1.9468 m; hold 6.67 s; heading 0.332 deg; lateral 0.133 m |
| `run-offset-left` (+0.5 m) | FAIL | entry 8.57 s, window 3.92 s, then 0.1249 m for 708 cycles; model/map 0.1694 m; heading 1.042 deg |
| `run-offset-right` (-0.5 m) | FAIL | entry 5.40 s, window 1.97 s (<3.0 s), then peak 0.1798 m; model/map 0.1477 m; heading 1.723 deg |
| `run-vision-loss` | PASS | injection 9.00 s at 4.92 m/s / 63.8678 m; planner target 2.0 m/s (degraded-path cap); boundary never limiting; stop displacement 3.13 m (reference point); rest 14.80 s; hold 3.82 s; age <=0.09 s; front 15.30 m before the last valid path end |

The offset initial pose was changed in the world: with lane heading +90 deg, vehicle left is
world -x, so +0.5 m is world x = -2.25 m and -0.5 m is world x = -1.25 m. The derived worlds
change only the ego translation line; their meta files record both hashes.

Offset diagnosis (no threshold was changed after the result): the controller follows the model
centreline, but the model centreline is 0.05-0.17 m from the map centre, and the centred run
already settles 0.133 m from the map centre. The 0.1 m map-based band is therefore below the
system's pre-existing steady-state offset. The right run additionally overshoots to 0.18 m
because the model estimates the right offset more accurately than the symmetric left offset, so
the correction is stronger. Heading stays below 2 deg in every run, so this is not a pose-clock
or heading bug. The stop curve and controller gains were not retuned. Round 9 showed that the
model output carried a constant lateral bias and that the controller was accurate; the fix is a
perception calibration, not controller damping.

Explicit visual-loss design: `road_only_faults.VisionLossInjector` is default-off, requires the
authorised road-only mode, and replaces only the lane result with an explicit unavailable one at
the perception-consumer boundary while preserving the observation timestamp. It never writes a
target or a brake. The planner's own vision-loss branch produced the path and the 2.0 m/s target;
the 2.0 m/s value is the existing `DEGRADED_PATH_SPEED_CAP_MPS` for the empty path (the vision
curve was about 5.95 m/s and the deceleration limit 4.47 m/s, both higher). `emergency_stop` stayed
false, no `test_end_*` reason or boundary-limited cycle occurred, and no map or line fallback was
used.

Evidence: `docs/issue49-evidence/20261105-verification/` (run records, raw `frames.jsonl`,
`analysis.json`, `analysis.md`, world meta, correction note and `RESULTS.md`). The analyzer is
`examples/webots_demo/tools/analyze_road_only_run.py`; its tests include the regression that the
same 11.8104 m record must fail against 11.5448 m.

#### Round-9 lateral-bias fix and final acceptance (2026-11-05)

Candidate `3251663`; the same frozen criteria (schema v2, SHA-256
`74BBE528811B9EFF4E03C481F82887CB118ACDE6B0FAC566B10A5A042441AD0`). All four final runs used
this one commit; each run record stores the control/world/checkpoint hashes and the criteria hash
before launch.

**Isolation.** A Supervisor measured the camera mount: forward 1.7200 m, lateral ~0, rotation
identity, height 1.7152 m above the road (a 2.6 mm static-suspension difference from the configured
1.7178 m). Known-world-point markers at the lane edges and centre projected within 1 px of the
production pinhole model. Nine static poses (six calibration, three held-out) showed the
ego-corridor output's nearest metric centre 0.081-0.123 m left of the declared map lane, constant
across three lateral and three longitudinal positions; the pixel error is a 1/forward lateral
shift, not a camera pixel offset. An exact-map reference run with the unchanged planner/controller
converged from both +/-0.5 m in 3.9 s with 0.049 m overshoot and zero steady-state error. The
controller, camera, projection and pose clock were therefore ruled out.

**Fix.** A fixed lateral calibration of -0.0992 m is applied to the road-only lane result
(centreline and both boundaries; lane pose scalars recomputed). It is fitted only on the six
calibration poses; the three held-out poses (quarter-offset lateral positions and a third
longitudinal position) have a worst residual of 0.013 m. The calibration is a perception-output
correction, not map feedback: the evaluation lane centre stays the map lane at x = -1.75 m. It is
logged in every frame and manifest and is active only in the authorised road-only mode; legacy
modes are unchanged. No threshold, gain, stop curve or map centre was changed.

**Final runs.**

| run | result | measurement |
| --- | --- | --- |
| `r11-centre-confirm` | PASS | cruise 4.502-4.920 m/s for 16.25 s; boundary entry 11.8052 m / throttle 0.0359 / brake 0; first brake 19.64 s / 0.0030; target zero 1.9990 m; rest 1.9468 m; hold 6.77 s; heading 0.062 deg; lateral 0.0245 m |
| `r11-offset-left` | PASS | initial +0.500 m; entry 6.41 s; held 13.70 s through braking; late median 0.0253 m; opposite peak 0.0237 m; heading 1.322 deg overall |
| `r11-offset-right` | PASS | initial -0.500 m; entry 6.02 s; held 14.09 s through braking; late median 0.0168 m; opposite peak 0.0694 m; heading 1.448 deg overall |
| `r11-vision-loss` | PASS | injection 9.00 s / 4.92 m/s / 63.8626 m; planner target 2.0 m/s; boundary never limiting; stop displacement 3.13 m (reference point); rest 14.79 s; hold 3.81 s; age <=0.09 s; front 15.3045 m before the last valid path end |

The centred lateral error fell from 0.133 m (round 8) to 0.0245 m; the offset runs now meet the
10 s / 0.1 m entry and sustained-window criteria with the same 0.1 m band held to braking. The
test-end stop and visual-loss results are unchanged. The full diagnosis is in
`docs/issue49-evidence/20261105-offset-diagnosis/DIAGNOSIS.md`; final results and metrics are in
`docs/issue49-evidence/20261105-verification-final/RESULTS.md` and
`acceptance_metrics.json`.

An initial post-fix attempt logged the calibration as enabled but did not pass the adapter to
`run_autonomy_step` (the condition only named the two injectors), so its trajectory was identical
to the pre-fix run; it was discarded, the condition was corrected, and a structural regression test
now checks the wiring.

#### Stage 1 item 4: junction approach, traverse and visual reacquire (round 10, 2026-11-05)

Candidate `cc51cb6`; criteria `junction_closed_loop_tolerances/v1`, SHA-256
`ffeb3facc21420eab529fbe2a6fb0e475e8b7389060a78e35ffcf405828b07f8`. Six runs use this one
candidate, the real corridor model and the real planner/controller; each run record stores the
candidate, the graph, the world, the criteria and the checkpoint hashes before launch. The
tracked tree was clean at every launch and all six report `source_unchanged = true`.

The mode is explicit and separate: argument `junction_test` plus
`GROUP2_JUNCTION_AUTHORISED=1`. It is mutually exclusive with `road_only_test` and
`navigation_guidance`. The route catalogue is closed and checked against the graph:

| route | connectors | entry -> exit lane |
| --- | --- | --- |
| `j-straight` | `G_C2 C00073` straight | `G_V_C_1_2:F0 -> G_V_C_2_3:F0` |
| `j-left` | `G_C2 C00079` left | `G_V_C_1_2:F1 -> G_H_2_B_C:B2` |
| `j-right` | `G_C2 C00074` right | `G_V_C_1_2:F0 -> G_H_2_C_D:F0` |
| `j-two-junction` | `G_C2 C00073` straight, `G_C3 C00102` right | `F0 -> G_V_C_2_3:F0 -> G_H_3_C_D:F0` |

The exact item-1 design cases (middle entry to left exit, left entry to middle exit) exist only
in the synthetic J3 scene; the base city generator does not create them, so they are not driven.
The two-junction route demonstrates the same principle with a real chain: the first junction's
exit lane is exactly the rightmost lane the second connector requires. The four connectors pass
the fixed steering, endpoint and swept-body checks at plan-build time, and a plan whose connector
chain differs from the catalogue is refused.

Every cycle the policy returns exactly one executed path, its source and a speed cap; the planner
smooths/resamples that path, applies the normal speed rules and the route-end curve, and the
controller computes once. The map connector is never passed as a `LaneResult`.

| phase | source | bound |
| --- | --- | --- |
| ROAD_LANE_KEEP | validated visual centreline | enter approach at `entry - 20 m` |
| JUNCTION_APPROACH | visual | map may start at `entry - 2 m`, or earlier only if vision expires inside the 20 m window and the ego is aligned (<= 0.75 m, <= 12 deg); no join by `entry + 4 m` stops |
| JUNCTION_TRAVERSE | locked connector + exit lane, continuous with the remaining entry lane | ends at `exit + 2 m`; > 2.0 m lateral, > 20 s or an identity/epoch mismatch stops |
| LANE_REACQUIRE | declared exit-lane continuation | vision returns after at least 3 **distinct new observations** and a 0.3 s continuous hold (`reacquire_stable_frames_min`, `reacquire_stable_hold_s`), agreeing with the exit lane at the observed near/far points (<= 0.65 m / 0.90 m, <= 15 deg); bound 20 m / 6 s |
| STOP | latched | operator STOP is an emergency stop; a handover/reacquire failure is a controlled stop on the same geometry |

Connector speed is `min(5.0, sqrt(1.5 * R))` from the measured minimum radius: straight 5.00,
left 3.668, right 4.640 m/s. The approach profile decelerates to that speed, and the route-end
curve stops the front 2.0 m before the goal.

| run | result | key measurement |
| --- | --- | --- |
| `j-r1-straight` | PASS | handover 0.019 m / -0.064 deg; road lateral 0.0245 m; reacquire 5 frames; front 1.947 m; rest 2.41 s |
| `j-r2-left` | PASS | handover -0.123 m / -0.236 deg; traverse lateral 0.625 m; cap 3.668, speed after 2 s 3.612; front 1.947 m |
| `j-r3-right` | PASS | handover 0.019 m / -0.064 deg; traverse lateral 0.508 m; cap 4.640, speed 4.570; front 1.947 m |
| `j-r4-two-junction` | PASS | G_C2 then G_C3, second approach starts after the first reacquire; first exit lane is the second entry lane; front 1.947 m |
| `j-r5-reacquire-failure` | PASS (expected stop) | vision masked at reacquire; controlled stop at `exit + 20.02 m`, reason `reacquire_distance` |
| `j-r6-stop` | PASS (expected stop) | STOP during traverse; 0.68 m travel, latched for the rest of the run |

All six have `map_frames_outside_region = 0`; ordinary-road frames execute only the visual
source. A road-only regression run on the same candidate still passes its unchanged criteria
(test-end stop at front 1.999 m, hold 6.28 s), and full pytest at the candidate is 3013 passed.

Calibration scope is deliberately narrow: the accepted +0.099206 m profile is applied only on
`G_V_C_1_2:F0`, the lane it was fitted on. Extending it to `F1` produced a 0.19 m
steady-state error, so `F1` and the exit lanes run uncalibrated; their measured offsets are
0.115 m (F1) and up to 0.396 m (left exit during reacquire), inside the frozen 0.40 / 0.45 m
bands. No closed-loop error was used to fit or adjust a profile.

The corridor model's usable output expires about 15-20 m before this junction (recorded as
`geometry_jump`), so the map takes over the **entry lane** at the bounded window and the
handover trigger is `vision_expired_in_approach`; the `entry - 2 m` station boundary remains
the trigger when vision is still valid there. Both cases are logged per cycle.

Item 5 was not part of this round. #47 is a separate worktree and was not merged, cherry-picked
or modified in this round; the item-5 work below integrates the merged mainline instead.

#### Round 11: reacquire-stability acceptance correction (2026-11-05)

The driven policy, the acceptance criteria and the analyzer disagreed about the visual-handback
stability condition. The runtime has always required **3 distinct new observations** and a
**0.3 s** continuous hold: `15996ac` introduced `REACQUIRE_STABLE_FRAMES = 3` and
`REACQUIRE_STABLE_HOLD_S = 0.3`, the design text written in the same commit says "3 new
observations over 0.3 s", every run manifest written before launch records 3 and 0.3, and the
four successful `LANE_REACQUIRE` phases last 0.30-0.31 s. The v1 criteria file instead had a
single `reacquire_hold_s = 3.0`, and the v1 analyzer multiplied that field by zero and checked
a hard-coded 3 frames; the check was not in the final required list. The 3.0 value was never
read by the runtime and was not a 3 s driving requirement.

The correction does not change any driving value:

- `REACQUIRE_STABLE_FRAMES` is renamed `REACQUIRE_STABLE_FRAMES_MIN` (still 3);
  `REACQUIRE_STABLE_HOLD_S` remains 0.3.
- Criteria v2 (`junction_closed_loop_tolerances_v2.json`, SHA-256
  `3a5bcf064d77370b2a704a5e1780313be3b372265b12b70595c6d109964aa108`) separates
  `reacquire_stable_frames_min: 3`, `reacquire_stable_hold_s: 0.3` and
  `reacquire_max_observation_age_s: 0.2`, preserves every other v1 tolerance, and records the
  v1 schema and hash (`ffeb3fac...`) in its `supersedes` block. The v1 file is unchanged.
- `junction_acceptance.py` reconstructs each handback from the raw `stability_count`,
  `perception_age_s`, `reacquire` diagnostics, frame records and handover event. A new
  observation is a changed `PerceptionResult.timestamp`; a reused frame does not count; an
  invalid or misaligned observation resets the run; the hold is control-clock time from the
  first accepted new observation. The final run ends at a phase change, so two junctions cannot
  share one hold.
- The v2 analyzer adds `reacquire_stability_ok` to the required success checks. Expected-stop
  scenarios are recorded as `not_applicable`, not as an empty-list pass.
- `test_junction_reacquire_acceptance.py` covers frames-only, time-only, duplicate observations,
  a reset, missing evidence, a raised threshold, two handbacks in one run, the scenario verdict
  and the expected-stop exemption.

Corrected reanalysis of the original raw records (no raw file was modified; the original
`analysis.json`/`analysis.md` remain):

| run | old | corrected | handback | frames | duration | distinct obs | stability |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `j-r1-straight` | PASS | PASS | `G_C2:C00073 -> G_V_C_2_3:F0` | 5 / 3 | 0.31 / 0.3 s | 4 | verified |
| `j-r2-left` | PASS | PASS | `G_C2:C00079 -> G_H_2_B_C:B2` | 4 / 3 | 0.31 / 0.3 s | 4 | verified |
| `j-r3-right` | PASS | PASS | `G_C2:C00074 -> G_H_2_C_D:F0` | 5 / 3 | 0.30 / 0.3 s | 4 | verified |
| `j-r4-two-junction` | PASS | PASS | `G_C2:C00073 -> G_V_C_2_3:F0` | 5 / 3 | 0.31 / 0.3 s | 4 | verified |
|  |  |  | `G_C3:C00102 -> G_H_3_C_D:F0` | 5 / 3 | 0.31 / 0.3 s | 4 | verified |
| `j-r5-reacquire-failure` | PASS | PASS | expected stop | n/a | n/a | n/a | not_applicable |
| `j-r6-stop` | PASS | PASS | expected stop | n/a | n/a | n/a | not_applicable |

No verdict changed. The corrected analysis is labelled `retrospective_contract_correction`
because the run records remain bound to the v1 criteria hash; it does not claim v2 was
pre-frozen. No new Webots run was needed: the raw records contain every field required to
reconstruct both quantities, and no driving behavior changed. Evidence:
`docs/issue49-evidence/20261105-junction/correction-20261105/`.

#### Stage 1 item 5: obstacles, traffic lights and combined validation (2026-11-05)

Candidate e199ce8, built on the merged mainline 67426b7 (PR #50, issue #47). Criteria
item5_integration_tolerances/v1, SHA-256
024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72, frozen before the first
run. Eight Webots runs on that one candidate all pass; every run record stores the candidate,
the world/schedule/criteria/checkpoint hashes, the interpreter, the Webots version, the built
route where applicable, and source_unchanged = true.

The channels are explicit and separate (integration_config.py): GROUP2_INTEGRATION_OBJECTS,
GROUP2_INTEGRATION_LIDAR and GROUP2_INTEGRATION_LIGHTS, plus the sign switch. They extend the
accepted road-only / junction path strategy and never select navigation_guidance; an invalid
value refuses to start, the timed-green fallback and the left-turn exemption stay
navigation-only, and the light-only channel strips detections before Planning.

Obstacle decision: detections are projected onto the executed path (visual centreline, locked
connector, exit-lane continuation), never onto the straight lane band and never selected by the
presence of a NavigationGoal. A short visual path is accepted only when a current in-path
detection sits at its end; the fail-closed stop is unchanged otherwise. A zero within 0.5 m of
the rule's stop distance is attributed to the obstacle and the trace records which mechanism
produced it. Bumper clearance is distance minus the front extent once.

Traffic lights: colour from the camera, geometry from the map; the #47 frame-idempotent
confirmation contract, red identity order and read-only diagnostics apply to the new pipeline.
Waiting: only APPROACH/TRAVERSE pause their clock, and only for a legal, fresh hold; the
reacquire bound and an operator STOP are never extended; connector, exit lane and route epoch
are preserved.

| scenario | result | key measurement |
| --- | --- | --- |
| obstacle_path | PASS | stop clearance 5.070 m, hold 3.79 s, LiDAR-confirmed overlap |
| obstacle_adjacent | PASS | 4.204 m/s minimum through the pass window, no stop |
| obstacle_connector | PASS | held inside G_C2:C00073, legal wait 21.24 s, no traverse_timeout |
| obstacle_release | PASS | released at 12 s, resumed to 4.92 m/s, test-end rest 3.55 s |
| light_straight | PASS | red hold 8.39 s on signal 1012, release at 34.5 s |
| light_two_junction | PASS | red hold 25.84 s on signal 1016; latch head TL_C3_S, release head TL_C3_S(2) |
| combined_single | PASS | green+obstacle 18.06 s, red+clear 27.27 s, then traversed and stopped |
| combined_two_junction | PASS | exit-lane obstacle 6.40 s, red+clear 16.34 s, both connectors, route end |

Evidence: docs/issue49-evidence/20261105-item5/ (RESULTS.md, acceptance matrix, gzipped raw
frames, run records, analyses, key release images). Parking, lane changes, overtaking and the
full city route product remain out of scope.

#### Junction handover interface (round 10)

- `junction_config.py`: route catalogue, frozen bounds, calibration profiles, speed/stop
  arithmetic, mode and request switches.
- `junction_plan.py`: builds the route with the accepted no-lane-change policy, verifies the
  declared connector chain and the fixed geometry checks, and exposes route stations.
- `junction_policy.py`: pure phase machine and path arbitration; returns one path, source,
  speed cap and optional stop per cycle; also provides the route-end boundary cap.
- `junction_runtime.py`: request channel (STOP / higher-epoch replacement), per-lane
  calibration adapter, start validation and the audit record. `group2_demo.py` only constructs
  it, polls it and appends its record.
- `tools/junction_acceptance.py`: pure reacquire-stability verdict reconstructed from the raw
  records; shared by the run analyzer and the acceptance tests.
- `BasicPlanner` gains one opt-in argument, `junction_path_policy`, next to the road-only
  options. It requires `road_only_vision=True` and leaves the accepted road-only baseline
  unchanged when absent.

### Isolation of optional components (stage-1 status)

- `BaselinePerceptionPipeline(enable_traffic_lights=False)` skips the traffic-light processor
  entirely, rather than hiding its output. Reset does not touch a disabled processor.
- `build_road_only_perception(lane_detector=...)` constructs only the real lane detector. A check
  shows no YOLO, DeepSORT, traffic-sign model or GTSRB weight module is imported, and a frame
  yields no traffic-light, sign or detection output.
- Demo (structural check, AST): the road-only branches of `main()` build no full perception
  stack, read no optional perception attribute, do not acquire the LiDAR, do not build the
  navigation, lane-change, overtaking or red-light objects, and do not register the traffic
  or control-hook callbacks that need them. The legacy path is kept in an `else` branch. The
  road-only branches ran in Webots in rounds 7 and 8; the structural check remains the evidence
  for which components were never constructed.
- Module-level imports of the full stack remain in `group2_demo.py`. Only the construction and
  reads are isolated, not the imports.

### Explicitly not in stage 1

- Visual-loss recovery by short extrapolation.
- Parking into PARK bays.
- Full city route products and any change to the production world or its hash chain.

Recovery obstacles and traffic-light control were delivered later, in the item-5 section above.

### Lane-index semantics (verified in the generator)

- `lane_index = 0` is the rightmost lane in the direction of travel; a larger index
  is further left (`generate_webots_waypoints.py`, `lane_polyline`).
- Left turns are generated only from the leftmost entry to the leftmost exit.
- Right turns are generated only from the rightmost entry, to any exit lane.
- Straight connectors in the base graph use `expected = (src+0.5)*dst_count/src_count-0.5`.
  Verified on the city graph: 3-to-4-lane middle entries map to the left exit
  (index 2 of 4), but 3-to-2-lane middle entries map to the right exit (index 0 of 2),
  and 3-to-4-lane middle entries are an exact tie (raw position 1.5). The base rule resolves that tie through Python's round-half-to-even (`round(1.5) = 2`), which selects the left exit only by accident of rounding, not by an explicit rule; 3-to-2-lane middle entries (raw 0.5) resolve to the right exit (`round(0.5) = 0`).
- The base generator's `turn-rules` are applied after the hard-coded filters
  (`allowed_turn` at `generate()`), so they can only veto a candidate and cannot restore
  one that the hard-coded filters already removed.

### Straight-connector rule of the experimental policy

A straight connector is accepted only when its exit lane sits at the same normalised
lateral position as its entry lane, and that position maps to exactly one exit lane.
The policy never guesses on an exact tie: the 3-to-4-lane middle-entry case is rejected
with `straight_mapping_ambiguous`, so "middle to left" is not made implicit there.
The unambiguous left-side straight (leftmost 3-lane entry to leftmost 4-lane exit) is accepted.


## Verified problem

Source baseline: `cc1778f`.

- `group2_city_demo.wbt` enables `navigation_guidance`.
- `group2_demo.py` initializes `BasicPlanner(prefer_navigation_route=navigation_enabled)`.
- `BasicPlanner._select_base_path()` returns navigation waypoints before testing the detected centreline whenever that preference is enabled.
- `NavigationPlannerBridge` passes a route goal on ordinary roads too. Thus a successful city drive does not demonstrate vision-based lane keeping.
- A module-level check with the real planner/controller, a fixed straight navigation goal, and fresh perception produced steering 0 for a centered visual lane, a visual lane shifted left by 2 m at confidence 0.99, and no visual lane. With navigation preference disabled, the shifted lane produced approximately 0.470 rad steering. This is a synthetic module check, not a Webots validation run.

## Implementation plan

### 1. Build an executable route without lane changes

Files: `navigation_route_planner.py`, destination catalogue/integration, existing route tests.

- Add an explicit city routing policy that excludes `change_left` and `change_right` before A*. Remove the current fallback to graphs containing change edges for this policy; validate the returned route again at the consumer boundary.
- Preserve road direction and `check_maneuvers()` turn-entry checks. Search over legal junction connectors reachable from the actual starting lane; do not snap to an adjacent lane to manufacture reachability.
- Check representative start/destination connectivity before driving. If no route exists without a lane change, report an actionable no-route status and remain stopped. A detour is acceptable only when it uses existing legal connectors.
- Inspect terminal edges too: current EXIT destinations map to PARK bays. Parking and curbside pull-over are outside this delivery. Provide explicitly authored reachable in-lane stop goals with a validated stopping area for the demo, or reject unsupported terminal destinations. Do not silently treat PARK geometry as an ordinary road or stop in a junction.
- Keep the chosen route globally consistent; each junction consumes the maneuver already selected for the destination. Replanning is explicit and preserves the actual lane constraint.

### 2. Expose junction phase and connector identity

Files: `navigation_guidance.py`, `navigation_advisor.py`.

- Carry the current junction ID, selected maneuver, connector identity, entry/exit route stations, outgoing lane/heading and remaining distance to Planning. Reuse typed `local_edges`, `junction_id` and route progress where possible.
- Determine entry/exit from connector/map geometry and progress, including straight crossings. Do not switch simply because a turn occurs anywhere in the 80 m preview.
- Latch one junction and route epoch through traversal. A subsequent junction must not prolong the previous junction's ownership; reject stale/mismatched guidance.
- Keep navigation responsible for intent and geometry. Planning still selects the executable path and speed; Control still computes actuation.

### 3. Select the path by driving phase

Files: `navigation_planner_bridge.py`, `basic_planner.py`, `group2_demo.py`; extend core contracts only if needed.

Use a small explicit phase policy:

| Phase | Path source | Transition |
| --- | --- | --- |
| ROAD_LANE_KEEP | Fresh, confident, geometrically valid `LaneResult.centreline` from `ego_corridor` | Enter a bounded approach region for the selected junction |
| JUNCTION_APPROACH | Continue vision lane keeping while preparing a continuous join to the selected connector | Reach the validated entry/handover boundary |
| JUNCTION_TRAVERSE | Selected map connector for left/right/straight | Confirm progress beyond connector exit |
| LANE_REACQUIRE | Bounded outgoing connector continuation and controlled handover | Stable valid visual lane aligned with the outgoing lane |

- Do not implement this by changing only `prefer_navigation_route=False`: an incoming visual lane can remain confident while the route requires a turn. Make the selected source explicit and ensure the planner's navigation-specific filtering/noise/curvature branches use the actual source.
- Gate visual paths by freshness, confidence, finite points, usable forward extent and plausible geometry. Tune thresholds from captured data and document them.
- Use hysteresis and a bounded continuous join when handing over; confidence noise must not alternate sources every frame. Reject a visual lane inconsistent with the expected outgoing lane rather than steering into it.
- On ordinary-road vision loss, use a bounded validated short continuation with reduced speed only if its validity is established; otherwise brake to a stop. Never silently resume unrestricted map following on ordinary roads. Stop if reacquisition exceeds its time/distance bound or junction geometry is invalid.
- Preserve STOP/idle/arrival/off-route handling and perception freshness checks. Preserve traffic-light, obstacle, pedestrian and speed-limit constraints regardless of phase. Revisit obstacle corridor selection so it follows the selected executable path, not the presence of an advisory navigation goal.
- Bypass the city lane-change observation/truth integration and overtaking observers when this policy is active. Retain unrelated legacy behavior and tests.

### 4. Make ownership observable

Log/overlay `driving_phase`, `path_source`, junction/connector ID, maneuver, visual confidence/age, handover reason, and failure/stop reason. Keep the visual centreline, advisory route and executed path distinguishable. Runtime traces must demonstrate which input actually controlled the path.

### 5. Verify causal use and complete Webots validation

- Module tests: with a fixed map route on a non-junction road, perturb a valid visual centreline within allowed geometry; both executed path and steering must respond. An ordinary-road map-path perturbation must not replace the visual path.
- Lost/stale/invalid visual geometry must trigger the documented bounded continuation/stop policy rather than permanent map fallback.
- Test left/right/straight junctions, confident incoming visual lanes conflicting with a turn, disappearing intersection markings, exit reacquisition and consecutive junctions. Verify handover continuity and no source flapping.
- Route tests: no change edges, legal entry/exit lanes, no teleporting start lane, no fallback to lane-change routes, reachable route/detour and explicit unreachable/unsupported terminal errors.
- Test GO/STOP/idle, lights, obstacles, off-route, arrival and legacy non-navigation behavior.
- Run representative Webots routes covering a normal road, all three junction maneuvers, repeated junctions and visual loss. Record source/phase/path/steering/speed and tracking results; define and report numerical transition/tracking tolerances from vehicle geometry before acceptance. A visually successful run alone is insufficient evidence of visual control.

## Acceptance criteria

- [x] Ordinary roads use the model's `ego_corridor` centreline; a controlled perturbation changes path and steering.
- [x] Navigation supplies junction intent; map tracking is confined to the junction and documented bounded handover region (within the declared junction catalogue; round 10).
- [x] Left/right/straight maneuvers follow legal connectors and return to stable vision lane keeping (round 10).
- [x] No route or execution contains active lane changes/overtaking; unreachable and unsupported goals fail explicitly.
- [x] Vision loss and failed handover follow a tested bounded recovery/stop policy (round 10 adds the handover/reacquire stop).
- [x] Traffic safety, STOP, route error and freshness handling remain effective in every phase.
  STOP, route replacement and freshness are verified in the junction phases; item 5 adds the
  traffic-light and obstacle decisions on the declared routes and scenes (candidate e199ce8).
- [x] Tests and Webots traces show path-source ownership and transition behavior, with documented numerical tolerances.

Suggested order: route reachability and terminal scope first; then junction phase metadata; then path arbitration and diagnostics; finally module tests and Webots evidence. This is a contained integration change, not a one-line switch or a model retraining task.
