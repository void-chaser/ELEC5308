# Issue #49 stage-1 round-8 verification results

> **Superseded for acceptance** by `docs/issue49-evidence/20261105-verification-final/RESULTS.md` after the round-9 perception calibration. This file remains the pre-fix evidence and is not rewritten.


Candidate code under test: 2962851831730ce26eb35cee8c8c27dd6d3f06f3
(branch feat/issue49-vision-road-foundation, clean tracked tree at every launch).
Frozen criteria: examples/webots_demo/scenarios/road_only_closed_loop_tolerances.json,
schema road_only_closed_loop_tolerances/v2, SHA-256
74BBE528811B9EFF4E03C481F82887CB118ACDE6B0FAC566B10A5A042441AD0.

Each run record stores the candidate commit, the criteria hash, every controller / planner /
pipeline / world hash, the lane checkpoint hash, the runtime.ini interpreter, the Webots version,
the launch arguments, the initial pose, the simulation step and the camera period. The files were
hashed again after each run and source_unchanged is true for all four runs.

| run | kind | world | records | sim time | analyzer |
| --- | --- | --- | --- | --- | --- |
| r8-centre-confirm | centred | group2_road_only_test.wbt | 3029 | 0.01-30.29 s | PASS |
| r8-offset-left | offset_left (+0.5 m, world x -2.25) | group2_road_only_offset_left.wbt | 3019 | 0.01-30.19 s | FAIL |
| r8-offset-right | offset_right (-0.5 m, world x -1.25) | group2_road_only_offset_right.wbt | 3099 | 0.01-30.99 s | FAIL |
| r8-vision-loss | vision_loss | group2_road_only_test.wbt | 1480 | 0.01-14.80 s | PASS |

Setup note: the first offset-left launch pointed Webots at a world copied under
docs/issue49-evidence/20261105-verification/worlds. Webots produced no frames and no controller
records because the world's relative resources resolve from the world file's directory. That empty
output directory was removed, the offset worlds were regenerated beside the base world in
examples/webots_demo/worlds, and the runs above used those paths. No frames from the failed launch
were appended, and the run id was reused only after the empty output was deleted.

All four runs use the real lane model checkpoints/road_perception/inference_fp32.pt
(SHA-256 D370D51BDAE851A97DC3A53E02D45104669E5EC78F4235A6FF6D9F9C6462E19A), the real planner
and the real controller. No model weight or route was changed.

## 1. Centred start and test-end stop (confirmation run)

* cruise 4.501-4.920 m/s from 3.32 s to 19.57 s (16.25 s), final target 5.0 while clear;
* boundary first lowers the target at t = 19.58 s, y = -213.488 m, front_remaining 11.8104 m,
  throttle 0.0367, brake 0.0, final target 4.9937;
* first actual braking at t = 19.64 s, y = -213.193 m, brake 0.0024;
* target first reaches zero at t = 23.26 s, y = -203.677 m, front_remaining 1.9993 m
  (0.0007 m from the 2.0 m margin), speed 0.234 m/s;
* rest at t = 30.29 s, y = -203.624 m, front_remaining 1.9468 m, speed 0, 6.67 s hold,
  no restart, minimum front distance 1.9468 m;
* heading error 0.332 deg maximum over the cruise window; lateral error 0.133 m maximum;
* control target rule final == min(planner, boundary) on all 3029 records, 0 violations.

The prior round's stop measurement is reproduced exactly. The 0.053 m creep is unchanged; no stop
curve or controller gain was modified.

## 2. Small-offset convergence (both fail)

The initial pose was changed in the world, not the centreline. With the lane heading at +90 deg,
vehicle left is world -x: offset_left +0.5 m is x = -2.25 m, offset_right -0.5 m is x = -1.25 m.
The derived worlds differ from the base world only in the ego translation line; see the sidecar
meta files and the derivation tool.

Left run:
* initial lateral error +0.500 m (left), entry into the +/-0.1 m band at 8.57 s, held 3.92 s
  (the frozen 10 s / 3.0 s entry and sustained-window check passes);
* after that window the error rises again and stays outside 0.1 m for 708 cycles, maximum
  0.1249 m. The persistence check fails;
* maximum heading error 1.042 deg over the run, 0.221 deg in the sustained window (inside 5 deg);
* model centreline versus map centre: maximum 0.1694 m over 3010 covered cycles.

Right run:
* initial lateral error -0.500 m (right), entry at 5.40 s, but the +/-0.1 m band is held only
  1.97 s (< 3.0 s), then the vehicle overshoots to +0.1798 m and settles near +0.115 m.
  Both the frozen sustained-window check and the persistence check fail;
* maximum heading error 1.723 deg over the run, 1.545 deg in the 1.97 s window (inside 5 deg);
* model centreline versus map centre: maximum 0.1477 m over 3090 covered cycles.

Diagnosis:
* This is not a parking-curve defect. The stop formula, the target-zero margin and the rest
  position are identical in all four runs and pass in the centred run.
* The controller tracks the model centreline: the model lateral offset is mostly within about
  0.05 m of the vehicle, while the map centre is 0.12-0.13 m away. The same +0.125 to +0.133 m
  map offset is present in the centred run and in the exploration run. The 0.1 m map-based band
  is below this pre-existing steady-state offset.
* The right-offset run additionally overshoots. The model reports the right offset more
  accurately (-0.47 m at 0.51 s versus -0.50 m) than the left offset (+0.365 m at 1.01 s versus
  +0.50 m), so the left and right corrections are not symmetric; the right correction is
  stronger and under-damped.
* Root-cause direction: model/perception lateral bias and control damping during the offset
  transient, not pose-timestamp misalignment (the logged heading error and the anchored model
  path are consistent; heading stays under 2 deg) and not the test-end boundary.
* No threshold was changed and no gain was retuned after seeing these results. A fix would need
  a perception calibration or a controller-damping change followed by fresh runs; that is left
  as an explicit open item for this stage.

## 3. Explicit visual-loss stop (pass)

The fault was injected at the perception-consumer boundary by road_only_faults.VisionLossInjector.
It is default-off and requires the authorised road-only mode. It replaces only the lane result
with an explicitly unavailable one and preserves the observation timestamp; it never writes a
target speed, a brake command or a path.

* injection at t = 9.00 s, y = -265.545 m, speed 4.92 m/s, front_remaining 63.8678 m,
  perception age 0.0 s; lane confidence before injection was valid;
* the planner's own target at that cycle was 2.0 m/s. This is the existing degraded-path cap
  (DEGRADED_PATH_SPEED_CAP_MPS = 2.0) applied because the invalid lane leaves an empty path;
  the vision curve and deceleration limits were higher (about 5.95 and 4.47 m/s), so the
  degraded-path cap dominated. It is a planner target, not an injected zero;
* boundary_cap 5.0, final_target 2.0, emergency_stop false, throttle 0, brake 0.8
  (the controller response to the 2.0 m/s target);
* usable visual geometry at injection 15.278 m; last valid model path end y = -243.434 m;
* the fault persisted for the rest of the run. vision_valid was false, path_source was none,
  stop_cause was vision_unavailable on 581 records, perception age stayed <= 0.09 s, and no
  test_end_* reason or boundary-limited cycle occurred;
* rest at t = 14.80 s, y = -262.415 m. Stop duration 5.80 s; reference-point stop displacement
  3.13 m (NOT a front-bumper distance); the model curve at 4.92 m/s is 9.5448 m and the allowed
  bound is 10.5448 m; 3.82 s hold at rest; no restart;
* the vehicle front stayed 15.3035 m before the last valid path end; no map or straight-line
  fallback was used.

The stop is shorter than the comfortable curve because the existing degraded-path cap is lower.
That is conservative and is reported here rather than hidden.

## 4. Analyzer and regression checks

Analyzer: examples/webots_demo/tools/analyze_road_only_run.py. Each run produced analysis.json
and analysis.md in its run directory. The analyzer:

* checks the run id, record continuity (0.01 s, no gaps, no stitch across runs);
* checks final_target == min(planner_target, boundary_cap) on every record;
* checks cruise speed and duration;
* reports boundary entry and first actual braking separately, with the corrected 11.833333 m
  crossing (regression test: the same 11.8104 m record must FAIL against 11.5448 m);
* checks the target-zero margin, rest clearance, hold and restart count;
* checks lateral error, heading error, the sustained convergence window and the post-window
  persistence;
* checks the vision fault trigger, freshness, boundary non-interference, stop displacement,
  path-end clearance and hold;
* marks missing fields UNVERIFIED, never PASS.

Commands:

    python examples/webots_demo/tools/analyze_road_only_run.py --run docs/issue49-evidence/20261105-verification/run-centre-confirm --criteria examples/webots_demo/scenarios/road_only_closed_loop_tolerances.json --json-out ... --markdown-out ...
    (same for run-offset-left, run-offset-right, run-vision-loss)

## 5. Stage verdict

* Centred start, cruise, test-end stop and hold: PASS.
* Explicit visual-loss stop: PASS.
* Small-offset convergence: FAIL (right run fails the frozen sustained window outright; both
  runs fail the same 0.1 m band after the window, with a diagnosed model/map lateral bias and
  right-offset overshoot).
* Therefore the original first three items are NOT all accepted. Items 4 and 5 have not been
  started. Issue #49 stays OPEN.

Raw records (not rewritten): docs/issue49-evidence/20261105-road-only-endpoint (exploration) and
docs/issue49-evidence/20261105-verification/run-* (this round). The SHA-256 of each frames.jsonl
is recorded in the run_result.json of its directory.

## 6. Checks run

- Full pytest suite (after the analyzer and test changes, before this docs-only commit):
  2946 passed in 59.20 s, command
  `python -m pytest -q -p no:cacheprovider`.
- `ruff check` on every changed Python file: all checks passed.
- `ruff check src tests examples/webots_demo`: 6 pre-existing findings, all in the untouched
  `examples/webots_demo/tests/test_shortest_invalid_vs_longer_valid.py`.
- `ruff check .`: 760 pre-existing findings, concentrated in untracked `runs/` and evidence
  scratch directories; no finding is in a changed file.
- `git diff --check`: clean.

The pre-existing ruff findings are reported, not fixed, because they are outside the files this
stage changed.