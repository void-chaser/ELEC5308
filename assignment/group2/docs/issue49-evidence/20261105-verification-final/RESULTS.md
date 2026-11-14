# Issue #49 stage-1 final verification (2026-11-05)

All four acceptance runs use one candidate commit: **3251663** (branch
feat/issue49-vision-road-foundation, clean tracked tree at launch). Frozen criteria:
examples/webots_demo/scenarios/road_only_closed_loop_tolerances.json, schema
road_only_closed_loop_tolerances/v2, SHA-256
74BBE528811B9EFF4E03C481F82887CB118ACDE6B0FAC566B10A5A042441AD0.

The real lane checkpoint checkpoints/road_perception/inference_fp32.pt was used throughout
(SHA-256 D370D51BDAE851A97DC3A53E02D45104669E5EC78F4235A6FF6D9F9C6462E19A). The SHA-256 of each
raw frames.jsonl is recorded in frames_hashes.json in this directory. Each run has a
run_record.json written before launch with the commit, every controller/planner/world/checkpoint
hash, the interpreter, the launch arguments, the initial pose, the 10 ms step, the 100 ms camera
period and the criteria hash; the hashes were unchanged after each run.

## Root cause and fix

The camera mount and projection were measured independently and are correct: camera forward
1.7200 m, lateral ~0, camera rotation identity, and known-world-point markers project within 1 px
of the production pinhole model. The controller is also correct: with an exact map reference it
converges from both +/-0.5 m in 3.9 s with 0.049 m overshoot and no steady-state bias.

The bias is in the ego-corridor model output. At nine static poses the model's nearest metric
centre is 0.081-0.123 m left of the declared map lane, constant across three lateral positions
and three longitudinal positions. A fixed lateral calibration of **-0.0992 m** is applied to the
road-only lane result (centreline and both boundaries; the lane pose scalars are recomputed).
The value is fitted on six static calibration poses and validated on three held-out poses
(quarter-offset lateral positions and a third longitudinal position); the worst held-out residual
is 0.013 m. It is a perception-output calibration, not map feedback: the evaluation lane centre
remains the map lane, and no map error enters steering.

The full diagnosis is in docs/issue49-evidence/20261105-offset-diagnosis/DIAGNOSIS.md.

## Final runs

| run | kind | records | sim time | verdict |
| --- | --- | --- | --- | --- |
| r11-centre-confirm | centred | 3039 | 0.01-30.39 s | PASS |
| r11-offset-left | offset_left (+0.5 m) | 3089 | 0.01-30.89 s | PASS |
| r11-offset-right | offset_right (-0.5 m) | 3077 | 0.01-30.77 s | PASS |
| r11-vision-loss | vision_loss | 1479 | 0.01-14.79 s | PASS |

All four runs have calibration_applied = true with bias_m = 0.099206.

### Centred start and test-end stop (r11-centre-confirm)

* cruise 4.502-4.920 m/s from 3.32 to 19.57 s (16.25 s);
* boundary first lowers the target at t 19.58 s, y -213.483 m, front 11.8052 m, throttle 0.0359,
  brake 0, final target 4.9923;
* first actual braking at t 19.64 s, y -213.188 m, brake 0.0030;
* target first reaches zero at t 23.26 s, y -203.677 m, front 1.9990 m (0.0010 m from the 2.0 m
  margin);
* rest at t 30.39 s, y -203.624 m, front 1.9468 m, speed 0, hold 6.77 s, no restart;
* heading error 0.062 deg maximum; lateral error 0.0245 m maximum over the cruise window
  (pre-fix: 0.133 m). This is the independent confirmation run.

### Offset left (r11-offset-left)

* initial lateral +0.500 m; entry into +/-0.1 m at 6.41 s; the band is held for 13.70 s, through
  the start of test-end braking;
* maximum |lateral| after entry 0.0995 m; opposite peak 0.0237 m; late median (15-19 s) 0.0253 m;
  late maximum 0.0265 m;
* heading error 0.901 deg in the window, 1.322 deg overall; body stayed inside the lane (max
  cruise lateral 0.4124 m, which is the initial offset);
* boundary entry 11.8173 m at 19.58 s, throttle 0.0376, brake 0; first brake 19.64 s, 0.0015;
  target zero 1.9996 m; rest 1.9468 m; hold 7.27 s; no restart.

### Offset right (r11-offset-right)

* initial lateral -0.500 m; entry at 6.02 s; band held 14.09 s, through the start of braking;
* maximum |lateral| after entry 0.0993 m; opposite peak 0.0694 m; late median 0.0168 m; late
  maximum 0.0253 m;
* heading error 1.118 deg in the window, 1.448 deg overall; body inside the lane (max cruise
  lateral 0.4055 m, the initial offset);
* boundary entry 11.8229 m at 19.58 s, throttle 0.0384, brake 0; first brake 19.64 s, 0.0008;
  target zero 1.9998 m; rest 1.9468 m; hold 7.15 s; no restart.

Both offset runs pass the original 10 s entry and 3 s sustained-window criteria with a large
margin, and the same 0.1 m band is held for the rest of normal driving. No threshold was changed.

### Explicit visual-loss stop (r11-vision-loss)

* injection at 9.00 s, y -265.540 m, speed 4.92 m/s, front 63.8626 m, perception age 0.0 s;
* planner target 2.0 m/s (the existing degraded-path cap for the empty path), boundary cap 5.0,
  final target 2.0, emergency_stop false, throttle 0, brake 0.8 (the controller response);
* usable visual geometry 15.278 m; last valid path end y -243.428 m;
* the fault persisted: vision_valid false, path_source none, stop_cause vision_unavailable,
  maximum perception age 0.09 s, no test_end_* reason and no boundary-limited cycle, no map or
  straight-line fallback;
* rest at 14.79 s, y -262.410 m; reference-point stop displacement 3.13 m (not a front-bumper
  distance); model curve at 4.92 m/s 9.5448 m, allowed 10.5448 m; hold 3.81 s; no restart;
* the vehicle front stayed 15.3045 m before the last valid path end.

## Before/after

| item | pre-fix (round 8) | post-fix (round 11) |
| --- | --- | --- |
| centred cruise lateral max | 0.133 m | 0.0245 m |
| offset left convergence | failed at 0.1249 m after window | PASS, entry 6.41 s, held 13.70 s, late 0.0253 m |
| offset right convergence | failed at 1.97 s window, peak 0.1798 m | PASS, entry 6.02 s, held 14.09 s, late 0.0168 m |
| visual-loss stop | PASS | PASS (unchanged) |
| test-end stop | PASS | PASS (unchanged) |

## Calibration validation

| held-out pose | true lateral | raw model | calibrated | residual |
| --- | --- | --- | --- | --- |
| centre y=-260 | 0.000 | +0.0953 | -0.0039 | -0.0039 |
| x=-2.0 y=-260 | -0.250 | -0.1586 | -0.2578 | -0.0078 |
| x=-1.5 y=-260 | +0.250 | +0.3622 | +0.2630 | +0.0130 |

Calibration poses (six): worst residual after subtraction 0.0238 m. Held-out poses (three):
worst 0.0130 m. The raw errors were 0.080-0.123 m. See calibration_validation.json.

## Analyzer correction

The post-window persistence check returned UNVERIFIED when the declared sustained window already
covered every normal-driving cycle before the test-end braking. That was a false negative: the
band had been held through the end of normal driving. It now returns PASS with an explicit note.
No threshold changed and no raw value changed. The check's original 0.1 m band and 3 s window are
unchanged.

An earlier post-fix attempt logged calibration as enabled but did not pass the adapter to
run_autonomy_step (the condition only named the two injectors); its trajectory was byte-identical
to the pre-fix run. The condition was fixed and a structural regression test now checks it; those
runs were discarded and are not cited as acceptance evidence.

## Checks

* Full pytest suite: 2956 passed (2:00).
* ruff check on every changed file: all checks passed.
* ruff check src tests examples/webots_demo: 6 pre-existing findings in the untouched
  examples/webots_demo/tests/test_shortest_invalid_vs_longer_valid.py.
* ruff check .: pre-existing findings in untracked runs/ and evidence scratch directories; no
  finding in a changed file.
* git diff --check: clean.

## Verdict

The original first three items are accepted:

1. centred start with continuous road following;
2. small initial offset (+/-0.5 m) converging inside 0.1 m within 10 s and staying there;
3. explicit visual-loss stop before the test end.

Items 4 and 5 (junction approach/traverse/reacquire, visual handover, obstacles, traffic lights,
parking, full city graph) have not been started. Issue #49 stays OPEN.

The calibration is a test-lane-specific perception-output correction. It is not a general model
retrain and should be revisited if the corridor head is used on other lane configurations.
