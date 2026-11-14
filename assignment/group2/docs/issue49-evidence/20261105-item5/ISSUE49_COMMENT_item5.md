## Issue #49 item 5: obstacles, traffic lights and combined validation — accepted on the declared routes and scenes

Candidate **e199ce8** (branch feat/issue49-vision-road-foundation, pushed to the personal
fork only). Issue #49 stays **OPEN** for final review.

### Version context

| item | value |
| --- | --- |
| accepted #49 baseline before this work | 362ec11 |
| group mainline integrated | 67426b7 — "Merge pull request #50 from void-chaser/fix/issue47-multi-head-traffic-signals" |
| merge commit (two parents) | d6a140a |
| item-5 acceptance candidate | e199ce8 |
| run records | every run stores candidate, clean tree, world/schedule/criteria/checkpoint hashes, interpreter, Webots version and source_unchanged=true |

The merge resolved the two files changed on both sides hunk by hunk (group2_demo.py,
basic_planner.py). Mainline capabilities kept: physical heads bound to stable logical signals,
sibling-head green release, conservative low-confidence/stale/cross-direction/red-green-conflict
rules, observation-order red identity, frame-idempotent green confirmation, read-only
diagnose()/control-state snapshots. #49 capabilities kept: visual path on ordinary roads,
observation-time anchoring, bounded connector takeover and visual hand-back, 3 distinct
observations + 0.3 s hold, one Controller.compute per cycle, explicit final target, no lane
change or overtaking.

### What item 5 restores

- Explicit, independent switches: GROUP2_INTEGRATION_OBJECTS, GROUP2_INTEGRATION_LIDAR,
  GROUP2_INTEGRATION_LIGHTS (plus a separate signs switch). They extend road_only_test /
  junction_test and never select navigation_guidance; invalid values refuse to start; the
  timed-green fallback and left-turn exemption stay navigation-only; the light-only channel
  strips detections before Planning.
- Obstacle rule follows the executed path (visual centreline, locked connector, exit-lane
  continuation), not the straight lane band and not the presence of a NavigationGoal. Distance is
  a vehicle-origin distance, the front extent is converted to bumper clearance once. A short
  visual path is accepted only when a current in-path detection sits at its end.
- Traffic-light colour from the camera; map supplies heads, logical signals, approach and
  stop-line geometry. The #47 frame-idempotency contract applies to the new pipeline; diagnose()
  remains read-only.
- Legal waiting pauses only APPROACH/TRAVERSE clocks (fresh red/yellow, in-path obstacle or stop
  sign); the reacquire bound is never extended and an operator STOP stays latched. Connector,
  exit lane and route epoch survive a wait.

### Acceptance matrix (one candidate, criteria frozen first)

Criteria item5_integration_tolerances/v1, SHA-256
024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72.

| scenario | result | key measurement |
| --- | --- | --- |
| obstacle_path | PASS | stop clearance 5.070 m, hold 3.79 s, LiDAR-confirmed overlap |
| obstacle_adjacent | PASS | min 4.204 m/s through the pass window, 0 stops, 0 obstacle holds |
| obstacle_connector | PASS | held inside G_C2:C00073, 20.63 s hold, 21.24 s legal wait, no traverse_timeout |
| obstacle_release | PASS | held 4.08 s, obstacle removed at 12 s, resumed to 4.92 m/s, test-end rest 3.55 s |
| light_straight | PASS | red hold 8.39 s on signal 1012, release at 34.5 s (map_verified_same_signal_green) |
| light_two_junction | PASS | red hold 25.84 s; latch head TL_C3_S, release head TL_C3_S(2) of signal 1016; 23.73 s legal wait; both connectors |
| combined_single | PASS | green+obstacle held 18.06 s, red+clear 27.27 s, then traversed G_C2 and stopped at the route end |
| combined_two_junction | PASS | exit-lane obstacle 6.40 s, red+clear 16.34 s, G_C2 then G_C3 connectors, route end rest 2.88 s |

Multi-head evidence: at t = 36.3 s the latch bound logical signal 1016 through physical head
TL_C3_S (yellow, 98.8 m); at t = 80.5 s a verified GREEN on TL_C3_S(2) of the same signal
released it. Key camera images (red latched, before release, release frame with GREEN, after
release) and the per-frame recognition/logical-id/head evidence are archived.

### Regression on the merged candidate

Candidate d6a140a, channels still off: the accepted road-only cruise/endpoint stop passes
(cruise 4.502-4.920 m/s, lateral 0.0245 m, rest 1.9468 m, hold 6.77 s), and the accepted
two-junction handover passes. 370 targeted tests at the merge; full pytest 3106 passed at
d6a140a and **3143 passed** at e199ce8.

### Evidence and reproduction

docs/issue49-evidence/20261105-item5/ — RESULTS.md, acceptance/* (run records, per-cycle frames
gzipped, analyses), merge-baseline/*, and the four release images. Commands:

~~~
python examples/webots_demo/tools/derive_item5_worlds.py
python examples/webots_demo/tools/run_integration_verification.py --scenario light_two_junction --run-id item5-light_two_junction-accept --output docs/issue49-evidence/20261105-item5/acceptance/light_two_junction --world examples/webots_demo/worlds/group2_junction_f0.wbt --criteria examples/webots_demo/scenarios/item5_integration_tolerances.json
python examples/webots_demo/tools/analyze_integration_run.py --run-dir docs/issue49-evidence/20261105-item5/acceptance/light_two_junction --criteria examples/webots_demo/scenarios/item5_integration_tolerances.json
~~~

### Not verified / open

- GROUP2_INTEGRATION_SIGNS is wired but not exercised by this matrix.
- Parking, lane changes, overtaking and full-city routing remain out of scope.
- LiDAR-only (camera-missing) obstacle handling is fused, but every accepted stop has a camera
  detection at the final stop.

Conclusion: **Issue #49 item 5 is accepted on the specified routes and scenes; the work is
integrated on top of the latest group mainline.** Issue #49 remains OPEN.
