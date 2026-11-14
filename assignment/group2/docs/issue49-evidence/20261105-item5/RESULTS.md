# Issue #49 item 5: obstacles, traffic lights and their combination with the visual / junction path

Status: **accepted on the declared routes and scenes** (2026-11-05, candidate
e199ce8). Issue #49 stays OPEN for final review.

This directory holds the frozen acceptance matrix and its raw per-cycle records.
Every run below was launched on one committed candidate with a clean tracked
tree, a pre-written run record, and a criteria file fixed before the first run.

## 1. Candidate and history

| item | value |
| --- | --- |
| accepted #49 baseline before this work | 362ec11 |
| group mainline integrated | 67426b7 (PR #50, issue #47, merged) |
| merge commit (two parents) | d6a140a |
| item-5 acceptance candidate | e199ce8 |
| analysis tool revision used to re-read the raw records | db1ae51 |
| branch | feat/issue49-vision-road-foundation |

The merge kept both sides hunk by hunk. The only two files changed on both sides
were examples/webots_demo/controllers/group2_demo/group2_demo.py and
src/group2_autonomy/planning/basic_planner.py:

- the demo keeps the mainline traffic-latch evidence block (read-only diagnose(),
  control_state_snapshot() before/after, diagnostic_read_only,
  green_confirmation_state()) and the extended scoring-trace fields, around the
  branch's road-only / junction mode selection, calibration and runtime;
- the planner keeps the mainline _bind_red_light_identity() semantics (verified
  identity beats an ambiguous candidate, an anchor change clears identity, two
  confirming identities fail closed) and the red-anchor tolerance, together with
  the branch's road-only vision, junction path policy, observation-time
  anchoring, stop curve and boundary finalisation.

Preserved mainline capabilities: physical heads bound to stable logical signals;
sibling head green release; conservative low-confidence / stale / cross-direction
/ red-green-conflict authorisation; observation-order red identity; frame-
idempotent green confirmation; read-only diagnostics with no control-state side
effect.

Preserved #49 capabilities: real ego-corridor path on ordinary roads;
observation-time anchoring converted to the current vehicle frame; bounded
connector takeover and visual hand-back; three distinct new observations plus a
0.3 s hold; one Controller.compute per cycle; explicit final target and stop
constraints; calibration scoped to its fitted lane; no lane change or overtaking.

## 2. Environment

| item | value |
| --- | --- |
| Webots | R2025a (D:/Apps/Webots/msys64/mingw64/bin/webots.exe) |
| interpreter | C:/Users/ziyan/miniforge3/envs/elec5308/python.exe (Python 3.12.16) |
| lane checkpoint | checkpoints/road_perception/inference_fp32.pt, sha256 d370d51bdae851a97dc3a53e02d45104669e5ec78f4235a6ff6d9f9c6462e19a |
| criteria | examples/webots_demo/scenarios/item5_integration_tolerances.json, sha256 024d97a1139f31aadeb526419d98ab9d65bcbf5aa272cbee3eefb07d277c9a72 |
| straight schedule | examples/webots_demo/scenarios/item5_traffic_straight_red.json, sha256 be2417de3fe0de56b6039728a43ab694b98ff60d419c4799a6f0b6c7e2e02697 |

## 3. Regression on the merged candidate (before restoring item 5)

Candidate d6a140a, item-5 channels still off, isolation worlds unchanged.

| run | verdict | key measurement |
| --- | --- | --- |
| merge-baseline/road-centred | PASS | cruise 4.502-4.920 m/s for 16.25 s; lateral 0.0245 m; target zero at 1.999 m; rest 1.9468 m; hold 6.77 s |
| merge-baseline/junction-two | PASS | full two-junction chain; route end rest; no failed or unverified check |

Targeted regression at d6a140a: 370 tests (issue-47 multi-head and
frame-idempotency, traffic-light map and public planner, junction policy/plan/
wiring/reacquire, road-only config/verification/wiring, vision route). Full suite
at d6a140a: 3106 passed. Full suite at the acceptance candidate e199ce8: 3143
passed.

## 4. Restored channels

examples/webots_demo/controllers/group2_demo/integration_config.py:

| switch | effect |
| --- | --- |
| GROUP2_INTEGRATION_OBJECTS=1 | YOLO + tracker + ground-plane distance; detections reach Planning, so the obstacle rule runs |
| GROUP2_INTEGRATION_LIDAR=1 | the ego LiDAR is acquired and fused into the obstacle channel (requires OBJECTS) |
| GROUP2_INTEGRATION_LIGHTS=1 | traffic-light processor + map matcher; builds the detector for lamp boxes, but strips the detections before Planning unless OBJECTS is also on |
| GROUP2_INTEGRATION_SIGNS=0 | GTSRB sign classifier (separate switch, not exercised by this matrix) |

The switches require road_only_test or junction_test and never select
navigation_guidance. An invalid value refuses to start. The timed-green fallback
and the left-turn signal exemption stay navigation-only and are refused for an
integration run. Path strategy, object perception, LiDAR and traffic lights are
configured separately.

Obstacle decision: camera detections are projected onto the path the cycle
actually executes (visual centreline, locked connector, exit-lane continuation),
not onto the straight lane filter and not on whether a NavigationGoal exists.
Distance stays a vehicle-origin distance; the front extent is converted to a
bumper clearance exactly once. A short visual path is accepted only when a
current in-path detection sits at its end (forward_extent_short_obstacle or
low_confidence_obstacle); otherwise the fail-closed vision-loss stop is
unchanged. A zero that lands within 0.5 m of the rule's stop distance is
attributed to the obstacle, and the trace records whether the rule or the
fail-closed curve produced it.

Traffic lights: the map supplies heads, logical signals, approach and stop-line
geometry; colour still comes from the camera. The matcher is constructed for the
light channel, the frame-idempotent confirmation contract applies to the new
pipeline, and diagnose() remains read-only (the trace records the before/after
control-state equality).

Waiting: only JUNCTION_APPROACH and JUNCTION_TRAVERSE pause their driving-phase
clock, and only for a legal hold with fresh evidence (red/yellow signal, in-path
obstacle, confirmed stop sign). LANE_REACQUIRE is never extended by waiting; an
operator STOP stays latched. Connector, exit lane and route epoch are preserved
through a wait.

## 5. Acceptance matrix (candidate e199ce8)

| scenario | verdict | key measurement |
| --- | --- | --- |
| obstacle_path | PASS | stop clearance 5.070 m; hold 3.79 s; overlap confirmed by LiDAR; mechanism vision_loss_at_obstacle at the rule threshold |
| obstacle_adjacent | PASS | min speed 4.204 m/s through the pass window; 0 stopped cycles; 0 obstacle holds |
| obstacle_connector | PASS | stopped inside G_C2:C00073 with an in-path obstacle; hold 20.63 s; legal wait 21.24 s; no traverse_timeout; connector still latched |
| obstacle_release | PASS | hold 4.08 s, obstacle removed at 12 s, resumed to 4.92 m/s, test-end rest 3.55 s at y = -203.624 |
| light_straight | PASS | red hold 8.39 s on signal 1012 (head TL_C2_S); release at 34.5 s, reason map_verified_same_signal_green; legal wait 9.02 s; route end rest 2.71 s |
| light_two_junction | PASS | red hold 25.84 s on signal 1016; latch head TL_C3_S, release head TL_C3_S(2) (sibling head, same signal); legal wait 23.73 s; both connectors; route end rest 2.73 s |
| combined_single | PASS | green + obstacle held 18.06 s; red + clear held 27.27 s; obstacle hold 27.86 s; then traversed G_C2:C00073 and stopped at the route end (rest 2.41 s) |
| combined_two_junction | PASS | exit-lane obstacle hold 6.40 s; red + clear 16.34 s; G_C2 then G_C3 connectors; route end rest 2.88 s |

Every run reports source_unchanged = true, candidate e199ce8, the same criteria
hash, and its own world/schedule hash in run_record.json.

## 6. Traffic-light release evidence

Images from an auxiliary capture run of the same light scenario (candidate
db1ae51, same world/schedule/criteria) are in acceptance/light_straight_capture/
images with release_evidence.json:

| image | time | what it shows |
| --- | --- | --- |
| red_latched.jpg | 10.9 s | the ego approach during the latched red |
| before_release.jpg | 32.5 s | the approach still stopped, red phase ending |
| release.jpg | 34.5 s | the ego signal head showing GREEN; the release row records signal 1012, reason map_verified_same_signal_green |
| after_release.jpg | 36.5 s | the vehicle moving after the release |

The two-junction run is the multi-head evidence: the latch was bound at t = 36.3
s to logical signal 1016 through physical head TL_C3_S (yellow, 98.8 m), and the
release at t = 80.5 s was authorised by a verified GREEN on head TL_C3_S(2) of
the same signal, while TL_C3_S was not the releasing head. That is the
primary-head-not-visible / sibling-head release case, on a real multi-head
approach.

## 7. Waiting, timing and stop causes

- A legal red/obstacle/stop-sign hold pauses the APPROACH/TRAVERSE clock; the
  obstacle_connector run held 20.63 s in TRAVERSE and 21.24 s of legal wait
  without latching a failure. The light_two_junction run waited 23.73 s.
- LANE_REACQUIRE is not paused: a visual handover that cannot complete still
  fails at its declared bound, and a blocked handover becomes a controlled stop.
- Operator STOP remains latched and is never cleared by a wait.
- Every cycle records the phase, path source, connector, exit lane, route epoch,
  perception age, obstacle association/overlap/clearance, light colour,
  confidence, logical id, physical head, verification, red identity and
  confirmation count, the diagnose read-only flag, all speed limits, the final
  target and the command.

## 8. Reproduction

~~~
python examples/webots_demo/tools/derive_item5_worlds.py
python examples/webots_demo/tools/run_integration_verification.py --scenario light_two_junction --run-id item5-light_two_junction-accept --output docs/issue49-evidence/20261105-item5/acceptance/light_two_junction --world examples/webots_demo/worlds/group2_junction_f0.wbt --criteria examples/webots_demo/scenarios/item5_integration_tolerances.json
python examples/webots_demo/tools/analyze_integration_run.py --run-dir docs/issue49-evidence/20261105-item5/acceptance/light_two_junction --criteria examples/webots_demo/scenarios/item5_integration_tolerances.json
~~~

The other seven scenarios use the same two commands with the scenario name and
the world listed in the criteria file. Two-junction light and combined runs read
CITY_TRAFFIC_CONFIG=examples/webots_demo/scenarios/item5_traffic_two_junction.json;
the launcher sets it from the criteria. Analysis reads frames.jsonl or its
archived frames.jsonl.gz.

## 9. Engineering attempts (superseded, not part of the matrix)

The item-5 work needed four fixes that the first attempts exposed. The raw
attempt directories remain on the workstation but are not archived here; the
accepted matrix above replaced them:

1. obstacle_path r1-r4: the corridor model's short forward extent turned an
   in-path obstacle into a vision-loss stop 10 m early. Fixed by accepting a
   short path only when a current in-path detection sits at its end.
2. light_straight r1: the light channel dereferenced a navigation instruction
   that does not exist without a navigation bridge. Fixed by guarding both
   simulated escapes.
3. light_straight r2: the monitor treated a legal red-light rest as the route
   end and killed the run before the green. Fixed by also requiring the goal
   station.
4. combined_single r2/r3: the obstacle stop at 5.1 m was produced by the
   fail-closed curve and was not attributed to the obstacle. Fixed by the
   documented 0.5 m attribution tolerance and by accepting the low-confidence
   short path.

## 10. Not verified / open

- GROUP2_INTEGRATION_SIGNS is wired but not exercised by this matrix.
- Parking into PARK bays, lane changes, overtaking and detours remain out of
  scope.
- The LiDAR-only (camera-missing) obstacle path is fused but the acceptance
  scenes always have a camera detection at the final stop; the fail-closed
  camera rule is unchanged.
- The capture run's 6400 raw frames were reduced to the four key images to keep
  the evidence archive small; the capture command is documented above.
