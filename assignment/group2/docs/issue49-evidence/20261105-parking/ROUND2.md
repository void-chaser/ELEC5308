# Issue #49 round 2: real parking observation, original start, and the 12 EXITs

Status: functional close-out candidate on `feat/issue49-vision-road-foundation`.
Issue #49 stays open; PR [#51](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/51)
is updated, not merged. No upstream push, no force-push.

| item | value |
| --- | --- |
| delivery baseline | `0baa9c0` |
| previous formal candidate | `0105c71` |
| observation / EXIT implementation | `5d59248` |
| real LiDAR angle convention fix | `55a4a18` |
| terminal-hold fix | `c9f73c4` |
| strict-JSON evidence fix | `bfd1dc3` |
| bounded-stop recording | `1a9c61b` |
| EXIT promotions | `4288757`, `879a3a9`, `84a3aa9` |
| realtime GUI fix / final code candidate | `a721338` |
| final docs/evidence commit | `babc626` |
| final headless positive at the final candidate | `parking-clear-04` |
| graph sha256 | `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb` |
| coverage matrix | `examples/webots_demo/waypoints/vision_navigation_coverage.json` |
| coverage rule | `vision_road_no_lane_change_v1+lane_continuous_parking_v1` |

The controller behaviour changed in the incremental commits above; the last four
commits are evidence/serialization/launcher changes. The formal runs therefore
record their own candidate commit, and the final candidate `a721338` re-ran the
primary clear-bay positive as `parking-clear-04`. Every run record contains its
candidate, criteria hash, world hash, hashed source files and `source_unchanged`.
Raw `frames.jsonl` is intentionally ignored by `.gitignore` and stays on the
workstation; the run records, analyses, runner logs and UI screenshots are
tracked in this directory.

## 1. The defect that was fixed

`VisionNavigationRuntime._record_obstacle_snapshot` stored every perception
result as a fresh observation, even when the result had **no range scan and no
detections**. `_occupancy_probe` then searched an empty point list, found no
point inside the bay, and returned `clear=True, reason="clear"`. After the 0.3 s
confirm dwell the parking policy entered `PARK_EXECUTE` with no valid observation
at all. A new `PerceptionResult` timestamp also refreshed an old scan.

The repair is `controllers/group2_demo/parking_observation.py`. A parking
decision now needs:

1. A finite result timestamp not in the future.
2. A finite scan timestamp, not newer than its wrapper result, not in the
   future, and not older than 0.60 s. **The scan timestamp, not the result
   timestamp, defines the age.**
3. A valid scan: finite non-zero signed angle increment, finite positive maximum
   range, at least 16 finite/positive beams, no NaN/negative values, and not
   mostly zero beams. The real Webots adapter uses a positive `angle_min` and a
   **negative increment**, so signed increments are accepted.
4. Coverage of the declared bay: the inner bay is sampled on a 5 x 3 grid; each
   sample must be inside the scan's angular/range field and not occluded by a
   nearer return.
5. No LiDAR return and no camera detection inside the inner bay.

Only `status=clear` may release the manoeuvre. The statuses are `clear`,
`occupied`, `no_observation`, `invalid`, `stale` and `uncovered`. A valid
empty scan can prove clear; a camera-only no-detection cannot. Every status and
the coverage fraction are written into the frame trace.

`ParkingPolicy` now waits at a controlled stop for at most 2 s on
`no_observation` / `invalid` / `stale` / `uncovered` and then fails with
`parking_occupancy_unavailable`, `parking_occupancy_invalid`,
`parking_occupancy_stale` or `parking_occupancy_uncovered`. `occupied` fails
immediately. During `PARK_EXECUTE`, losing the observation before the vehicle is
committed into the bay stops it after a 1 s budget; once the ego is inside the
bay the bay-occupancy probe is no longer a valid external-obstacle signal and the
live planner obstacle channel, the authored remaining trajectory and the bounded
manoeuvre take over. The terminal completion hold outranks a planner obstacle
hold at the authored stop point; a mid-trajectory obstacle hold latches
`parking_path_obstructed`.

Fault injection is opt-in only:
`GROUP2_VISION_NAV_TEST_FAULTS=1` plus
`GROUP2_VISION_NAV_OCCUPANCY_FAULT=no_scan|stale|uncovered|lost_after_confirm`.
The normal launcher strips both variables and records the feature disabled.

## 2. Counterexamples found during the repair

* `city-exit-explore-01` (5d59248) failed closed at confirmation with
  `parking_occupancy_invalid / scan_angle_increment_invalid`. The real LiDAR
  uses a negative angle increment; the first version of the contract rejected
  every real scan. This is the counterexample that forced `55a4a18`; the rerun
  `city-exit-explore-02` passed.
* `parking-clear-02` (0187ed5) reached the exact parked pose but failed with
  `parking_path_obstructed`. The new live-obstacle monitor overrode the terminal
  completion hold because the planner held on the authored front car at the stop
  point. Fixed by `c9f73c4`; `parking-clear-03` and `parking-clear-04` pass.
* `parking-blocked-02` failed the analyzer only because the runner stopped at the
  terminal state while the car was still decelerating (0.118 m/s). It was a real
  safe stop with incomplete evidence, not a planner failure; the runner now waits
  for a 2 s stationary window and `parking-blocked-03` passes with speed 0.
* `parking-obs-missing-01` had the right behaviour but wrote `age_s: Infinity`,
  which is not strict JSON. Fixed by `bfd1dc3`; `parking-obs-missing-02` is the
  strict-JSON rerun.

None of these counterexamples is presented as a formal pass.

## 3. Formal headless results

All runs below report `source_unchanged: true`, no controller crash, the exact
channels objects+LiDAR+lights, and no map guidance on ordinary road cycles.

| run | scenario / destination | candidate | result | key measurement |
| --- | --- | --- | --- | --- |
| parking-clear-04 | clear new bay `PARK_G_V_D_3_4_L_03` | a721338 | PASS | PARKED; final (137.749, 79.696), heading 92.858 deg; all four parking phases; run-min body clearance 1.389 m; speed 0 |
| parking-obs-missing-02 | clear-bay scene, scan removed at confirm | bfd1dc3 | PASS | PARKING_FAILED `parking_occupancy_unavailable` at station 36.89 m; no PARK_EXECUTE; speed 0; occupancy `no_observation` |
| parking-obs-lost-01 | scan lost after confirm, before entry | bfd1dc3 | PASS | PARKING_FAILED `parking_observation_lost` in PARK_EXECUTE at station 38.26 m; no PARKED; speed 0.04 m/s |
| parking-blocked-03 | derived occupied-bay world | 1a9c61b | PASS | PARKING_FAILED `parking_bay_occupied` at confirm; no PARK_EXECUTE; body outside bay; speed 0 |
| city-exit-01 | original start -> `EXIT_G_V_B_1_2` | 0187ed5 | PASS | PARKED; bay `PARK_G_V_B_1_2_R_04`; final (-144.748, -236.527), heading -85.05 deg; connector `G_B2:C00011`; approach `G_V_B_1_2:B0` |
| vision-exit-d45-01 | vision start -> `EXIT_G_V_D_4_5` | 879a3a9 | PASS | PARKED; bay `PARK_G_V_D_4_5_L_04`; final (141.247, 236.531), heading 94.93 deg; four connectors; approach `G_V_D_4_5:F1` |
| vision-exit-h4de-01 | vision start -> `EXIT_G_H_4_D_E` | 84a3aa9 | PASS | PARKED; horizontal bay `PARK_G_H_4_D_E_L_04`; final (236.535, 155.253), heading 4.91 deg; four connectors; approach `G_H_4_D_E:F0` |

Frozen criteria hashes:

* parking observation: `e7c4b055fd4251de532717bc32a943ed5e02ce956621cbf23d2edc55ff87c192`
* original city EXIT: `92934527b7958f341e35957f09689804dcef97405178bc4208d43c5a17efb543`
* D45: `3a85ad25a59ee6d141d42ca7cd9a0ccd6ef79a45055615a79ad69428e6b401f6`
* H4DE: `dae0aa9d016dd7bd67a8b974463ea34a799b1747cfb073897340a5c0b1151ef0`
* city world: `3d87bf4a1e8eb9b6b9b880f7d697f6cbe2fdd2a9b903bbd9b3305ad1f7e47ce5`

The earlier road and parking runs at `0105c71` / `6848efb` remain valid
records for their controller; they are not relabelled.

## 4. Start profiles (no teleport)

| profile | pose | lane | world |
| --- | --- | --- | --- |
| `vision_default` | (-1.75, -300.0, pi/2) | `G_V_C_1_2:F0` | `group2_vision_navigation.wbt` |
| `city_default` | (-301.68114796640856, -148.19999999925815, 0.0) | `G_H_2_A_B:F0` | `group2_vision_navigation_city_start.wbt` |

The city world is derived from the accepted vision world by changing only the
ego translation and rotation. Its controller argument stays
`vision_navigation`; the original `navigation_guidance` entry is not used. The
base/derived hashes are in `group2_vision_navigation_city_start.meta.json`.

At GO the runtime checks that the actual pose is within 2.5 m and 15 deg of the
declared profile and on the declared lane. A world/profile mismatch is refused
with `start_profile_mismatch`; the car is never teleported while driving.

Launch:

    python examples/webots_demo/tools/launch_vision_navigation.py --start-profile vision_default
    python examples/webots_demo/tools/launch_vision_navigation.py --start-profile city_default

The GUI launcher now forces `--mode=realtime`; without it a saved Webots pause
preference left the car at t=0 with no controller and the Robot Window waited
forever. Batch acceptance is unchanged.

## 5. The 12 original EXITs

All 12 EXIT records are preserved with their identifiers and a readable label.
Each is an alias for a real 16-waypoint PARK bay; it uses the same bay validity,
approach, confirm, execute and whole-body completion path. There is no alias
that bypasses bay validity and no degradation to "stop nearby in the lane".

| # | EXIT | bay | approach lane | bay side | vision start | city start | driven |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | G_V_B_1_2:B0 | right | plan only | **drive verified** | city-exit-01 |
| 2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | G_V_B_4_5:F1 | left | unreachable approach | unreachable approach | no |
| 3 | EXIT_G_V_C_1_2 | PARK_G_V_C_1_2_R_04 | G_V_C_1_2:B1 | right | plan only | unreachable approach | no |
| 4 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | G_V_C_4_5:F2 | left | plan only | unreachable approach | no |
| 5 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | G_V_D_1_2:B2 | right | unreachable approach | unreachable approach | no |
| 6 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | G_V_D_4_5:F1 | left | **drive verified** | unreachable approach | vision-exit-d45-01 |
| 7 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | G_H_2_A_B:B1 | right | unreachable approach | unreachable approach | no |
| 8 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | G_H_2_D_E:F2 | left | plan only | unreachable approach | no |
| 9 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | G_H_3_A_B:B2 | right | plan only | unreachable approach | no |
| 10 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | G_H_3_D_E:F1 | left | unreachable approach | unreachable approach | no |
| 11 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | G_H_4_A_B:B3 | right | plan only | unreachable approach | no |
| 12 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | G_H_4_D_E:F0 | left | **drive verified** | unreachable approach | vision-exit-h4de-01 |

All 12 bays pass the geometry validator: forward-only 16-point trajectory,
15.75 m path, min radius 13.846 m, steering 0.213 rad < 0.5 rad limit, final body
inside the bay. These perimeter bays have no adjacent authored parked cars, so
their clearance fields are null; the new mid-block bay is the between-cars case.

## 6. Coverage matrix

`tools/build_destination_coverage.py` generates the profile x destination matrix
and binds it to the graph hash and rule version. It searches real routes; it does
not hand-write connector chains. A legal route is never fabricated to turn a
combination green.

Final counts (17 destinations per profile):

| profile | drive verified | plan executable | unreachable approach | unreachable under lane policy |
| --- | --- | --- | --- | --- |
| vision_default | 7 | 6 | 4 | 0 |
| city_default | 1 | 1 | 12 | 3 |

`vision_default` verified: the 4 road goals, the new bay, EXIT 6 (D45) and EXIT 12
(H4DE). `city_default` verified: EXIT 1 (B12). The city profile's C2_RIGHT is
plan-only; C2_STRAIGHT, C3_RIGHT and LEFT_EXIT_DETOUR are topologically reachable
only through forbidden lane changes, so they are `unreachable_lane_policy`.

The UI shows the matrix status: only `drive_verified` entries are selectable.
`plan_executable`, `unreachable_approach`, `unreachable_lane_policy`,
`invalid_data` and `unsupported_geometry` stay visible with their reason and are
not selectable. Manual destination input cannot bypass the gate: the runtime
refuses a plan-only combination with `not_drive_verified` unless the explicit
test override `GROUP2_VISION_NAV_TEST_FAULTS=1` +
`GROUP2_VISION_NAV_ALLOW_PLAN_ONLY=1` is set; the normal launcher strips both.

## 7. Real Robot Window sessions

The Robot Window is the Webots-served page
`http://localhost:1234/robot_windows/group2_navigation_map/group2_navigation_map.html?name=vehicle`,
driven by clicking the HTML controls. No request file was used for these sessions.

| session | profile | selection | final |
| --- | --- | --- | --- |
| `ui-vision-d45` | vision_default | Exit 6 `EXIT_G_V_D_4_5` | PARKED / PARK_COMPLETE, 0 km/h; screenshots 01-03 |
| `ui-city-b12` | city_default | Exit 1 `EXIT_G_V_B_1_2` | PARKED / PARK_COMPLETE, 0 km/h; screenshots 01-03 |

Evidence directories: `ui-vision-d45/` and `ui-city-b12/`, each with the selected
destination, the accepted route, the final parked frame, `status.txt` and
`manifest.json`. The dropdown screenshots show the grouped menu and the reasons
for plan-only and unreachable EXITs.

## 8. Reproduce

    python examples/webots_demo/tools/build_destination_coverage.py

    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario parking_clear --run-id parking-clear-04 \
      --output docs/issue49-evidence/20261105-parking/parking-clear-04 \
      --world examples/webots_demo/worlds/group2_vision_navigation.wbt \
      --criteria examples/webots_demo/scenarios/vision_navigation_parking_observation_tolerances.json

    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario parking_observation_missing --run-id parking-obs-missing-02 \
      --output docs/issue49-evidence/20261105-parking/parking-obs-missing-02 \
      --world examples/webots_demo/worlds/group2_vision_navigation.wbt \
      --criteria examples/webots_demo/scenarios/vision_navigation_parking_observation_tolerances.json

    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario original_exit --run-id city-exit-01 \
      --output docs/issue49-evidence/20261105-parking/city-exit-01 \
      --world examples/webots_demo/worlds/group2_vision_navigation_city_start.wbt \
      --criteria examples/webots_demo/scenarios/vision_navigation_exit_tolerances.json

    python examples/webots_demo/tools/analyze_vision_navigation_run.py \
      --run-dir docs/issue49-evidence/20261105-parking/city-exit-01 \
      --criteria examples/webots_demo/scenarios/vision_navigation_exit_tolerances.json

## 9. Gaps, stated explicitly

* 4 of the 12 original EXITs are unreachable from the vision start under the
  accepted no-lane-change / lane-continuous rule: B45, D12, H2AB, H3DE. They are
  not silently approximated.
* 11 of the 12 are unreachable from the original city start; only B12 is
  reachable and driven. This is a genuine policy/geometry limitation, not a
  missing identifier. A legal detour or lane-change policy would be a new rule
  and is not claimed.
* 6 EXITs are plan-executable from the vision start but only 2 are drive
  verified; the other 4 are shown as plan-only and cannot be selected. Driving
  every one was not possible in this round; the matrix distinguishes this.
* The city profile's C2_RIGHT is plan-only; only C2_STRAIGHT/C3_RIGHT/DETOUR are
  classified as unreachable through lane changes.
* All parking is forward-in; reverse parking is not supported.
* The camera-only no-detection path never proves clear. Camera detections add
  occupancy evidence; the LiDAR coverage is required.
