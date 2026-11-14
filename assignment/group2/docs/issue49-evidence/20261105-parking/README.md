# Issue #49 parking acceptance evidence (2026-11-05)

**Round 3 is in [ROUND3.md](ROUND3.md).** It covers the fixed start S, the 11
main EXIT destinations, the unified junction-exit rule, the 22-run formal matrix,
the full-map coverage report, the light-condition pairs and the real Robot
Window sessions. Frozen formal candidate **ea1cb93**.

**Round 2 is in [ROUND2.md](ROUND2.md).** It covers the real parking-observation
contract, the original city start, the 12 original EXITs, the profile x
destination matrix, the final headless runs and the two real Robot Window
sessions. The final code candidate is **a721338**; the previous delivery baseline
is **0baa9c0** and the previous formal candidate is **0105c71**.

The sections below are the **first round** and remain valid for their controller
candidate. Controller candidate: **0105c71** for the formal road and UI runs; the
parking STOP, reject and blocked runs were taken at its controller-identical
parent **6848efb**. The controller files did not change between 6848efb and
0105c71 (only the analyzer, runner, criteria and docs changed).

First-round documentation commit: **0baa9c0** (pushed to origin).
Review PR: [#51](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/51),
open, not merged. Baseline 6824ee2; upstream/main 67426b7 (0 behind).

Frozen criteria (parking):
examples/webots_demo/scenarios/vision_navigation_parking_tolerances.json
sha256 877c7b9a46acc617b79bfbb49db818063aea236df848a3544fae81d5bf91a6ca.

Frozen criteria (road regression):
examples/webots_demo/scenarios/vision_navigation_c2_right_tolerances.json
sha256 ead0f7286ffb43b3f42ae7a7c53efa6d5941723540b710264b1c9357ded64ba5.

World: examples/webots_demo/worlds/group2_vision_navigation.wbt
sha256 05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a.

## Headless runs (frozen candidate and criteria)

| run | scenario | candidate | result | key measurement |
| --- | --- | --- | --- | --- |
| parking-01 | parking e2e | 0105c71 | PASS | PARKED; final (137.749, 79.695), heading 92.84 deg; body inside; run-min body clearance 1.389 m; all four parking phases |
| parking-stop-02 | STOP during PARK_EXECUTE | 6848efb | PASS | STOP 130.36 s; rest 0.21 s; 0 restarts; late GO refused; final STOPPED |
| parking-reject-01 | occupied bay request | 6848efb | PASS | ERROR "occupied in the authored parking catalogue"; 0 accepted requests; 0 moving cycles |
| parking-blocked-01 | derived occupied-bay world | 6848efb | PASS | PARKING_FAILED "parking_bay_occupied" at the confirm point; no PARK_EXECUTE; body outside the bay; speed 0 |
| road-c2-right-01 | C2_RIGHT | 0105c71 | PASS | ARRIVED at 239.625 / 245.249 m; hold 2.0 s; one connector G_C2:C00074 |
| road-two-junctions-01 | C3_RIGHT | 0105c71 | PASS | two connectors; ARRIVED 389.625 m; no map-on-road cycles |
| road-detour-01 | LEFT_EXIT_DETOUR | 0105c71 | PASS | legal_detour; five connectors; G_C2 occurrence 1 then 2; ARRIVED 839.325 m |

Each run directory contains run_record.json (candidate, clean tree, file hashes,
world meta, criteria, interpreter, Webots version), run_result.json, raw
frames.jsonl, analysis.json/analysis.md, Webots stdout/stderr and the runner log.
All runs report `source_unchanged: true`, no controller crash, and the exact
channels objects+lidar+lights.

### Parking geometry and final clearances (parking-01)

- final reference (137.749, 79.695), bay centre (137.75, 79.66667): error 0.028 m
- final heading 92.842 deg vs bay 90 deg: error 2.842 deg
- whole body inside the 9.333 m x 3.5 m bay; nearest bay edge 0.703 m
- front parked Range Rover (slot 4, y=89): body clearance 3.039 m
- rear parked Tesla (slot 1, y=61): body clearance 15.226 m
- run-min body clearance to either authored car: 1.389 m
- maximum parking-phase speed: approach 5.666 m/s (decelerating from the road),
  confirm 1.683 m/s, execute 1.613 m/s, complete 0.004 m/s
- maximum lateral error: approach 0.061 m, confirm 0.004 m, execute 0.263 m
- maximum heading error: approach 0.42 deg, confirm 0.0 deg, execute 5.62 deg
- measured top-down figures: `parking-01/final_geometry.png` (bay, ego body,
  both parked cars and the three clearances) and
  `parking-01/trajectory_and_profile.png` (approach/entry path by executed
  phase, speed and lateral profile), both computed from the final run trace

## Robot Window UI runs (real interface, no request file)

The controller was launched with the normal launcher environment plus the
existing default-off frame trace; `GROUP2_VISION_NAV_REQUEST` was explicitly
removed, so the only navigate/stop requests are the window actions (request ids
`ui-*`). The Robot Window was opened from the Webots scene-tree context menu
("Show Robot Window") and driven by clicking the HTML controls.

| run | action | frame evidence | screenshots |
| --- | --- | --- | --- |
| ui-c2-right-01 | selected C2_RIGHT, GO, late GO | ui-1 navigate accepted at 37.91 s; ARRIVED at 102.39 s (94.633, -148.122); ui-2 refused restart_requires_reset at 112.04 s | 01-destination-list, 02-c2-right-selected, 03-go-accepted, 04-arrived, 05-late-go-refused |
| ui-parking-01 | selected the validated bay, GO, late GO | ui-1 navigate accepted (kind parking) at 41.39 s; PARKED at 201.69 s (137.748, 79.7); body inside; position error 0.033 m; heading error 2.81 deg; clearances 3.03 m / 15.23 m; ui-2 refused at 220.11 s | 01-parking-selected, 02-go, 03-parking-execute, 04-parked |
| ui-parking-stop-01 | selected the validated bay, GO, STOP during PARK_EXECUTE, late GO | ui-1 accepted at 20.74 s; ui-2 stop accepted at 152.79 s during PARK_EXECUTE; final STOPPED, speed 0, not PARKED; ui-3 refused at 170.49 s | 01-stop-during-execute |

The open destination list (screenshot 01 of ui-parking-01 / ui-c2-right-01) shows
the labels and the four categories: "Supported road destinations", "Supported
parking bays" (the single available bay), and "Unavailable (not selectable)" with
the per-bay reason (occupied, approach blocked, not validated). This is the
cross-module contract that the previous round broke.

Independent summary of the three UI traces: `ui_analysis.json` (produced by
`analyze_ui_runs.py`). It reads only the raw frames and the checked-in bay
geometry.

## Derived blocked-bay scene

group2_vision_navigation_parking_blocked.wbt is the normal world plus one
stationary CitroenCZeroSimple at the target bay centre (137.75, 79.66667),
rotation 0 0 1 1.5708. Nothing was moved, widened or removed. The static
catalogue still marks the bay available, so this scene tests the runtime
occupancy gate rather than the catalogue. The run stopped at the confirm point
(station 36.13 of the parking path) with `parking_bay_occupied`, never entered
PARK_EXECUTE, and its body did not overlap the bay.

## Failed attempts retained

- parking-stop-01: the runner wrote the STOP only for the `stop` scenario, so the
  parking STOP run completed as PARKED and its recorded `source_unchanged` was
  false because a tracked file was edited during the run. The runner was fixed
  and the run repeated as parking-stop-02. This is a harness bug, not a product
  result.
- dryrun-01: the first complete parking run at 6957ed5 (PASS). Superseded by
  parking-01 at the formal candidate; retained for the engineering history.
