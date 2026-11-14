# Issue #49 round 3: fixed start S, 11 destinations, full-map formal matrix

Status: functional close-out candidate. The issue remains open and PR #51 is
updated, not merged.

| item | value |
| --- | --- |
| previous delivery baseline | `00aefa1` |
| previous code candidate | `a721338` |
| unified junction-exit implementation | `3db318d`, `3c3872c` |
| red-light geometric-release fix | `1c6ea9b` |
| frozen formal candidate | `ea1cb93` |
| final docs/evidence commit | this commit (see PR head) |
| graph sha256 | `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb` |
| rule | `vision_road_no_lane_change_v1+junction_exit_select_v1` |

The formal matrix was run at `ea1cb93`; every run reports
`source_unchanged: true`, no controller crash and the exact
objects+LiDAR+lights channels. Raw `frames.jsonl` is ignored by
`.gitignore` and retained on the workstation; run records, analyses,
screenshots and logs are tracked.

## 1. The main product surface

Fixed start **S**:

| profile | pose | lane |
| --- | --- | --- |
| `vision_default` | (-1.75, -300.0, pi/2) | `G_V_C_1_2:F0` |

Main menu: **D1-D11**. The stable EXIT id is the request id; the old 12-way
exit number is shown in the label. `EXIT_G_V_C_1_2` remains in the underlying
catalogue for regression only and is not in the main menu.

| D | EXIT | old # | associated PARK bay | approach lane | side | formal |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | 1 | PARK_G_V_B_1_2_R_04 | G_V_B_1_2:B0 | right | 2/2 PARKED |
| D2 | EXIT_G_V_B_4_5 | 2 | PARK_G_V_B_4_5_L_04 | G_V_B_4_5:F1 | left | 2/2 PARKED |
| D3 | EXIT_G_V_C_4_5 | 4 | PARK_G_V_C_4_5_L_04 | G_V_C_4_5:F2 | left | 2/2 PARKED |
| D4 | EXIT_G_V_D_1_2 | 5 | PARK_G_V_D_1_2_R_04 | G_V_D_1_2:B2 | right | 2/2 PARKED |
| D5 | EXIT_G_V_D_4_5 | 6 | PARK_G_V_D_4_5_L_04 | G_V_D_4_5:F1 | left | 2/2 PARKED |
| D6 | EXIT_G_H_2_A_B | 7 | PARK_G_H_2_A_B_R_04 | G_H_2_A_B:B1 | right | 2/2 PARKED |
| D7 | EXIT_G_H_2_D_E | 8 | PARK_G_H_2_D_E_L_04 | G_H_2_D_E:F2 | left | 2/2 PARKED |
| D8 | EXIT_G_H_3_A_B | 9 | PARK_G_H_3_A_B_R_04 | G_H_3_A_B:B2 | right | 2/2 PARKED |
| D9 | EXIT_G_H_3_D_E | 10 | PARK_G_H_3_D_E_L_04 | G_H_3_D_E:F1 | left | 2/2 PARKED |
| D10 | EXIT_G_H_4_A_B | 11 | PARK_G_H_4_A_B_R_04 | G_H_4_A_B:B3 | right | 2/2 PARKED |
| D11 | EXIT_G_H_4_D_E | 12 | PARK_G_H_4_D_E_L_04 | G_H_4_D_E:F0 | left | 2/2 PARKED |

The four road goals and the mid-block bay `PARK_G_V_D_3_4_L_03` remain in a
separate regression group and are not counted in the 11.

## 2. One junction rule for road and parking

The previous parking-only `lane_continuous_connector` was stricter than the map
generator: it required a right turn to leave on the rightmost exit, and a left
turn to leave on the leftmost exit. The map generator's authored rule is:

* ordinary-road lane-change edges are removed before the search;
* a right turn must enter from the rightmost lane and may select its target exit
  lane (this is the generator's explicit selectable-target-lane rule);
* a left turn must enter and leave on the leftmost lanes;
* a straight movement uses the generator's relative-lane exit.

The new `junction_exit_connector` enforces exactly that rule. Every selected
connector is still checked for identity, entry/exit lane, maneuver, direction,
endpoint lateral/heading continuity, steering (<= 0.5 rad) and swept body on
tarmac. No road `change_left`/`change_right` edge is ever restored. No fixed
connector chain is hand-written; A* searches the permitted edges. All 11
destinations plan; the 4 EXITs that were previously rejected (B45, D12, H2AB,
H3DE) are now reachable through a verified selectable exit and were driven.

The parking approach uses the same rule; the mid-block bay's new shortest route
is C2 right (selectable exit), D2 left, D3 straight, and was re-driven at
`main11-parking-clear-final`.

### A note on the D8 apparent loop

The D8 route (H3AB) is long because the proposed shorter route
`C2 straight to C2_3:F2 -> C3 left -> H3_AB straight` has no legal C2
connector from the start lane `G_V_C_1_2:F0` to `G_V_C_2_3:F2`. The graph
contains only `F0 -> F0` straight and `F1 -> F2` straight at C2. Reaching F2
from F0 at C2 would be a two-lane change inside the junction; the map does not
authorize it, and adding it would require a new explicit connector with
geometry/swept-body/lane-marking verification. The current route instead uses
legal exits and approaches B2 from the south to turn left at B3. A left turn at
C2 from F0 is also not authorized: left turns require the leftmost entry lane.
This is a documented map/rule limitation, not a hidden lane change.

## 3. Formal matrix: 11 targets x 2 light conditions

Frozen criteria: `scenarios/vision_navigation_main11_formal.json`. Phase A GO
at 4 s; phase B at 34 s. All 22 runs were independent resets from S, normal
`vision_navigation`, real city traffic lights, objects+LiDAR+lights on, no
fault injection, no timed-green fallback, no left-turn exemption, no
`ALLOW_PLAN_ONLY`.

| target | bay | phase A | phase B | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | PARKED | PARKED | 0.025 / 0.028 | 4.90 / 4.90 |
| D2 | PARK_G_V_B_4_5_L_04 | PARKED | PARKED | 0.026 / 0.026 | 4.95 / 4.93 |
| D3 | PARK_G_V_C_4_5_L_04 | PARKED | PARKED | 0.028 / 0.028 | 4.95 / 4.94 |
| D4 | PARK_G_V_D_1_2_R_04 | PARKED | PARKED | 0.025 / 0.028 | 4.96 / 4.96 |
| D5 | PARK_G_V_D_4_5_L_04 | PARKED | PARKED | 0.032 / 0.031 | 4.94 / 4.92 |
| D6 | PARK_G_H_2_A_B_R_04 | PARKED | PARKED | 0.035 / 0.025 | 4.87 / 4.94 |
| D7 | PARK_G_H_2_D_E_L_04 | PARKED | PARKED | 0.030 / 0.026 | 4.94 / 4.95 |
| D8 | PARK_G_H_3_A_B_R_04 | PARKED | PARKED | 0.028 / 0.024 | 4.92 / 4.93 |
| D9 | PARK_G_H_3_D_E_L_04 | PARKED | PARKED | 0.051 / 0.039 | 4.86 / 4.88 |
| D10 | PARK_G_H_4_A_B_R_04 | PARKED | PARKED | 0.038 / 0.038 | 4.92 / 4.92 |
| D11 | PARK_G_H_4_D_E_L_04 | PARKED | PARKED | 0.033 / 0.036 | 4.89 / 4.89 |

All 22 are PARKED / PARK_COMPLETE; all position errors are <= 0.051 m and all
heading errors <= 4.96 deg (the bay contract is 0.40 m / 5 deg).

### Actual light conditions

The light state is analysed from each raw frame, not inferred from the GO time.
Phase A starts with no latched red. Phase B starts with a map-verified red
latched about 113.8 m ahead. The first route-relevant red hold is recorded for
both phases (D7's route passes without a red hold, but its GO state still
differs: unlatched vs latched 113.9 m). The first holds are separated by about
29 s (for example D1 61.48 s vs 90.41 s; D3/D5 62.3 s vs 155.95/156.75 s).
D7's pair differs only at GO because the route reaches its signals on green in
both phases; this is reported rather than padded with a fake red stop.

Full per-run signatures and the pair comparison are in
`main11_analysis.json` and `main11_analysis.md`.

## 4. Map coverage from the actual trajectories

Computed from the 22 formal runs and the checked-in plans:

* **9/9 internal junctions** driven (G_B2-B4, G_C2-C4, G_D2-D4).
* **24/24 road names**, **29/48 directed road directions**, **33/124 lanes**.
* **32 unique connector/road segments** across the 11 routes; 106/106 segment
  executions seen in the frames.
* Turns across the 22 runs: 42 straight, 44 right, 20 left.
* Lane-count changes exercised: 1, 2, 3 and 4-lane roads.
* Parking approaches: 6 left-side bays, 5 right-side bays; horizontal and
  vertical roads.
* Repeated junctions and legal detours are present (for example D1 repeats
  G_C2 and D8 repeats G_C2/G_B2); the route identity is occurrence-aware.

The uncovered directed roads/lanes are the opposite-direction lanes not needed
by these 11 destinations. No test-only route was added because all 9 junctions
and all three turn actions are covered; the denominators and gaps are stated
explicitly rather than claiming map-wide universality.

## 5. Representative failures and disturbances

Formal/regression evidence at `ea1cb93` or the final evidence run:

| run | result |
| --- | --- |
| `main11-parking-clear-final` | PASS, PARKED in the new route through the selectable C2 exit; run-min body clearance 1.389 m |
| `main11-obs-missing-final` | PASS, PARKING_FAILED `parking_occupancy_unavailable`, no execute |
| `main11-obs-lost-final` | PASS, PARKING_FAILED `parking_observation_lost` in execute, no PARKED |
| `main11-blocked-final` | PASS, PARKING_FAILED `parking_bay_occupied`, no execute, speed 0 |
| Robot Window D8 | PARKED / PARK_COMPLETE in PARK_G_H_3_A_B_R_04 |
| Robot Window D1 | PARKED / PARK_COMPLETE in PARK_G_V_B_1_2_R_04; manual C12 refused |
| Robot Window STOP | STOPPED / operator_stop; late GO refused |

### Counterexamples fixed this round

* `main11-explore-d06` and `main11-explore-v2-d08` timed out in
  `JUNCTION_TRAVERSE` at G_B2:C00016. The car had stopped 1.58 m / 0.72 m past
  a latched red stop line; the old `remaining < -2.0 m` geometric release could
  never fire while the red cap was zero. The fix releases at `remaining <
  -0.05 m` and records `geometric_passage_past_stop_line`. Approaching a red
  from behind is unchanged.
* The D8 route question: the shorter C2 left-lane route has no legal C2
  connector; see section 2.

## 6. Reproduce

    python examples/webots_demo/tools/build_destination_coverage.py
    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario original_exit_d01_p1 --run-id main11-formal-d01-p1 \
      --output docs/issue49-evidence/20261105-parking/main11-formal-d01-p1 \
      --world examples/webots_demo/worlds/group2_vision_navigation.wbt \
      --criteria examples/webots_demo/scenarios/vision_navigation_main11_formal.json
    python examples/webots_demo/tools/analyze_main11_matrix.py

The matrix tool verifies the candidate, criteria hash, source purity, all 22
parking completions, all 11 light-condition pairs and the coverage table.

## 7. Remaining limits

* Only the fixed start S and the 11 listed destinations are in scope. The city
  profile remains a compatibility profile; city-to-all-destinations is not
  claimed.
* No ordinary-road lane change, overtaking, arbitrary start, reverse parking,
  perpendicular/angled parking or bay search.
* 19 of 48 directed road directions and 91 of 124 lanes are not driven; they
  are the directions/lanes not needed by these routes. The report does not
  claim universal map coverage.
* Junction actions at a few junctions are necessarily absent (for example no
  left at G_C2 because the start lane cannot legally enter it). Every junction
  is visited, and straight/right/left are all exercised map-wide.
* D7's two runs both reach their signals on green; their phase difference is at
  departure (unlatched vs latched red 113.9 m ahead), not a red stop.
