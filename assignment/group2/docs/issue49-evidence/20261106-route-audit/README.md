# Issue #49: navigation graph and global route reasonableness

Status: implementation and formal matrix complete; Issue #49 stays open and
PR #51 is updated, not merged.

| item | value |
| --- | --- |
| branch | feat/issue49-vision-road-foundation |
| previous delivery baseline | 2fab1ac |
| implementation commit | ec57cd6 |
| frozen candidate (rules + coverage matrix) | f30067e |
| formal matrix candidate | f30067ee088e1d8ee90b9551daee75d6c8afd9c8 |
| final documents/evidence commit | (this commit) |
| graph sha256 | 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb |
| cost model | vision_route_time_v2 |
| route policy | vision_road_no_lane_change_v1 + junction_exit_select_v1 |
| criteria | vision_navigation_main11_formal.json |

## 1. What changed and what did not

Unchanged: the fixed start S, the 11 destinations and their real bays, the
vision lane keeping, the bounded junction handover, objects + LiDAR +
traffic-light constraints, forward-in parking, GO/STOP latching and the
graph file itself (same sha256, same connector identities).

Changed:

* the route is costed at the speeds the vehicle executes, not at the map
  speed limit;
* a connector whose real curvature/endpoint/swept-body geometry fails is
  removed before the search, and a rejected plan is retried with that
  connector banned instead of ending the request;
* lane and connector coverage is measured from the recorded poses, not from
  the plan or a latched connector id;
* every absent connection the 11 routes could use is audited with a
  machine-checkable reason and the saving it would produce.

No connector was added. The audit below is the evidence for that decision.

## 2. Connection audit

* generated connectors: **228**
* removed by the route policy: **0**
* removed by the vehicle geometry: **0**
* entry-rule violations among generated connectors: **0**
* non-present entry/exit candidates evaluated: **232**
* rejected: **232**; without objection: **0**
* candidates that would shorten a main route: **27**

Rejection reasons (a candidate can carry more than one):

* conflicts_with_a_permitted_path: 140
* exit_not_the_generator_straight_mapping: 172
* lane_change_inside_the_junction: 183
* left_exit_not_the_leftmost_lane: 60

The two facts that matter together: the policy filter removes nothing from
the generated graph, and every non-present candidate violates at least one
documented rule. So the long routes are not the product of a hidden filter,
and they are not the product of a missing legal connection either.

## 3. The C2 candidate from the review

The review's short route for D8 needs G_V_C_1_2:F0 -> G_V_C_2_3:F2 at G_C2.
It was rebuilt with the generator's own cubic and checked:

* lane shift: 2 lanes (7.0 m) inside the junction;
* minimum radius 53.1146 m, steering 0.056422 rad (limit 0.5) - the geometry alone would pass;
* swept body off tarmac points: 0;
* minimum clearance to the permitted F1 -> F2 connector: **0.351 m** against a 1.73 m vehicle width;
* saving it would produce: {'EXIT_G_V_B_1_2': 313.7, 'EXIT_G_V_C_4_5': 261.8, 'EXIT_G_H_3_A_B': 582.0, 'EXIT_G_H_4_A_B': 258.3}.

It is rejected for exit_not_the_generator_straight_mapping,
lane_change_inside_the_junction and conflicts_with_a_permitted_path.
The first is a project rule; the second and third are measured. A 2-lane
sweep inside the junction would drive through the path the permitted
F1 -> F2 movement already owns. That is exactly the case the review
asked not to approve just because the geometry can be drawn.

Every other rejected shortcut, with its saving and reason, is in
connection_audit.md and route_audit.md.

## 4. Eleven routes: baseline vs now

| D | destination | bay | before m | now m | delta m | est before s | est now s | junctions | turns now | repeated junction | changed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | 965.72 | 965.7 | -0.0 | 99.91 | 210.03 | 6 | left 1, right 3, straight 2 | G_C2 | False |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | 946.69 | 946.7 | 0.0 | 95.47 | 208.31 | 6 | left 2, right 2, straight 2 | none | False |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | 800.02 | 800.0 | -0.0 | 80.93 | 177.96 | 5 | left 2, right 2, straight 1 | none | False |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | 383.2 | 383.2 | 0.0 | 43.0 | 86.76 | 2 | right 2 | none | False |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | 663.7 | 663.7 | 0.0 | 62.0 | 146.27 | 4 | left 1, right 1, straight 2 | none | False |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | 981.91 | 981.9 | -0.0 | 97.79 | 211.13 | 6 | right 3, straight 3 | G_C2 | False |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | 391.73 | 391.7 | -0.0 | 41.77 | 87.82 | 2 | right 1, straight 1 | none | False |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | 1100.66 | 1100.7 | 0.0 | 110.14 | 238.53 | 7 | left 1, right 4, straight 2 | G_C2 | False |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | 813.86 | 813.9 | 0.0 | 79.37 | 177.83 | 5 | left 1, right 2, straight 2 | none | False |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | 944.56 | 921.4 | -23.2 | 84.79 | 205.52 | 6 | left 3, right 2, straight 1 | none | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | 682.01 | 682.0 | -0.0 | 67.64 | 148.16 | 4 | right 1, straight 3 | none | False |

Changed route: EXIT_G_H_4_A_B.
D10 keeps six junctions and the same number of left turns; it stops going
up to G_D4/G_C4 and turns left at G_B4 directly from the G_V_B_3_4:F2 lane
it already holds. The old route was 23.2 m longer and only looked cheaper
because the estimator priced the 80 km/h roads at 22.2 m/s.

The other ten routes are unchanged in lane sequence and length. Their
detours are explained, not hidden:

* **D1**: the shortest candidate (G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2) would save 313.7 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
* **D2**: the shortest candidate (G_C4 left G_V_C_3_4:F3 -> G_H_4_B_C:B0) would save 16.9 m and is rejected for left_exit_not_the_leftmost_lane, lane_change_inside_the_junction.
* **D3**: the shortest candidate (G_C4 straight G_V_C_3_4:F0 -> G_V_C_4_5:F2) would save 262.2 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
* **D4**: no shorter connection candidate exists for this destination.
* **D5**: no shorter connection candidate exists for this destination.
* **D6**: the shortest candidate (G_C3 left G_H_3_C_D:B0 -> G_V_C_2_3:B0) would save 46.0 m and is rejected for left_exit_not_the_leftmost_lane.
* **D7**: the shortest candidate (G_D2 straight G_H_2_C_D:F0 -> G_H_2_D_E:F2) would save 8.9 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
* **D8**: the shortest candidate (G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2) would save 582.0 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
* **D9**: the shortest candidate (G_D2 left G_H_2_C_D:F3 -> G_V_D_2_3:F0) would save 292.3 m and is rejected for left_exit_not_the_leftmost_lane, lane_change_inside_the_junction.
* **D10**: the shortest candidate (G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2) would save 258.3 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
* **D11**: the shortest candidate (G_D3 straight G_V_D_2_3:F3 -> G_V_D_3_4:F0) would save 22.0 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.

## 5. Route cost

vision_route_time_v2: road edges at min(map limit, 5.0 m/s); connectors at their curvature cap (3.17 - 5.00 m/s); +1.0 s per connector exit for the visual
reacquire. There is no tuning weight.

| target | length m | estimated s | run A sim s | run B sim s | estimate error A |
| --- | --- | --- | --- | --- | --- |
| D1 | 965.7 | 210.03 | 246.69 | 275.19 | 15% |
| D2 | 946.7 | 208.31 | 242.89 | 270.79 | 14% |
| D3 | 800.0 | 177.96 | 202.38 | 231.3 | 12% |
| D4 | 383.2 | 86.76 | 104.6 | 132.27 | 17% |
| D5 | 663.7 | 146.27 | 172.89 | 200.59 | 15% |
| D6 | 981.9 | 211.13 | 245.49 | 273.89 | 14% |
| D7 | 391.7 | 87.82 | 103.29 | 131.39 | 15% |
| D8 | 1100.7 | 238.53 | 287.79 | 315.49 | 17% |
| D9 | 813.9 | 177.83 | 217.99 | 246.09 | 18% |
| D10 | 921.4 | 205.52 | 245.09 | 270.57 | 16% |
| D11 | 682.0 | 148.16 | 179.59 | 207.49 | 18% |

The estimate covers the drive and the bay entry, not signal waits or the
parking manoeuvre, so a run is expected to take longer than the estimate.
The old estimator was about 60% low (for example D1: 99.9 s predicted,
246.7 s observed). The new one is within about 15%.

## 6. Formal matrix

* all 22 PARKED: **True**
* all 22 source unchanged: **True**
* all 22 same candidate: **True** (f30067ee088e1d8ee90b9551daee75d6c8afd9c8)
* all 11 light pairs differ: **True**
* all 22 planned lanes driven: **True**
* all 22 connector windows traversed: **True**
* all 22 exit-lane handovers on the declared lane: **True**

| target | bay | side | phase A | phase B | pos err A/B m | head err A/B deg | light A | light B |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | right | PARKED | PARKED | 0.025 / 0.028 | 4.9 / 4.92 | unlatched; first hold 61.48 s / 5.01 s | latched 113.9 m; first hold 90.62 s / 3.87 s |
| D2 | PARK_G_V_B_4_5_L_04 | left | PARKED | PARKED | 0.041 / 0.026 | 4.88 / 4.93 | unlatched; first hold 62.3 s / 1.19 s | latched 113.8 m; first hold 156.75 s / 0.74 s |
| D3 | PARK_G_V_C_4_5_L_04 | left | PARKED | PARKED | 0.035 / 0.028 | 4.92 / 4.94 | unlatched; first hold 128.56 s / 0.93 s | latched 113.8 m; first hold 156.75 s / 0.74 s |
| D4 | PARK_G_V_D_1_2_R_04 | right | PARKED | PARKED | 0.03 / 0.028 | 4.96 / 4.97 | unlatched; first hold 61.48 s / 2.01 s | latched 113.9 m; first hold 90.74 s / 0.75 s |
| D5 | PARK_G_V_D_4_5_L_04 | left | PARKED | PARKED | 0.044 / 0.028 | 4.91 / 4.95 | unlatched; first hold 126.8 s / 5.69 s | latched 113.9 m; first hold 154.78 s / 5.71 s |
| D6 | PARK_G_H_2_A_B_R_04 | right | PARKED | PARKED | 0.022 / 0.027 | 4.93 / 4.95 | unlatched; first hold 61.44 s / 5.05 s | latched 113.8 m; first hold 90.41 s / 4.08 s |
| D7 | PARK_G_H_2_D_E_L_04 | left | PARKED | PARKED | 0.03 / 0.029 | 4.94 / 4.93 | unlatched; first hold none | latched 113.8 m; first hold none |
| D8 | PARK_G_H_3_A_B_R_04 | right | PARKED | PARKED | 0.036 / 0.027 | 4.92 / 4.92 | unlatched; first hold 61.45 s / 5.04 s | latched 113.9 m; first hold 90.62 s / 3.87 s |
| D9 | PARK_G_H_3_D_E_L_04 | left | PARKED | PARKED | 0.04 / 0.039 | 4.88 / 4.88 | unlatched; first hold 61.48 s / 5.01 s | latched 113.9 m; first hold 90.62 s / 3.87 s |
| D10 | PARK_G_H_4_A_B_R_04 | right | PARKED | PARKED | 0.048 / 0.028 | 4.88 / 4.91 | unlatched; first hold 128.58 s / 0.91 s | latched 113.8 m; first hold 156.75 s / 0.74 s |
| D11 | PARK_G_H_4_D_E_L_04 | left | PARKED | PARKED | 0.033 / 0.04 | 4.89 / 4.88 | unlatched; first hold 61.48 s / 5.01 s | latched 113.7 m; first hold 90.22 s / 4.27 s |

## 6b. Failure-handling regressions after the shared routing change

| run | overall | measured checks |
| --- | --- | --- |
| regression-obs-lost-01 | PASS | control_ownership=PASS; parking_observation=PASS |
| regression-obs-missing-01 | PASS | control_ownership=PASS; parking_observation=PASS |
| regression-parking-blocked-01 | PASS | control_ownership=PASS; parking_blocked=PASS |
| regression-stop-01 | PASS | stop=PASS |

The regression scenarios keep their own frozen criteria files; they are not
counted in the 22-run matrix.


## 7. Coverage measured from the trajectory

* planned lane instances: 128; driven lane instances: 128
* connector windows: 106/106 passed, 30 unique
* ambiguous pose frames: 0 (never guessed)
* off-lane frames: 106430, of which 85467 are inside a junction disc (expected while crossing)
* junctions driven: 9/9 (G_B2, G_B3, G_B4, G_C2, G_C3, G_C4, G_D2, G_D3, G_D4)
* turns: {'straight': 38, 'right': 46, 'left': 22}

A lane counts only when the recorded poses cover at least 10 m of it in at
least 5 frames; a connector counts only when one continuous trajectory pass
covers at least 90% of its station window within 2 m lateral. The logged
connector id is reported beside the result, never used as proof.

## 8. Remaining detours and their constraints

* The start lane is G_V_C_1_2:F0, the right-hand (inner) lane. Its painted
  arrow is straight + right, so no left turn is available at G_C2 without a
  lane change. Every westward destination therefore approaches from the
  east; D1, D6 and D8 take the same legal block loop.
* Every validated parking bay is approached from the left-hand (outer) lane
  of its direction, because that is where the authored forward-in
  manoeuvre starts. D8 needs G_H_3_A_B:B2 and can only reach it through the
  B3 left turn from G_V_B_2_3:F1, which is why it is 1100 m.
* Ordinary-road lane changes stay forbidden, so the car cannot reposition
  before the junction to unlock the shorter left turn.
* The straight exit keeps the relative lane position by design (section 4
  of docs/issue49-route-graph-design.md), which costs a 3.5 m drift at
  lane-count changes but keeps left-turn eligibility without a lane change.

## 9. Reproduce

```
python examples/webots_demo/tools/audit_junction_connections.py
python docs/issue49-evidence/20261106-route-audit/build_route_audit.py
python examples/webots_demo/tools/analyze_main11_matrix.py \
  --evidence docs/issue49-evidence/20261106-route-audit
python docs/issue49-evidence/20261106-route-audit/build_round_report.py
```

Each formal run is reproducible with
run_vision_navigation_acceptance.py --scenario original_exit_dNN_pY
and the frozen criteria file.

## 10. Limits and honest gaps

* Only the fixed start and the 11 destinations are in scope.
* The cost estimate excludes signal waits; it is not a scheduler.
* Real Robot Window operator sessions were not re-performed this round:
  the window session could not be opened reliably by the automation, so no
  new UI evidence is claimed. The previous round's UI runs remain the UI
  evidence and are not re-labelled. The formal runs drive the same request
  schema and the same handler the window uses.
* No connector was added, so no new connector geometry needed a new
  driving proof; D10's new exit choice (G_B4 left) is covered by both
  formal runs.
* Raw frames.jsonl are ignored by Git and kept on the workstation.

