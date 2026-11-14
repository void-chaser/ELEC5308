# Junction connection audit

Graph: examples/webots_demo/waypoints/group2_city_navigation_waypoints.json (sha256 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb)

## Scope and vocabulary

Present connectors and absent candidates are measured by the same
functions. The minimum centreline distance is an indicator, not a body
clearance, and it is never a verdict on its own: the graph itself keeps
G_C4:C00128/C00129, which merge into one exit lane and touch at the mouth.

* generated connectors: **228**
* removed by the route policy: **0**
* removed by the vehicle geometry: **0**
* entry-rule violations among generated connectors: **0**
* non-present entry/exit candidates evaluated: **232**

## Candidate verdicts

| verdict | count |
| --- | --- |
| geometry_failure | 0 |
| potential_conflict | 91 |
| policy_excluded | 141 |
| undetermined | 0 |
| no_objection | 0 |

Policy-only exclusions (project rule, no geometry failure and no measured
conflict): **141**.

Rejection reasons (a candidate can carry more than one):

* exit_not_the_generator_straight_mapping: 172
* left_exit_not_the_leftmost_lane: 60

## Present connectors under the same classification

| severity | pairs |
| --- | --- |
| controlled_crossing | 2254 |
| merge | 372 |
| mutually_exclusive | 480 |
| none | 2570 |

The lane-drop pair at G_C4 is the calibration case:

* G_C4:C00128 / G_C4:C00129: merge, shared exit True, centreline distance 0.351 m
* G_C4:C00129 / G_C4:C00128: merge, shared exit True, centreline distance 0.351 m

## Per-route result

| target | route m | est. s | class | shortest non-adopted candidate |
| --- | --- | --- | --- | --- |
| EXIT_G_V_B_1_2 | 965.7 | 210.03 | shorter_candidate_not_adopted | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -313.7 m (potential_conflict) |
| EXIT_G_V_B_4_5 | 946.7 | 208.31 | shorter_candidate_not_adopted | G_C4 left G_V_C_3_4:F3->G_H_4_B_C:B0 -16.9 m (policy_excluded) |
| EXIT_G_V_C_4_5 | 800.0 | 177.96 | shorter_candidate_not_adopted | G_C4 straight G_V_C_3_4:F0->G_V_C_4_5:F2 -262.2 m (potential_conflict) |
| EXIT_G_V_D_1_2 | 383.2 | 86.76 | no_shorter_candidate | none |
| EXIT_G_V_D_4_5 | 663.7 | 146.27 | no_shorter_candidate | none |
| EXIT_G_H_2_A_B | 981.9 | 211.13 | shorter_candidate_not_adopted | G_C3 left G_H_3_C_D:B0->G_V_C_2_3:B0 -46.0 m (policy_excluded) |
| EXIT_G_H_2_D_E | 391.7 | 87.82 | shorter_candidate_not_adopted | G_D2 straight G_H_2_C_D:F0->G_H_2_D_E:F2 -8.9 m (potential_conflict) |
| EXIT_G_H_3_A_B | 1100.7 | 238.53 | shorter_candidate_not_adopted | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -582.0 m (potential_conflict) |
| EXIT_G_H_3_D_E | 813.9 | 177.83 | shorter_candidate_not_adopted | G_D2 left G_H_2_C_D:F3->G_V_D_2_3:F0 -292.3 m (policy_excluded) |
| EXIT_G_H_4_A_B | 921.4 | 205.52 | shorter_candidate_not_adopted | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -258.3 m (potential_conflict) |
| EXIT_G_H_4_D_E | 682.0 | 148.16 | shorter_candidate_not_adopted | G_D3 straight G_V_D_2_3:F3->G_V_D_3_4:F0 -22.0 m (potential_conflict) |

## What this audit does not decide

* Whether a rejected candidate is legal on a real road: undetermined.
* Whether two permitted movements could occupy the junction at the same
  time: that is the signal controller's job, not this geometry audit.

No connector was added, removed or re-routed by this tool.
