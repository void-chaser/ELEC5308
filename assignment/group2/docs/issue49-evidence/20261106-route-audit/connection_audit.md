# Junction connection audit

Graph: examples/webots_demo/waypoints/group2_city_navigation_waypoints.json (sha256 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb)

* connectors in the graph: **228**
* removed by the route policy: **0**
* removed by the vehicle geometry: **0**
* non-present candidates evaluated: **232**
* rejected: **232**
* without objection: **0**
* would shorten a main route: **27**

## Rejection reasons

* conflicts_with_a_permitted_path: 140
* exit_not_the_generator_straight_mapping: 172
* lane_change_inside_the_junction: 183
* left_exit_not_the_leftmost_lane: 60

## Per-route result

| target | route m | est. s | class | shortest rejected alternative |
| --- | --- | --- | --- | --- |
| EXIT_G_V_B_1_2 | 965.7 | 210.03 | shorter_rejected_candidate_exists | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -313.7 m (exit_not_the_generator_straight_mapping) |
| EXIT_G_V_B_4_5 | 946.7 | 208.31 | shorter_rejected_candidate_exists | G_C4 left G_V_C_3_4:F3->G_H_4_B_C:B0 -16.9 m (left_exit_not_the_leftmost_lane) |
| EXIT_G_V_C_4_5 | 800.0 | 177.96 | shorter_rejected_candidate_exists | G_C4 straight G_V_C_3_4:F0->G_V_C_4_5:F2 -262.2 m (exit_not_the_generator_straight_mapping) |
| EXIT_G_V_D_1_2 | 383.2 | 86.76 | no_legal_shorter_candidate | none |
| EXIT_G_V_D_4_5 | 663.7 | 146.27 | no_legal_shorter_candidate | none |
| EXIT_G_H_2_A_B | 981.9 | 211.13 | shorter_rejected_candidate_exists | G_C3 left G_H_3_C_D:B0->G_V_C_2_3:B0 -46.0 m (left_exit_not_the_leftmost_lane) |
| EXIT_G_H_2_D_E | 391.7 | 87.82 | shorter_rejected_candidate_exists | G_D2 straight G_H_2_C_D:F0->G_H_2_D_E:F2 -8.9 m (exit_not_the_generator_straight_mapping) |
| EXIT_G_H_3_A_B | 1100.7 | 238.53 | shorter_rejected_candidate_exists | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -582.0 m (exit_not_the_generator_straight_mapping) |
| EXIT_G_H_3_D_E | 813.9 | 177.83 | shorter_rejected_candidate_exists | G_D2 left G_H_2_C_D:F3->G_V_D_2_3:F0 -292.3 m (left_exit_not_the_leftmost_lane) |
| EXIT_G_H_4_A_B | 921.4 | 205.52 | shorter_rejected_candidate_exists | G_C2 straight G_V_C_1_2:F0->G_V_C_2_3:F2 -258.3 m (exit_not_the_generator_straight_mapping) |
| EXIT_G_H_4_D_E | 682.0 | 148.16 | shorter_rejected_candidate_exists | G_D3 straight G_V_D_2_3:F3->G_V_D_3_4:F0 -22.0 m (exit_not_the_generator_straight_mapping) |
