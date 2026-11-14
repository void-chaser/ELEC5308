# D1-D11: B4 planning before and after the straight-lane preference

Graph: examples/webots_demo/waypoints/group2_city_navigation_waypoints.json + examples/webots_demo/config/junction_exit_selection_v2.json
Graph sha256: 2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6
Exit-selection config sha256: c53df4fd037b572fac98692b1f2fd7d9b66669c85505651af2a028da1de0b2e9 (11 released connectors)
Cost model: vision_route_time_v2 (road 5.0 m/s)
Start profile: vision_default [-1.75, -300.0, 1.5707963267948966]

| D | destination | connectors before | connectors after | changed | length before m | length after m | ETA before s | ETA after s | delta s | reversals before -> after |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | G_C2:X08763026 G_C3:C00105 G_B3:C00043 G_B2:C00009 | G_C2:X08763026 G_C3:C00105 G_B3:C00043 G_B2:C00009 | False | 652.0 | 652.0 | 144.97 | 144.97 | +0.00 | [0, 0, 0] -> [0, 0, 0] |
| D2 | EXIT_G_V_B_4_5 | G_C2:C00077 G_D2:C00175 G_D3:C00191 G_C3:C00124 G_B3:C00041 G_B4:C00050 | G_C2:C00077 G_D2:C00175 G_D3:C00191 G_C3:C00124 G_B3:C00041 G_B4:C00050 | False | 946.7 | 946.7 | 208.31 | 208.31 | +0.00 | [0, 0, 0, 0, 0] -> [0, 0, 0, 0, 0] |
| D3 | EXIT_G_V_C_4_5 | G_C2:X08763026 G_C3:C00104 G_C4:C00130 | G_C2:X08763026 G_C3:C00104 G_C4:C00130 | False | 538.2 | 538.2 | 117.76 | 117.76 | +0.00 | [0] -> [0] |
| D4 | EXIT_G_V_D_1_2 | G_C2:C00074 G_D2:C00171 | G_C2:C00074 G_D2:C00171 | False | 383.2 | 383.2 | 86.76 | 86.76 | +0.00 | [0, 0, 0] -> [0, 0, 0] |
| D5 | EXIT_G_V_D_4_5 | G_C2:C00077 G_D2:C00175 G_D3:C00190 G_D4:C00212 | G_C2:C00077 G_D2:C00175 G_D3:C00190 G_D4:C00212 | False | 663.7 | 663.7 | 146.27 | 146.27 | +0.00 | [0, 0, 0] -> [0, 0, 0] |
| D6 | EXIT_G_H_2_A_B | G_C2:X08763026 G_C3:C00105 G_B3:X06198433 G_B2:C00008 | G_C2:X08763026 G_C3:C00105 G_B3:X06198433 G_B2:C00008 | False | 652.9 | 652.9 | 145.54 | 145.54 | +0.00 | [0, 0, 0, 0] -> [0, 0, 0, 0] |
| D7 | EXIT_G_H_2_D_E | G_C2:C00077 G_D2:C00176 | G_C2:C00077 G_D2:C00176 | False | 391.7 | 391.7 | 87.82 | 87.82 | +0.00 | [0, 0] -> [0, 0] |
| D8 | EXIT_G_H_3_A_B | G_C2:X08763026 G_C3:C00105 G_B3:C00044 | G_C2:X08763026 G_C3:C00105 G_B3:C00044 | False | 518.6 | 518.6 | 115.79 | 115.79 | +0.00 | [0, 0] -> [0, 0] |
| D9 | EXIT_G_H_3_D_E | G_C2:C00073 G_C3:C00102 G_D3:X01647385 | G_C2:C00073 G_C3:C00102 G_D3:X01647385 | False | 532.2 | 532.2 | 117.2 | 117.2 | +0.00 | [0, 0] -> [0, 0] |
| D10 | EXIT_G_H_4_A_B | G_C2:X08763026 G_C3:C00104 G_C4:C00131 G_B4:C00072 | G_C2:X08763026 G_C3:C00104 G_C4:C00131 G_B4:C00072 | False | 663.1 | 663.1 | 146.01 | 146.01 | +0.00 | [0, 0] -> [0, 0] |
| D11 | EXIT_G_H_4_D_E | G_C2:C00073 G_C3:C00101 G_C4:C00126 G_D4:C00222 | G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224 | True | 682.0 | 685.2 | 148.16 | 148.59 | +0.43 | [0, 0] -> [0, 0] |

## Lane assignments

| D | judged through lane before | preferred before | judged through lane after | preferred after | lane sequence after | result |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | G_V_B_2_3:B1 (1/2, want [1]) | 1 | G_V_B_2_3:B1 (1/2, want [1]) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_H_3_B_C:B1 G_V_B_2_3:B1 G_V_B_1_2:B0 PARK_G_V_B_1_2_R_04 | baseline_already_uses_preferred_through_lanes |
| D2 | G_H_3_C_D:B0 (0/1, want [0]), G_V_B_3_4:F2 (2/3, want [1]) | 1 | G_H_3_C_D:B0 (0/1, want [0]), G_V_B_3_4:F2 (2/3, want [1]) | 1 | G_V_C_1_2:F0 G_H_2_C_D:F3 G_V_D_2_3:F3 G_H_3_C_D:B0 G_H_3_B_C:B0 G_V_B_3_4:F2 G_V_B_4_5:F1 PARK_G_V_B_4_5_L_04 | no_same_corridor_candidate_improves_the_through_lane |
| D3 | G_V_C_2_3:F2 (2/3, want [1]), G_V_C_3_4:F3 (3/4, want [1, 2]) | 0 | G_V_C_2_3:F2 (2/3, want [1]), G_V_C_3_4:F3 (3/4, want [1, 2]) | 0 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_V_C_3_4:F3 G_V_C_4_5:F2 PARK_G_V_C_4_5_L_04 | no_same_corridor_candidate_improves_the_through_lane |
| D4 | none | 0 | none | 0 | G_V_C_1_2:F0 G_H_2_C_D:F0 G_V_D_1_2:B2 PARK_G_V_D_1_2_R_04 | no_consecutive_straight_lane_to_prefer |
| D5 | G_V_D_2_3:F3 (3/4, want [1, 2]), G_V_D_3_4:F2 (2/3, want [1]) | 0 | G_V_D_2_3:F3 (3/4, want [1, 2]), G_V_D_3_4:F2 (2/3, want [1]) | 0 | G_V_C_1_2:F0 G_H_2_C_D:F3 G_V_D_2_3:F3 G_V_D_3_4:F2 G_V_D_4_5:F1 PARK_G_V_D_4_5_L_04 | no_same_corridor_candidate_improves_the_through_lane |
| D6 | none | 0 | none | 0 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_H_3_B_C:B1 G_V_B_2_3:B0 G_H_2_A_B:B1 PARK_G_H_2_A_B_R_04 | no_consecutive_straight_lane_to_prefer |
| D7 | G_H_2_C_D:F3 (3/4, want [1, 2]) | 0 | G_H_2_C_D:F3 (3/4, want [1, 2]) | 0 | G_V_C_1_2:F0 G_H_2_C_D:F3 G_H_2_D_E:F2 PARK_G_H_2_D_E_L_04 | no_same_corridor_candidate_improves_the_through_lane |
| D8 | G_H_3_B_C:B1 (1/2, want [1]) | 1 | G_H_3_B_C:B1 (1/2, want [1]) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_H_3_B_C:B1 G_H_3_A_B:B2 PARK_G_H_3_A_B_R_04 | baseline_already_uses_preferred_through_lanes |
| D9 | G_H_3_C_D:F0 (0/1, want [0]) | 1 | G_H_3_C_D:F0 (0/1, want [0]) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F0 G_H_3_C_D:F0 G_H_3_D_E:F1 PARK_G_H_3_D_E_L_04 | baseline_already_uses_preferred_through_lanes |
| D10 | G_V_C_2_3:F2 (2/3, want [1]), G_H_4_B_C:B2 (2/3, want [1]) | 0 | G_V_C_2_3:F2 (2/3, want [1]), G_H_4_B_C:B2 (2/3, want [1]) | 0 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_V_C_3_4:F3 G_H_4_B_C:B2 G_H_4_A_B:B3 PARK_G_H_4_A_B_R_04 | no_same_corridor_candidate_improves_the_through_lane |
| D11 | G_V_C_2_3:F0 (0/3, want [1]), G_H_4_C_D:F0 (0/2, want [1]) | 0 | G_V_C_2_3:F0 (0/3, want [1]), G_H_4_C_D:F1 (1/2, want [1]) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F0 G_V_C_3_4:F0 G_H_4_C_D:F1 G_H_4_D_E:F0 PARK_G_H_4_D_E_L_04 | prefers_more_through_lanes |

## Summary

- destinations planned: 11
- changed: ['EXIT_G_H_4_D_E']
- corridor or maneuver changed: []
- unapproved connectors: []
- road lane-change edges added: []
- routes that add a lateral reversal: []
- worst ETA increase: 0.43 s
