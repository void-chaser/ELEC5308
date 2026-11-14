# D1-D11 route regression: before and after the C3 left exit

Same fixed start S and the same planner/cost model in both columns. Distance is the
planned route length; physical ETA is the vision_route_time_v2 estimate from the
speeds the vehicle executes. The C3 connector changes only D2 and D10.

| D | destination | before m | after m | delta m | before ETA s | after ETA s | delta s | changed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | 652.0 | 652.0 | +0.0 | 144.97 | 144.97 | +0.00 | no |
| D2 | EXIT_G_V_B_4_5 | 946.7 | 673.2 | -273.5 | 208.31 | 148.27 | -60.04 | yes |
| D3 | EXIT_G_V_C_4_5 | 537.4 | 537.4 | +0.0 | 117.61 | 117.61 | +0.00 | no |
| D4 | EXIT_G_V_D_1_2 | 383.2 | 383.2 | +0.0 | 86.76 | 86.76 | +0.00 | no |
| D5 | EXIT_G_V_D_4_5 | 663.7 | 663.7 | +0.0 | 146.27 | 146.27 | +0.00 | no |
| D6 | EXIT_G_H_2_A_B | 652.9 | 652.9 | +0.0 | 145.54 | 145.54 | +0.00 | no |
| D7 | EXIT_G_H_2_D_E | 391.7 | 391.7 | +0.0 | 87.82 | 87.82 | +0.00 | no |
| D8 | EXIT_G_H_3_A_B | 518.6 | 518.6 | +0.0 | 115.79 | 115.79 | +0.00 | no |
| D9 | EXIT_G_H_3_D_E | 532.2 | 532.2 | +0.0 | 117.20 | 117.20 | +0.00 | no |
| D10 | EXIT_G_H_4_A_B | 663.1 | 647.9 | -15.2 | 146.01 | 145.48 | -0.53 | yes |
| D11 | EXIT_G_H_4_D_E | 685.2 | 685.2 | +0.0 | 148.59 | 148.59 | +0.00 | no |

## Route detail after the change

| D | connectors after | lanes after |
| --- | --- | --- |
| D1 | G_C2:X08763026 G_C3:C00105 G_B3:C00043 G_B2:C00009 | G_V_C_1_2:F0 -> G_V_C_2_3:F2 -> G_H_3_B_C:B1 -> G_V_B_2_3:B1 -> G_V_B_1_2:B0 -> PARK_G_V_B_1_2_R_04 |
| D2 | G_C2:X08763026 G_C3:X03760562 G_B3:C00041 G_B4:C00050 | G_V_C_1_2:F0 -> G_V_C_2_3:F2 -> G_H_3_B_C:B0 -> G_V_B_3_4:F2 -> G_V_B_4_5:F1 -> PARK_G_V_B_4_5_L_04 |
| D3 | G_C2:X02727882 G_C3:C00103 G_C4:X03283745 | G_V_C_1_2:F0 -> G_V_C_2_3:F1 -> G_V_C_3_4:F2 -> G_V_C_4_5:F2 -> PARK_G_V_C_4_5_L_04 |
| D4 | G_C2:C00074 G_D2:C00171 | G_V_C_1_2:F0 -> G_H_2_C_D:F0 -> G_V_D_1_2:B2 -> PARK_G_V_D_1_2_R_04 |
| D5 | G_C2:C00077 G_D2:C00175 G_D3:C00190 G_D4:C00212 | G_V_C_1_2:F0 -> G_H_2_C_D:F3 -> G_V_D_2_3:F3 -> G_V_D_3_4:F2 -> G_V_D_4_5:F1 -> PARK_G_V_D_4_5_L_04 |
| D6 | G_C2:X08763026 G_C3:C00105 G_B3:X06198433 G_B2:C00008 | G_V_C_1_2:F0 -> G_V_C_2_3:F2 -> G_H_3_B_C:B1 -> G_V_B_2_3:B0 -> G_H_2_A_B:B1 -> PARK_G_H_2_A_B_R_04 |
| D7 | G_C2:C00077 G_D2:C00176 | G_V_C_1_2:F0 -> G_H_2_C_D:F3 -> G_H_2_D_E:F2 -> PARK_G_H_2_D_E_L_04 |
| D8 | G_C2:X08763026 G_C3:C00105 G_B3:C00044 | G_V_C_1_2:F0 -> G_V_C_2_3:F2 -> G_H_3_B_C:B1 -> G_H_3_A_B:B2 -> PARK_G_H_3_A_B_R_04 |
| D9 | G_C2:C00073 G_C3:C00102 G_D3:X01647385 | G_V_C_1_2:F0 -> G_V_C_2_3:F0 -> G_H_3_C_D:F0 -> G_H_3_D_E:F1 -> PARK_G_H_3_D_E_L_04 |
| D10 | G_C2:X08763026 G_C3:X03760562 G_B3:C00041 G_B4:C00051 | G_V_C_1_2:F0 -> G_V_C_2_3:F2 -> G_H_3_B_C:B0 -> G_V_B_3_4:F2 -> G_H_4_A_B:B3 -> PARK_G_H_4_A_B_R_04 |
| D11 | G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224 | G_V_C_1_2:F0 -> G_V_C_2_3:F0 -> G_V_C_3_4:F0 -> G_H_4_C_D:F1 -> G_H_4_D_E:F0 -> PARK_G_H_4_D_E_L_04 |

## Why each route changed or did not change

- **D1 EXIT_G_V_B_1_2**: Unchanged: the C3 left exit is not on the D1 shortest-time route.
- **D2 EXIT_G_V_B_4_5**: Direct route: C3 left F2->B0 removes the east G_D2/G_D3 loop; C2->C3->B3->B4 and the original bay remain.
- **D3 EXIT_G_V_C_4_5**: Unchanged: C2 X exits to the middle lane F1, C3 C00103 stays in the central lane F2, and C4 X moves left to the bay lane only after C4.
- **D4 EXIT_G_V_D_1_2**: Unchanged: no shorter connection exists on its route.
- **D5 EXIT_G_V_D_4_5**: Unchanged: no shorter connection exists on its route.
- **D6 EXIT_G_H_2_A_B**: Unchanged: it already uses the C2 X connector and the B3 left exit selection; the new C3 left is not shorter for D6.
- **D7 EXIT_G_H_2_D_E**: Unchanged: the C3 left exit is not on its route.
- **D8 EXIT_G_H_3_A_B**: Unchanged: it still uses the C2 X connector and the C3 right turn; the new left exit is not on its route.
- **D9 EXIT_G_H_3_D_E**: Unchanged: it still uses the D3 H_3_C_D -> H_3_D_E exit selection.
- **D10 EXIT_G_H_4_A_B**: Changed and re-driven: the new C3 left exit gives a shorter legal corner C2->C3 left->B3 right->B4 left into the same westbound approach lane, saving 15.2 m; native D10 ended PARKED in the same bay (d10-recheck/).
- **D11 EXIT_G_H_4_D_E**: Unchanged: the preferred route C2 C00073->F0, C3 C00101->F0, C4 C00127, D4 C00224 still holds.

## D3 and D11 checks

- **D3** still runs C2 X -> G_V_C_2_3:F1 (middle of three), C3 C00103 ->
  G_V_C_3_4:F2 (central of four), then C4 X -> G_V_C_4_5:F2 and the bay.
  It does not move left before C4.
- **D11** still runs C2 C00073 -> G_V_C_2_3:F0, C3 C00101 ->
  G_V_C_3_4:F0, C4 C00127, D4 C00224; its preferred route is unchanged.
