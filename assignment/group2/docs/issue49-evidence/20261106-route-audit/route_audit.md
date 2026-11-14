# Eleven-route audit: baseline vs this round

Baseline commit: 2fab1ac
Graph sha256: 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb

| D | destination | bay | before m | now m | delta | before est s | now est s | junctions | turns now | repeated | changed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | 965.72 | 965.7 | -0.0 | 99.91 | 210.03 | 6 | {'straight': 2, 'right': 3, 'left': 1} | G_C2 | False |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | 946.69 | 946.7 | 0.0 | 95.47 | 208.31 | 6 | {'right': 2, 'left': 2, 'straight': 2} | none | False |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | 800.02 | 800.0 | -0.0 | 80.93 | 177.96 | 5 | {'right': 2, 'left': 2, 'straight': 1} | none | False |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | 383.2 | 383.2 | 0.0 | 43.0 | 86.76 | 2 | {'right': 2} | none | False |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | 663.7 | 663.7 | 0.0 | 62.0 | 146.27 | 4 | {'right': 1, 'left': 1, 'straight': 2} | none | False |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | 981.91 | 981.9 | -0.0 | 97.79 | 211.13 | 6 | {'straight': 3, 'right': 3} | G_C2 | False |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | 391.73 | 391.7 | -0.0 | 41.77 | 87.82 | 2 | {'right': 1, 'straight': 1} | none | False |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | 1100.66 | 1100.7 | 0.0 | 110.14 | 238.53 | 7 | {'straight': 2, 'right': 4, 'left': 1} | G_C2 | False |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | 813.86 | 813.9 | 0.0 | 79.37 | 177.83 | 5 | {'straight': 2, 'right': 2, 'left': 1} | none | False |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | 944.56 | 921.4 | -23.2 | 84.79 | 205.52 | 6 | {'right': 2, 'left': 3, 'straight': 1} | none | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | 682.01 | 682.0 | -0.0 | 67.64 | 148.16 | 4 | {'straight': 3, 'right': 1} | none | False |

## Why each long route is long

- **D1 EXIT_G_V_B_1_2**: the shortest candidate G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2 would save 313.7 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
- **D2 EXIT_G_V_B_4_5**: the shortest candidate G_C4 left G_V_C_3_4:F3 -> G_H_4_B_C:B0 would save 16.9 m and is rejected for left_exit_not_the_leftmost_lane, lane_change_inside_the_junction.
- **D3 EXIT_G_V_C_4_5**: the shortest candidate G_C4 straight G_V_C_3_4:F0 -> G_V_C_4_5:F2 would save 262.2 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
- **D4 EXIT_G_V_D_1_2**: no shorter connection candidate exists at all.
- **D5 EXIT_G_V_D_4_5**: no shorter connection candidate exists at all.
- **D6 EXIT_G_H_2_A_B**: the shortest candidate G_C3 left G_H_3_C_D:B0 -> G_V_C_2_3:B0 would save 46.0 m and is rejected for left_exit_not_the_leftmost_lane.
- **D7 EXIT_G_H_2_D_E**: the shortest candidate G_D2 straight G_H_2_C_D:F0 -> G_H_2_D_E:F2 would save 8.9 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
- **D8 EXIT_G_H_3_A_B**: the shortest candidate G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2 would save 582.0 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
- **D9 EXIT_G_H_3_D_E**: the shortest candidate G_D2 left G_H_2_C_D:F3 -> G_V_D_2_3:F0 would save 292.3 m and is rejected for left_exit_not_the_leftmost_lane, lane_change_inside_the_junction.
- **D10 EXIT_G_H_4_A_B**: the shortest candidate G_C2 straight G_V_C_1_2:F0 -> G_V_C_2_3:F2 would save 258.3 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
- **D11 EXIT_G_H_4_D_E**: the shortest candidate G_D3 straight G_V_D_2_3:F3 -> G_V_D_3_4:F0 would save 22.0 m and is rejected for exit_not_the_generator_straight_mapping, lane_change_inside_the_junction, conflicts_with_a_permitted_path.
