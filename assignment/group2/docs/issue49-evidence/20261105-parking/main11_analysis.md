# Fixed-start S -> 11 destinations: formal matrix

Candidate: ea1cb93c3aef58d14c7a6182c9c2110a2725816e
Criteria: vision_navigation_main11_formal.json
Graph sha256: 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb

| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.8m / 90.41s/4.08s | True |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 128.56s/0.93s | latched 113.8m / 156.75s/0.74s | True |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 62.3s/1.19s | latched 113.8m / 156.75s/0.74s | True |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 60.84s/2.65s | latched 113.8m / 89.84s/1.65s | True |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 62.3s/1.19s | latched 113.7m / 155.95s/4.54s | True |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.9m / 90.62s/3.87s | True |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / none | latched 113.9m / none | True |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.44s/5.05s | latched 113.8m / 90.41s/4.08s | True |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.45s/5.04s | latched 113.9m / 90.62s/3.87s | True |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 62.3s/1.19s | latched 113.9m / 154.78s/5.71s | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.8m / 90.41s/4.08s | True |

| target | bay | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | 0.025 / 0.028 | 4.9 / 4.9 |
| D2 | PARK_G_V_B_4_5_L_04 | 0.026 / 0.026 | 4.95 / 4.93 |
| D3 | PARK_G_V_C_4_5_L_04 | 0.028 / 0.028 | 4.95 / 4.94 |
| D4 | PARK_G_V_D_1_2_R_04 | 0.025 / 0.028 | 4.96 / 4.96 |
| D5 | PARK_G_V_D_4_5_L_04 | 0.032 / 0.031 | 4.94 / 4.92 |
| D6 | PARK_G_H_2_A_B_R_04 | 0.035 / 0.025 | 4.87 / 4.94 |
| D7 | PARK_G_H_2_D_E_L_04 | 0.03 / 0.026 | 4.94 / 4.95 |
| D8 | PARK_G_H_3_A_B_R_04 | 0.028 / 0.024 | 4.92 / 4.93 |
| D9 | PARK_G_H_3_D_E_L_04 | 0.051 / 0.039 | 4.86 / 4.88 |
| D10 | PARK_G_H_4_A_B_R_04 | 0.038 / 0.038 | 4.92 / 4.92 |
| D11 | PARK_G_H_4_D_E_L_04 | 0.033 / 0.036 | 4.89 / 4.89 |

All 22 PARKED: True
All 22 source unchanged: True
All 22 same candidate: True
All 11 light pairs differ: True
Segments seen: 106/106 (32 unique across 11 routes)

## Junction coverage

- G_B2: left, right, straight
- G_B3: left, right
- G_B4: straight
- G_C2: right, straight
- G_C3: right, straight
- G_C4: right, straight
- G_D2: left, right, straight
- G_D3: left, right, straight
- G_D4: left, right, straight

Turns: {'straight': 42, 'right': 44, 'left': 20}
Directed roads: 29/48
Lanes: 33/124
Lane-count distribution: {'1': 14, '2': 40, '3': 34, '4': 40}
Parking side counts: {'right': 10, 'left': 12}
