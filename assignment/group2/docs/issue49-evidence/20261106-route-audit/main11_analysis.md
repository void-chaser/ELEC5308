# Fixed-start S -> 11 destinations: formal matrix

Candidate: f30067ee088e1d8ee90b9551daee75d6c8afd9c8
Criteria: vision_navigation_main11_formal.json
Graph sha256: 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb

| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.9m / 90.62s/3.87s | True |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 62.3s/1.19s | latched 113.8m / 156.75s/0.74s | True |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 128.56s/0.93s | latched 113.8m / 156.75s/0.74s | True |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/2.01s | latched 113.9m / 90.74s/0.75s | True |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 126.8s/5.69s | latched 113.9m / 154.78s/5.71s | True |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.44s/5.05s | latched 113.8m / 90.41s/4.08s | True |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / none | latched 113.8m / none | True |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.45s/5.04s | latched 113.9m / 90.62s/3.87s | True |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.9m / 90.62s/3.87s | True |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 128.58s/0.91s | latched 113.8m / 156.75s/0.74s | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.48s/5.01s | latched 113.7m / 90.22s/4.27s | True |

| target | bay | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | 0.025 / 0.028 | 4.9 / 4.92 |
| D2 | PARK_G_V_B_4_5_L_04 | 0.041 / 0.026 | 4.88 / 4.93 |
| D3 | PARK_G_V_C_4_5_L_04 | 0.035 / 0.028 | 4.92 / 4.94 |
| D4 | PARK_G_V_D_1_2_R_04 | 0.03 / 0.028 | 4.96 / 4.97 |
| D5 | PARK_G_V_D_4_5_L_04 | 0.044 / 0.028 | 4.91 / 4.95 |
| D6 | PARK_G_H_2_A_B_R_04 | 0.022 / 0.027 | 4.93 / 4.95 |
| D7 | PARK_G_H_2_D_E_L_04 | 0.03 / 0.029 | 4.94 / 4.93 |
| D8 | PARK_G_H_3_A_B_R_04 | 0.036 / 0.027 | 4.92 / 4.92 |
| D9 | PARK_G_H_3_D_E_L_04 | 0.04 / 0.039 | 4.88 / 4.88 |
| D10 | PARK_G_H_4_A_B_R_04 | 0.048 / 0.028 | 4.88 / 4.91 |
| D11 | PARK_G_H_4_D_E_L_04 | 0.033 / 0.04 | 4.89 / 4.88 |

| target | route m | est. s | sim A/B (s) | planned/driven lanes | segments passed | handover |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | 965.7 | 210.03 | 246.69 / 275.19 | 7 / 7 | True | True |
| D2 | 946.7 | 208.31 | 242.89 / 270.79 | 7 / 7 | True | True |
| D3 | 800.0 | 177.96 | 202.38 / 231.3 | 6 / 6 | True | True |
| D4 | 383.2 | 86.76 | 104.6 / 132.27 | 3 / 3 | True | True |
| D5 | 663.7 | 146.27 | 172.89 / 200.59 | 5 / 5 | True | True |
| D6 | 981.9 | 211.13 | 245.49 / 273.89 | 7 / 7 | True | True |
| D7 | 391.7 | 87.82 | 103.29 / 131.39 | 3 / 3 | True | True |
| D8 | 1100.7 | 238.53 | 287.79 / 315.49 | 8 / 8 | True | True |
| D9 | 813.9 | 177.83 | 217.99 / 246.09 | 6 / 6 | True | True |
| D10 | 921.4 | 205.52 | 245.09 / 270.57 | 7 / 7 | True | True |
| D11 | 682.0 | 148.16 | 179.59 / 207.49 | 5 / 5 | True | True |

Lane and connector coverage above is measured from the recorded poses, not from the plan:
a lane needs a real projected span of at least 10 m and 5 frames, and a connector needs
one continuous trajectory pass through its whole station window.

All 22 PARKED: True
All 22 source unchanged: True
All 22 same candidate: True
All 11 light pairs differ: True
Segments seen: 106/106 (30 unique across 11 routes)

## Junction coverage

- G_B2: left, right, straight
- G_B3: left, right
- G_B4: left, straight
- G_C2: right, straight
- G_C3: right, straight
- G_C4: right, straight
- G_D2: left, right, straight
- G_D3: left, right, straight
- G_D4: right, straight

Turns: {'straight': 38, 'right': 46, 'left': 22}
Directed roads: 27/48
Lanes: 31/124
Lane-count distribution: {'1': 16, '2': 40, '3': 32, '4': 40}
Parking side counts: {'right': 10, 'left': 12}
