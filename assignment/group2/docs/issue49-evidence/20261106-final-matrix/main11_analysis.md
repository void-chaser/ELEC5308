# Fixed-start S -> 11 destinations: formal matrix

Candidate: 2f1a7b29024e10cc388a5b67e5fab29dfa74947d
Criteria: vision_navigation_main11_formal.json
Graph sha256: 2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6

| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.07s/5.42s | latched 113.9m / 91.25s/3.24s | True |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 128.58s/0.91s | latched 113.8m / 156.75s/0.74s | True |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.05s/5.44s | latched 113.8m / 90.51s/3.98s | True |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 60.84s/2.65s | latched 113.8m / 89.84s/1.65s | True |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 62.3s/1.19s | latched 113.9m / 156.07s/4.42s | True |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.0s/5.49s | latched 113.8m / 90.51s/3.98s | True |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / none | latched 113.9m / none | True |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.0s/5.49s | latched 113.9m / 90.4s/4.09s | True |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.44s/5.05s | latched 113.8m / 90.41s/4.08s | True |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.05s/5.44s | latched 113.8m / 90.51s/3.98s | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 61.44s/5.05s | latched 113.7m / 90.22s/4.27s | True |

| target | bay | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | 0.043 / 0.035 | 4.87 / 4.92 |
| D2 | PARK_G_V_B_4_5_L_04 | 0.027 / 0.026 | 4.93 / 4.93 |
| D3 | PARK_G_V_C_4_5_L_04 | 0.028 / 0.028 | 4.95 / 4.95 |
| D4 | PARK_G_V_D_1_2_R_04 | 0.025 / 0.028 | 4.96 / 4.96 |
| D5 | PARK_G_V_D_4_5_L_04 | 0.032 / 0.025 | 4.94 / 4.95 |
| D6 | PARK_G_H_2_A_B_R_04 | 0.033 / 0.027 | 4.93 / 4.96 |
| D7 | PARK_G_H_2_D_E_L_04 | 0.03 / 0.026 | 4.94 / 4.95 |
| D8 | PARK_G_H_3_A_B_R_04 | 0.03 / 0.033 | 4.94 / 4.94 |
| D9 | PARK_G_H_3_D_E_L_04 | 0.03 / 0.026 | 4.93 / 4.96 |
| D10 | PARK_G_H_4_A_B_R_04 | 0.028 / 0.023 | 4.95 / 4.94 |
| D11 | PARK_G_H_4_D_E_L_04 | 0.033 / 0.04 | 4.86 / 4.88 |

| target | route m | est. s | sim A/B (s) | planned/driven lanes | segments passed | handover |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | 652.0 | 144.97 | 180.69 / 208.49 | 5 / 5 | True | True |
| D2 | 946.7 | 208.31 | 244.29 / 270.79 | 7 / 7 | True | True |
| D3 | 538.2 | 117.76 | 144.72 / 172.69 | 4 / 4 | True | True |
| D4 | 383.2 | 86.76 | 104.49 / 132.69 | 3 / 3 | True | True |
| D5 | 663.7 | 146.27 | 172.69 / 200.53 | 5 / 5 | True | True |
| D6 | 652.9 | 145.54 | 180.8 / 209.09 | 5 / 5 | True | True |
| D7 | 391.7 | 87.82 | 102.89 / 130.97 | 3 / 3 | True | True |
| D8 | 518.6 | 115.79 | 142.09 / 169.79 | 4 / 4 | True | True |
| D9 | 532.2 | 117.2 | 141.91 / 169.59 | 4 / 4 | True | True |
| D10 | 663.1 | 146.01 | 179.39 / 207.59 | 5 / 5 | True | True |
| D11 | 682.0 | 148.16 | 179.39 / 207.8 | 5 / 5 | True | True |

Lane and connector coverage above is measured from the recorded poses, not from the plan:
a lane needs a real projected span of at least 10 m and 5 frames, and a connector needs
one continuous trajectory pass through its whole station window.

All 22 PARKED: True
All 22 source unchanged: True
All 22 same candidate: True
All 11 light pairs differ: True
Segments seen: 78/78 (28 unique across 11 routes)

## Junction coverage

- G_B2: right, straight
- G_B3: left, right, straight
- G_B4: straight
- G_C2: right, straight
- G_C3: left, right, straight
- G_C4: left, right, straight
- G_D2: left, right, straight
- G_D3: left, straight
- G_D4: straight

Turns: {'straight': 42, 'left': 18, 'right': 18}
Directed roads: 24/48
Lanes: 29/124
Lane-count distribution: {'1': 8, '2': 44, '3': 28, '4': 20}
Parking side counts: {'right': 10, 'left': 12}
