# Fixed-start S -> 11 destinations: formal matrix

Candidate: f71ffe502c1708f1f3628a25abe11b2b0a2ec61c
Criteria: vision_navigation_main11_formal.json
Graph sha256: 2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6

| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.9m / 55.99s/0.5s | True |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.69s/2.8s | latched 113.9m / 55.99s/0.5s | True |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.8m / 55.77s/0.72s | True |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.9m / 55.99s/0.5s | True |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.8m / 55.77s/0.72s | True |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.69s/2.8s | latched 113.8m / 55.77s/0.72s | True |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.9m / 55.99s/0.5s | True |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.35s/2.14s | latched 113.9m / 55.99s/0.5s | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |

| target | bay | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | 0.027 / 0.026 | 4.93 / 4.93 |
| D2 | PARK_G_V_B_4_5_L_04 | 0.028 / 0.03 | 4.94 / 4.94 |
| D3 | PARK_G_V_C_4_5_L_04 | 0.031 / 0.024 | 4.94 / 4.94 |
| D4 | PARK_G_V_D_1_2_R_04 | 0.038 / 0.028 | 4.95 / 4.96 |
| D5 | PARK_G_V_D_4_5_L_04 | 0.028 / 0.038 | 4.95 / 4.92 |
| D6 | PARK_G_H_2_A_B_R_04 | 0.027 / 0.026 | 4.94 / 4.96 |
| D7 | PARK_G_H_2_D_E_L_04 | 0.033 / 0.031 | 4.91 / 4.96 |
| D8 | PARK_G_H_3_A_B_R_04 | 0.018 / 0.025 | 4.9 / 4.95 |
| D9 | PARK_G_H_3_D_E_L_04 | 0.029 / 0.023 | 4.93 / 4.89 |
| D10 | PARK_G_H_4_A_B_R_04 | 0.031 / 0.029 | 4.94 / 4.96 |
| D11 | PARK_G_H_4_D_E_L_04 | 0.042 / 0.039 | 4.9 / 4.88 |

| target | route m | est. s | sim A/B (s) | planned/driven lanes | segments passed | handover |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | 652.0 | 144.97 | 168.29 / 207.79 | 5 / 5 | True | True |
| D2 | 946.7 | 208.31 | 227.99 / 255.69 | 7 / 7 | True | True |
| D3 | 538.2 | 117.76 | 143.99 / 171.89 | 4 / 4 | True | True |
| D4 | 383.2 | 86.76 | 103.89 / 131.89 | 3 / 3 | True | True |
| D5 | 663.7 | 146.27 | 171.71 / 199.89 | 5 / 5 | True | True |
| D6 | 652.9 | 145.54 | 168.99 / 196.49 | 5 / 5 | True | True |
| D7 | 391.7 | 87.82 | 103.09 / 131.04 | 3 / 3 | True | True |
| D8 | 518.6 | 115.79 | 141.19 / 168.92 | 4 / 4 | True | True |
| D9 | 532.2 | 117.2 | 141.69 / 168.8 | 4 / 4 | True | True |
| D10 | 663.1 | 146.01 | 178.79 / 206.59 | 5 / 5 | True | True |
| D11 | 682.0 | 148.16 | 178.79 / 206.49 | 5 / 5 | True | True |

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
