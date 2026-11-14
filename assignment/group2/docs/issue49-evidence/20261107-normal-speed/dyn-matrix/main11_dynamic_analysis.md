# Fixed-start S -> 11 destinations: formal matrix

Candidate: 1f203e20a810a7835c9a69d14ceab419dd680332
Criteria: vision_navigation_main11_formal.json
Graph sha256: 2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6

| target | destination | bay | side | phase A | phase B | A GO red / first hold | B GO red / first hold | different |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | PARK_G_V_B_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D2 | EXIT_G_V_B_4_5 | PARK_G_V_B_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.9m / 55.99s/0.5s | True |
| D3 | EXIT_G_V_C_4_5 | PARK_G_V_C_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D4 | EXIT_G_V_D_1_2 | PARK_G_V_D_1_2_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 26.16s/2.33s | latched 113.9m / 56.19s/0.3s | True |
| D5 | EXIT_G_V_D_4_5 | PARK_G_V_D_4_5_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.9m / 56.19s/0.3s | True |
| D6 | EXIT_G_H_2_A_B | PARK_G_H_2_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D7 | EXIT_G_H_2_D_E | PARK_G_H_2_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |
| D8 | EXIT_G_H_3_A_B | PARK_G_H_3_A_B_R_04 | right | ERROR / None | PARKED / PARK_COMPLETE | unlatched / 26.35s/2.14s | latched 113.8m / 55.77s/0.72s | True |
| D9 | EXIT_G_H_3_D_E | PARK_G_H_3_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.69s/2.8s | latched 113.9m / 55.99s/0.5s | True |
| D10 | EXIT_G_H_4_A_B | PARK_G_H_4_A_B_R_04 | right | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.69s/2.8s | latched 113.9m / 56.19s/0.3s | True |
| D11 | EXIT_G_H_4_D_E | PARK_G_H_4_D_E_L_04 | left | PARKED / PARK_COMPLETE | PARKED / PARK_COMPLETE | unlatched / 25.9s/2.59s | latched 113.8m / 55.77s/0.72s | True |

| target | bay | position error A/B (m) | heading error A/B (deg) |
| --- | --- | --- | --- |
| D1 | PARK_G_V_B_1_2_R_04 | 0.027 / 0.029 | 4.93 / 4.93 |
| D2 | PARK_G_V_B_4_5_L_04 | 0.026 / 0.03 | 4.94 / 4.94 |
| D3 | PARK_G_V_C_4_5_L_04 | 0.031 / 0.024 | 4.94 / 4.94 |
| D4 | PARK_G_V_D_1_2_R_04 | 0.038 / 0.028 | 4.95 / 4.94 |
| D5 | PARK_G_V_D_4_5_L_04 | 0.028 / 0.019 | 4.95 / 4.9 |
| D6 | PARK_G_H_2_A_B_R_04 | 0.033 / 0.029 | 4.96 / 4.95 |
| D7 | PARK_G_H_2_D_E_L_04 | 0.029 / 0.031 | 4.95 / 4.96 |
| D8 | PARK_G_H_3_A_B_R_04 | 293.79 / 0.025 | 89.94 / 4.95 |
| D9 | PARK_G_H_3_D_E_L_04 | 0.031 / 0.023 | 4.96 / 4.89 |
| D10 | PARK_G_H_4_A_B_R_04 | 0.041 / 0.028 | 4.9 / 4.94 |
| D11 | PARK_G_H_4_D_E_L_04 | 0.042 / 0.039 | 4.9 / 4.88 |

| target | route m | est. s | sim A/B (s) | planned/driven lanes | segments passed | handover |
| --- | --- | --- | --- | --- | --- | --- |
| D1 | 652.0 | 144.97 | 168.49 / 207.79 | 5 / 5 | True | True |
| D2 | 946.7 | 208.31 | 227.99 / 255.99 | 7 / 7 | True | True |
| D3 | 538.2 | 117.76 | 144.19 / 172.09 | 4 / 4 | True | True |
| D4 | 383.2 | 86.76 | 103.79 / 131.69 | 3 / 3 | True | True |
| D5 | 663.7 | 146.27 | 171.69 / 199.99 | 5 / 5 | True | True |
| D6 | 652.9 | 145.54 | 168.47 / 196.6 | 5 / 5 | True | True |
| D7 | 391.7 | 87.82 | 102.99 / 131.19 | 3 / 3 | True | True |
| D8 | 518.6 | 115.79 | 37.0 / 169.29 | 4 / 1 | False | False |
| D9 | 532.2 | 117.2 | 140.89 / 169.09 | 4 / 4 | True | True |
| D10 | 663.1 | 146.01 | 178.8 / 206.69 | 5 / 5 | True | True |
| D11 | 682.0 | 148.16 | 178.59 / 206.79 | 5 / 5 | True | True |

Lane and connector coverage above is measured from the recorded poses, not from the plan:
a lane needs a real projected span of at least 10 m and 5 frames, and a connector needs
one continuous trajectory pass through its whole station window.

All 22 PARKED: False
All 22 source unchanged: True
All 22 same candidate: True
All 11 light pairs differ: True
Segments seen: 75/78 (28 unique across 11 routes)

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
Lane-count distribution: {'1': 8, '2': 43, '3': 26, '4': 20}
Parking side counts: {'right': 10, 'left': 12}
