# D1-D11 route comparison: base vs exit selection

- base graph: `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb`
- selected graph: `2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6`

| D | destination | before m | after m | delta m | before est s | after est s | J before -> after | turns after | repeated after | generated connector used |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | 965.7 | 652.0 | -313.7 | 210.03 | 144.97 | 6 -> 4 | straight 2, left 2 | none | G_C2:X08763026 |
| D2 | EXIT_G_V_B_4_5 | 946.7 | 946.7 | 0.0 | 208.31 | 208.31 | 6 -> 6 | straight 2, left 2, right 2 | none | none |
| D3 | EXIT_G_V_C_4_5 | 800.0 | 538.2 | -261.8 | 177.96 | 117.76 | 5 -> 3 | straight 3 | none | G_C2:X08763026 |
| D4 | EXIT_G_V_D_1_2 | 383.2 | 383.2 | 0.0 | 86.76 | 86.76 | 2 -> 2 | right 2 | none | none |
| D5 | EXIT_G_V_D_4_5 | 663.7 | 663.7 | 0.0 | 146.27 | 146.27 | 4 -> 4 | straight 2, left 1, right 1 | none | none |
| D6 | EXIT_G_H_2_A_B | 981.9 | 652.9 | -329.0 | 211.13 | 145.54 | 6 -> 4 | straight 1, left 2, right 1 | none | G_C2:X08763026, G_B3:X06198433 |
| D7 | EXIT_G_H_2_D_E | 391.7 | 391.7 | 0.0 | 87.82 | 87.82 | 2 -> 2 | straight 1, right 1 | none | none |
| D8 | EXIT_G_H_3_A_B | 1100.7 | 518.6 | -582.1 | 238.53 | 115.79 | 7 -> 3 | straight 2, left 1 | none | G_C2:X08763026 |
| D9 | EXIT_G_H_3_D_E | 813.9 | 532.2 | -281.7 | 177.83 | 117.2 | 5 -> 3 | straight 2, right 1 | none | G_D3:X01647385 |
| D10 | EXIT_G_H_4_A_B | 921.4 | 663.1 | -258.3 | 205.52 | 146.01 | 6 -> 4 | straight 3, left 1 | none | G_C2:X08763026 |
| D11 | EXIT_G_H_4_D_E | 682.0 | 682.0 | 0.0 | 148.16 | 148.16 | 4 -> 4 | straight 3, right 1 | none | none |
