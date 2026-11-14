# Nine-junction exit-selection candidate matrix

- base graph sha256: `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb`
- rule: `junction_exit_select_v2` (generator 1.0.0)
- config sha256: `ee8821bf05411bd071814a7ac1e519c5b44a79b851d72116c2b0355bfa127b3d`
- present connectors: 228
- absent candidates: 232
- statically accepted: 93
- rejected: 139
- route enabled (planned evidence): 14
- candidate unverified (not routed): 79

## Released connectors

| id | junction | entry | exit | lanes | geometry R m | merge yield | evidence |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `G_B2:X00643327` | G_B2 | G_V_B_1_2:F0 | G_V_B_2_3:F1 | F0->F1 | 102.617 | False | probe:G_B2 |
| `G_B3:X06198433` | G_B3 | G_H_3_B_C:B1 | G_V_B_2_3:B0 | B1->B0 | 11.0475 | True | main11:D6 |
| `G_B3:X09324864` | G_B3 | G_V_B_3_4:B1 | G_V_B_2_3:B1 | B1->B1 | 23616302.4823 | True | probe:G_B3 |
| `G_B4:X02151832` | G_B4 | G_H_4_A_B:F2 | G_H_4_B_C:F2 | F2->F2 | None | True | probe:G_B4 |
| `G_C2:X02727882` | G_C2 | G_V_C_1_2:F0 | G_V_C_2_3:F1 | F0->F1 | 102.617 | False | main11:D3 |
| `G_C2:X08763026` | G_C2 | G_V_C_1_2:F0 | G_V_C_2_3:F2 | F0->F2 | 53.1146 | True | main11:D1/D3/D8/D10 |
| `G_C3:X03760562` | G_C3 | G_V_C_2_3:F2 | G_H_3_B_C:B0 | F2->B0 | 9.0534 | True | main11:D2; native:D2 |
| `G_C3:X09252230` | G_C3 | G_V_C_2_3:F1 | G_V_C_3_4:F0 | F1->F0 | 102.6179 | True | probe:G_C3 |
| `G_C4:X01147897` | G_C4 | G_V_C_4_5:B1 | G_V_C_3_4:B0 | B1->B0 | 102.617 | True | probe:G_C4 |
| `G_C4:X03283745` | G_C4 | G_V_C_3_4:F2 | G_V_C_4_5:F2 | F2->F2 | 23616319.7423 | True | main11:D3 |
| `G_D2:X09125403` | G_D2 | G_V_D_1_2:F1 | G_V_D_2_3:F0 | F1->F0 | 102.6179 | True | probe:G_D2 |
| `G_D3:X01647385` | G_D3 | G_H_3_C_D:F0 | G_H_3_D_E:F1 | F0->F1 | 102.6174 | False | main11:D9 |
| `G_D3:X05648775` | G_D3 | G_V_D_2_3:F1 | G_V_D_3_4:F0 | F1->F0 | 102.6179 | True | probe:G_D3 |
| `G_D4:X02927298` | G_D4 | G_V_D_3_4:F1 | G_V_D_4_5:F1 | F1->F1 | 23616319.7423 | True | probe:G_D4 |

## Rejected candidate reasons

- `conflict_with`: 70
- `crosses_owned_lane`: 42
- `exit_not_turn_ready`: 90
