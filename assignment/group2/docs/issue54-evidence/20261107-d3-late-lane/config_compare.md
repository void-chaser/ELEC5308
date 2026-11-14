# D1-D11 planning: previous config vs new config

- base graph: `examples/webots_demo/waypoints/group2_city_navigation_waypoints.json`
- previous config sha256: `c53df4fd037b572fac98692b1f2fd7d9b66669c85505651af2a028da1de0b2e9`
  (derived graph `2dc9d502c04c9d56b2eed5e6ecbc10b71bbeb750928d0ae96874893fc64954b6`)
- new config sha256: `9d29b69b451b597f5b9955c381202de2feaa82fdf9ef844b8423fd4c3022c8e9`
  (derived graph `d59a2fdce910df66fcf284a3ebc83edc875c48bd1afd0656c41f0387aa32acf9`)
- start profile: `vision_default` `[-1.75, -300.0, 1.5707963267948966]`
- planning entry: `DestinationRouter.plan` (soft straight-lane preference on)

| D | destination | connectors before | connectors after | changed | length before m | length after m | ETA before s | ETA after s | delta s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | G_C2:X08763026 G_C3:C00105 G_B3:C00043 G_B2:C00009 | G_C2:X08763026 G_C3:C00105 G_B3:C00043 G_B2:C00009 | False | 652.0 | 652.0 | 144.97 | 144.97 | +0.00 |
| D2 | EXIT_G_V_B_4_5 | G_C2:C00077 G_D2:C00175 G_D3:C00191 G_C3:C00124 G_B3:C00041 G_B4:C00050 | G_C2:C00077 G_D2:C00175 G_D3:C00191 G_C3:C00124 G_B3:C00041 G_B4:C00050 | False | 946.7 | 946.7 | 208.31 | 208.31 | +0.00 |
| D3 | EXIT_G_V_C_4_5 | G_C2:X08763026 G_C3:C00104 G_C4:C00130 | G_C2:X02727882 G_C3:C00103 G_C4:X03283745 | True | 538.2 | 537.4 | 117.76 | 117.61 | -0.15 |
| D4 | EXIT_G_V_D_1_2 | G_C2:C00074 G_D2:C00171 | G_C2:C00074 G_D2:C00171 | False | 383.2 | 383.2 | 86.76 | 86.76 | +0.00 |
| D5 | EXIT_G_V_D_4_5 | G_C2:C00077 G_D2:C00175 G_D3:C00190 G_D4:C00212 | G_C2:C00077 G_D2:C00175 G_D3:C00190 G_D4:C00212 | False | 663.7 | 663.7 | 146.27 | 146.27 | +0.00 |
| D6 | EXIT_G_H_2_A_B | G_C2:X08763026 G_C3:C00105 G_B3:X06198433 G_B2:C00008 | G_C2:X08763026 G_C3:C00105 G_B3:X06198433 G_B2:C00008 | False | 652.9 | 652.9 | 145.54 | 145.54 | +0.00 |
| D7 | EXIT_G_H_2_D_E | G_C2:C00077 G_D2:C00176 | G_C2:C00077 G_D2:C00176 | False | 391.7 | 391.7 | 87.82 | 87.82 | +0.00 |
| D8 | EXIT_G_H_3_A_B | G_C2:X08763026 G_C3:C00105 G_B3:C00044 | G_C2:X08763026 G_C3:C00105 G_B3:C00044 | False | 518.6 | 518.6 | 115.79 | 115.79 | +0.00 |
| D9 | EXIT_G_H_3_D_E | G_C2:C00073 G_C3:C00102 G_D3:X01647385 | G_C2:C00073 G_C3:C00102 G_D3:X01647385 | False | 532.2 | 532.2 | 117.2 | 117.2 | +0.00 |
| D10 | EXIT_G_H_4_A_B | G_C2:X08763026 G_C3:C00104 G_C4:C00131 G_B4:C00072 | G_C2:X08763026 G_C3:C00104 G_C4:C00131 G_B4:C00072 | False | 663.1 | 663.1 | 146.01 | 146.01 | +0.00 |
| D11 | EXIT_G_H_4_D_E | G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224 | G_C2:C00073 G_C3:C00101 G_C4:C00127 G_D4:C00224 | False | 685.2 | 685.2 | 148.59 | 148.59 | +0.00 |

## Lane assignment

| D | destination | judged lanes after | preferred | straight run after | reversals |
| --- | --- | --- | --- | --- | --- |
| D1 | EXIT_G_V_B_1_2 | G_V_B_2_3:B1 (1/2, preferred) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F2; G_H_3_B_C:B1; G_V_B_2_3:B1 G_V_B_1_2:B0 | 0,0,0 |
| D2 | EXIT_G_V_B_4_5 | G_H_3_C_D:B0 (0/1, preferred), G_V_B_3_4:F2 (2/3) | 1 | G_V_C_1_2:F0; G_H_2_C_D:F3; G_V_D_2_3:F3; G_H_3_C_D:B0 G_H_3_B_C:B0; G_V_B_3_4:F2 G_V_B_4_5:F1 | 0,0,0,0,0 |
| D3 | EXIT_G_V_C_4_5 | G_V_C_2_3:F1 (1/3, preferred), G_V_C_3_4:F2 (2/4, preferred) | 2 | G_V_C_1_2:F0 G_V_C_2_3:F1 G_V_C_3_4:F2 G_V_C_4_5:F2 | 0 |
| D4 | EXIT_G_V_D_1_2 | - | 0 | G_V_C_1_2:F0; G_H_2_C_D:F0; G_V_D_1_2:B2 | 0,0,0 |
| D5 | EXIT_G_V_D_4_5 | G_V_D_2_3:F3 (3/4), G_V_D_3_4:F2 (2/3) | 0 | G_V_C_1_2:F0; G_H_2_C_D:F3; G_V_D_2_3:F3 G_V_D_3_4:F2 G_V_D_4_5:F1 | 0,0,0 |
| D6 | EXIT_G_H_2_A_B | - | 0 | G_V_C_1_2:F0 G_V_C_2_3:F2; G_H_3_B_C:B1; G_V_B_2_3:B0; G_H_2_A_B:B1 | 0,0,0,0 |
| D7 | EXIT_G_H_2_D_E | G_H_2_C_D:F3 (3/4) | 0 | G_V_C_1_2:F0; G_H_2_C_D:F3 G_H_2_D_E:F2 | 0,0 |
| D8 | EXIT_G_H_3_A_B | G_H_3_B_C:B1 (1/2, preferred) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F2; G_H_3_B_C:B1 G_H_3_A_B:B2 | 0,0 |
| D9 | EXIT_G_H_3_D_E | G_H_3_C_D:F0 (0/1, preferred) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F0; G_H_3_C_D:F0 G_H_3_D_E:F1 | 0,0 |
| D10 | EXIT_G_H_4_A_B | G_V_C_2_3:F2 (2/3), G_H_4_B_C:B2 (2/3) | 0 | G_V_C_1_2:F0 G_V_C_2_3:F2 G_V_C_3_4:F3; G_H_4_B_C:B2 G_H_4_A_B:B3 | 0,0 |
| D11 | EXIT_G_H_4_D_E | G_V_C_2_3:F0 (0/3), G_H_4_C_D:F1 (1/2, preferred) | 1 | G_V_C_1_2:F0 G_V_C_2_3:F0 G_V_C_3_4:F0; G_H_4_C_D:F1 G_H_4_D_E:F0 | 0,0 |

## Summary

- destinations planned: 11
- changed connector chain: ['EXIT_G_V_C_4_5']
- corridor or maneuver changed: []
- goal lane or parking bay changed: []
- unapproved connectors: []
- lane-change edges added: []
- lateral reversals added: []
- largest ETA increase: +0.00 s
- largest ETA decrease: -0.15 s
