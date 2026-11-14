# D10 recheck after the C3 connector changed its shortest route

The new C3 left exit `G_C3:X03760562` also shortens D10
(`EXIT_G_H_4_A_B`), so D10 was re-driven on the final graph.  This is not part
of the D2 requirement; it closes the evidence gap created by the D10 route
change.

Status: **PASS**, **PARKED** in `PARK_G_H_4_A_B_R_04`.

| item | value |
| --- | --- |
| world | `group2_city_demo.wbt`, SHA-256 `febf6dc7024939754cd5e8f2d62329131fc9f9221553de3bd0c0ba9f17edbdfa` |
| config SHA-256 | `ee8821bf05411bd071814a7ac1e519c5b44a79b851d72116c2b0355bfa127b3d` |
| derived graph SHA-256 | `d33a31a438249126f935ca76434002a1e102bff63f7d5b523d0dce197d34fa0c` |
| frame trace | 16,244 frames, 176,336,880 bytes, SHA-256 `1b7b1d925b5d15418fd9dd5245360d90baa1708ee4d1c978c526d03cb0512cbf` |
| planned route | 647.89 m, estimated 145.48 s |
| driven | 613.31 m road + 34.73 m parking = 648.07 m |
| final | PARKED, PARK_COMPLETE, (-236.53, 134.248), -175.077° |
| bay error | 0.030 m position, 4.92° heading |

## Route (frame trace)

| junction | connector | action | entry | exit | heading change |
| --- | --- | --- | --- | --- | --- |
| G_C2 | `G_C2:X08763026` | straight | `G_V_C_1_2:F0` | `G_V_C_2_3:F2` | 91.5° → 89.65° |
| G_C3 | `G_C3:X03760562` | left | `G_V_C_2_3:F2` | `G_H_3_B_C:B0` | 89.07° → -178.96° |
| G_B3 | `G_B3:C00041` | right | `G_H_3_B_C:B0` | `G_V_B_3_4:F2` | -179.12° → 88.5° |
| G_B4 | `G_B4:C00051` | left | `G_V_B_3_4:F2` | `G_H_4_A_B:B3` | 89.64° → -176.85° |

The new route replaces the old C3 straight → C4 left → B4 straight sequence
(`G_C3:C00104`, `G_C4:C00131`, `G_B4:C00072`, 663.1 m) with the C3 left,
B3 right and B4 left sequence above (647.9 m), saving 15.2 m.  Both end on the
same `G_H_4_A_B:B3` parking-approach lane and bay.

## Merge gate and handover

- C3 merge gate: coverage `1`, states
  {"clear":979,"unknown":57,"not_required":349}, max conflict wait
  0 s, max unknown wait
  0.57 s (bounded 8 s).
- Visual handover: G_C2 0.3 s / 1.342 m / confidence 0.8938; G_C3 0.31 s / 1.132 m / confidence 0.8932; G_B3 0.31 s / 1.355 m / confidence 0.8934; G_B4 0.31 s / 1.02 m / confidence 0.8939.

## Screenshots

`01-ready.png`, `02-go-clicked.png`, `03-driving.png`,
`04-traffic-wait.png`, `05-parking-approach.png`,
`07-parking-execute.png`, `08-parked.png`, `09-final.png`,
`10-webots-parked.png`; the timeline is `ui_result.json`.
