# Manual mesh samples for the directed lane-boundary policy (issue #23)

run-id: issue23-r1-20261023-a
world: examples/webots_demo/worlds/group2_city_demo.wbt
sha256: aa689ec12ebf9f7c9c1f3a1d740796ce59770e79cdef071fedaa5121815ef22b

These are hand-checked samples taken from the checked-in world text, not from
the generator. Each row is one white dash that the oracle claims lies on a
permitted boundary line inside the crossing's swept interval. The quoted
coordinate block was copied out of GRID_WHITE with Select-String, and each
block occurs exactly once in the file.

Three roads are sampled, chosen to cover both axes and two lane counts:

| road | lanes each way | axis | world length | crossings in policy |
|---|---|---|---|---|
| G_V_B_2_3 | 2 | north (unit +Y) | 104.0 m | 4 |
| G_H_4_A_B | 4 | east (unit +X) | 127.0 m | 12 |
| G_V_C_3_4 | 4 | north (unit +Y) | 104.0 m | 12 |

A fourth road, G_V_B_1_2 (one lane each way), is included as the negative
sample: it carries no interior divider and therefore no crossing at all.

Frame convention for every row: s is arc length from Road.wayPoints[0] (that
is, from the trimmed junction arm end); offset is metres along (-uy, ux) from
the road centre line. F traffic uses the positive side, B traffic the negative
side, which is why the same two physical dashed lines serve both directions.

## 1. G_V_B_2_3 - 2 lanes each way, unit (0, +1), origin (-150, -127)

Policy interval for every crossing on this road: [20.0, 59.0], so the swept
interval is [20.0, 84.0] and the road is 104.0 m long (20 m exclusion at each
end).

### F direction, boundary offset +3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | -153.425 -104 0.045, -153.425 -100 0.045, -153.575 -100 0.045, -153.575 -104 0.045 | first dash fully inside the sweep |
| s = 53.0 - 57.0 | -153.425 -74 0.045, -153.425 -70 0.045, -153.575 -70 0.045, -153.575 -74 0.045 | last dash inside the sweep |
| s = 63.0 - 67.0 | -153.425 -64 0.045, -153.425 -60 0.045, -153.575 -60 0.045, -153.575 -64 0.045 | first dash past the sweep |

x = -153.5 is 3.5 m to the left of the centre line at x = -150, y runs north,
and the dash is 0.15 m wide (-153.425 to -153.575) and 4 m long (-104 to
-100), which is the 4 m / 10 m dash train. Ten dashes exist on this line at
s = 3, 13, 23 ... 93; the checked interval [20, 84] starts 3 m after a dash
start and ends 1 m after one, inside the half-pitch tolerance.

### B direction, boundary offset -3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | -146.425 -104 0.045, -146.425 -100 0.045, -146.575 -100 0.045, -146.575 -104 0.045 | first dash fully inside the sweep |
| s = 53.0 - 57.0 | -146.425 -74 0.045, -146.425 -70 0.045, -146.575 -70 0.045, -146.575 -74 0.045 | last dash inside the sweep |

x = -146.5 is the mirror line on the other side of the double yellow at
x = -150 +/- 0.22.

## 2. G_H_4_A_B - 4 lanes each way, unit (+1, 0), origin (-300, 150)

Policy interval [20.0, 82.0], swept interval [20.0, 107.0], road length
127.0 m. Four lane boundaries exist at offsets +/-3.5, +/-7.0, +/-10.5; the
k = 1 line is sampled here and the oracle checks all three.

### F direction, boundary offset +3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | -277 153.425 0.045, -273 153.425 0.045, -273 153.575 0.045, -277 153.575 0.045 | first dash fully inside the sweep |
| s = 83.0 - 87.0 | -217 153.425 0.045, -213 153.425 0.045, -213 153.575 0.045, -217 153.575 0.045 | last dash inside the sweep |

y = 153.5 is 3.5 m to the left of the centre line at y = 150 when travelling
in +X, and x from -300 advances with s (s = 23 gives x = -277).

### B direction, boundary offset -3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | -277 146.425 0.045, -273 146.425 0.045, -273 146.575 0.045, -277 146.575 0.045 | first dash fully inside the sweep |
| s = 83.0 - 87.0 | -217 146.425 0.045, -213 146.425 0.045, -213 146.575 0.045, -217 146.575 0.045 | last dash inside the sweep |

y = 146.5 is the mirror line, 3.5 m below the centre line.

## 3. G_V_C_3_4 - 4 lanes each way, unit (0, +1), origin (0, 23)

Policy interval [20.0, 59.0], swept interval [20.0, 84.0], road length
104.0 m.

### F direction, boundary offset +3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | -3.425 46 0.045, -3.425 50 0.045, -3.575 50 0.045, -3.575 46 0.045 | first dash fully inside the sweep |
| s = 53.0 - 57.0 | -3.425 76 0.045, -3.425 80 0.045, -3.575 80 0.045, -3.575 76 0.045 | last dash inside the sweep |

### B direction, boundary offset -3.5

| station | world coordinates (x y z) | note |
|---|---|---|
| s = 23.0 - 27.0 | 3.575 46 0.045, 3.575 50 0.045, 3.425 50 0.045, 3.425 46 0.045 | first dash fully inside the sweep |
| s = 53.0 - 57.0 | 3.575 76 0.045, 3.575 80 0.045, 3.425 80 0.045, 3.425 76 0.045 | last dash inside the sweep |

Note the vertex order on the B side is mirrored, which is the generator's
polygon-winding normalisation (Mesh.polygon reverses clockwise input); the
resulting rectangle is identical.

## 4. G_V_B_1_2 - 1 lane each way, origin (-150, -300)

No interior divider: lanes_each_way - 1 = 0, so the generator emits no dash on
this road and the policy contains 0 crossings for it. Confirmed by searching
the policy for the road id: it appears only in the road record, never in a
crossing.

This is the negative sample: the road is present in the mesh and the policy,
and it still produces no permission.

## How to repeat a check

    Select-String -Path examples\webots_demo\worlds\group2_city_demo.wbt -SimpleMatch '-277 153.425 0.045, -273 153.425 0.045, -273 153.575 0.045, -277 153.575 0.045'

Each quoted block above returned exactly one match in this world revision.
The automated equivalent is mesh_policy_oracle.py, whose dash_length_m,
dash_width_m, dash_pitch_m, first_gap_m, last_gap_m and max_interior_gap_m
figures for the sampled crossings are:

| crossing | dashes on line | width | length | pitch | first gap | last gap | interior gap |
|---|---|---|---|---|---|---|---|
| G_V_B_2_3:F0->G_V_B_2_3:F1:left | 10 | 0.15 | 4.0 | 10.0 | 0.0 | 0.0 | 6.0 |
| G_H_4_A_B:F0->G_H_4_A_B:F1:left | 13 | 0.15 | 4.0 | 10.0 | 0.0 | 0.0 | 6.0 |
| G_V_C_3_4:F0->G_V_C_3_4:F1:left | 10 | 0.15 | 4.0 | 10.0 | 0.0 | 0.0 | 6.0 |

A first/last gap of 0.0 m means the dash train extends beyond both ends of the
swept interval; the 6.0 m interior gap is exactly the designed
pitch - dash_length gap between two 4 m dashes on a 10 m pitch.
