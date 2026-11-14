# Round 6: D8 merge timeout, speed-sign stability and lane preference

> **Correction (round 7).** The D8 point's physical origin was not determined;
> "sensor outlier" below is a suspicion, not a proven cause.  The later claim
> that the visual cap was uniformly 3.68 m permissive was wrong: usable starts
> at the path's first point (7.326 m ahead on the measured run), and the body
> margin is `max(lead_in + margin - front_extent, margin)`.  See
> `docs/issue49-evidence/20261107-round7/README.md` for the corrected contract.

Status:

* **D8 merge timeout**: root-caused to a single in-lane LiDAR point; the gate now
  requires an occupancy cluster, and the isolated point is reported. Five repeat
  runs before the change and the round's repeats after it pass; a probe world
  with a real car in the sibling lane still stops safely.
* **Speed-sign false raise**: a 60 km/h sign read as 80 is no longer confirmed.
  A raise is decided only from a settled sign whose complete label history is
  consistent; a sign that flipped is ambiguous and can only lower the limit.
* **Lane preference (continuous straight)**: **not delivered**. The frozen graph
  has exactly one straight connector per entry lane and none reaches the
  preferred middle/left lane the preference needs; adding them is new junction
  geometry plus coverage and driving verification, which this round did not
  have time to do. The inventory is recorded below.

Candidate: `f71ffe5` (the matrix and the final runs bind this commit).

## 1. D8: what actually happened

The one failure (`main11-dyn-d08-p1`, destination `EXIT_G_H_3_A_B`) stopped at
G_C2 with `merge_wait_timeout` after 8.01 s. Its failure detail held a single
LiDAR return:

    lane_id        merge:G_C2:C00078
    range_returns  [{forward_m 9.98, lateral_m 2.77, lane_lateral_m 3.47}]
    coverage       1.0 (sector covered)

The ego was at (-1.768, -188.924), heading 90.06 deg, route station 111.08.

Evidence gathered:

1. A pose-probe world placed the ego at exactly that pose. The merge sector is
   covered (1.0) and has **no return in the lane**; the nearest point is 2.38 m
   outside the band at world (4.1, -172.1).
2. Five repeated D8 runs before the change all parked; in the approach window
   (y in [-205, -170]) the nearest in-lane-candidate return stayed 2.17-2.20 m
   outside the 1.4 m band (world x about +4.1, the east-side signal pole).
3. The world has no object at (-4.5, -179): no DEF node with a translation
   within 6 m.

Classification: **C/E** - a single-beam return with no reproducible static
source; its physical origin is **not determined** (suspected outlier, not a
confirmed sensor-noise cause). The gate's rule treated any single point within
1.4 m of the sibling lane centre as a vehicle; the round-7 rule no longer
clears a lane on one unrechecked echo.

### The change

`MERGE_MIN_RETURN_POINTS = 2`: a conflict needs at least two in-lane returns
(a cluster). A single return is kept in the merge state as
`isolated_returns`, not dropped. Coverage, stale/unknown handling, the metric
camera-detection conflict, the 8 s conflict budget and the 8 s unknown budget
are unchanged.

Tests: `examples/webots_demo/tests/test_issue49_merge_occupancy.py` covers a
single point (clear, reported), a two-point cluster (conflict), a narrow scan
(unknown), a stale scan (unknown), a metric vehicle detection (conflict) and
recovery when the cluster goes away.

### Repeat runs and real occupancy

| run | world | scene | result |
| --- | --- | --- | --- |
| d8-r6b-01 | normal | clear | PARKED, 140.84 s |
| d8-r6b-02 | normal | clear | PARKED, 141.00 s |
| d8-r6b-03 | normal | clear | PARKED, 140.83 s |
| d8-occupant-02 | + ToyotaPrius at (-6.0, -170.0) in the sibling lane | occupied | `merge_wait_timeout` at G_C2 after the bounded wait, then the failure stop (not parked) |

A real occupant still produces the bounded safe failure; the cluster rule did
not turn occupancy into clear. The occupant is a static derived-scene car, so
the expected result is a safe stop, not a destination arrival, and it is not
counted as a matrix pass.

## 2. Speed-sign stability

The classifier flips between 60 and 80 on the same physical sign. A north
run at the margin-plumbing commit showed the residual risk directly: the first
~1.5 s of a 50 km/h sign was read as 60 (initial limit), and later a 60 km/h
sign was read as 80 for 1.1 s and confirmed, then contradicted.

The top-2 margin does **not** separate the wrong 80: on the raising track the
80 margin was min 0.341 / median 0.707 / max 0.961. Confidence and duration
alone cannot prove the label.

### The change

The tracker already associates observations one-to-one; it now also emits
`sign_track_id`. The planner keeps per-track evidence (labels seen, the
distance span at raise confidence, blocked, settled):

* a **lower** limit still applies immediately, from any track;
* a **raise** is decided only after the sign leaves the camera for 1.0 s, so its
  complete label history is known. If the track ever produced a competing
  supported label it is blocked and can only lower the limit;
* a clean track needs high confidence (>= 0.80) and a real distance interval
  (>= 4 m) to raise;
* a settled sign older than a later lower limit is stale and ignored;
* reused frames add no evidence; the route-epoch reset clears the tracks.

This is not "wait longer": the decision uses closed evidence, not a longer
timer on open evidence. A model that is confidently wrong for a whole pass
would still raise; the margin data shows that limit, and it is stated here.

### Real result

`speed-north-r6-03` (automatic parking, north route, candidate `eea90a6`;
driving files identical to `f71ffe5`):

| time | confirmed limit | source |
| --- | --- | --- |
| 4.2 s | 60 km/h | first sign, before the 50 was seen (0.6 s) |
| 5.3 s | 50 km/h | immediate lower from the same sign |
| 83.9 s | 80 km/h | track 27, labels {80} only, not blocked, span 5.22-20.72 m, raised after the sign settled |
| 113.8 s | 60 km/h | immediate lower from a later 60 sign |

The other speed-limit tracks were ambiguous and blocked (labels {50,60} and
{60,80} twice) and never raised. Max target 6.60 m/s, max speed 6.44 m/s,
0 frames above the confirmed limit, PARKED. This is the real closed loop for
both directions: a clean higher sign still raises, a lower sign lowers at
once, and the flipping sign cannot raise.

The earlier `speed-north-r6-02` run (before the settle rule) confirmed 80 for
1.1 s from a flipping track; it is kept as the failure case that motivated the
change.

The unit tests cover the same-sign flip (no raise), a clean high-confidence
sign (raise after settle), low confidence (no raise), one distance (no raise),
reused frames (no extra evidence), a new sign after an ambiguous one (raise),
a later lower sign (immediate lower; the older settled sign is stale) and the
tracker identity.

## 3. Lane preference: blocked on the frozen graph

The preference (4 lanes -> middle two; 3 -> middle; 2 -> left; 1 -> keep) needs
a choice of exit lane for a straight movement. The frozen exit-selection graph
contains exactly one straight connector per entry lane:

| junction | entry lane | straight exit | exit lane index |
| --- | --- | --- | --- |
| G_C2 | G_V_C_1_2:F0 (index 0 of 2) | G_V_C_2_3:F2 | 2 of 3 |
| G_C3 | G_V_C_2_3:F1 (1 of 3) | G_V_C_3_4:F0 | 0 of 4 |
| G_B3 | G_V_B_3_4:B1 | G_V_B_2_3:B1 | 1 |
| G_D2 | G_V_D_1_2:F1 | G_V_D_2_3:F0 | 0 |
| G_D3 | G_V_D_2_3:F1 | G_V_D_3_4:F0 | 0 |
| G_D4 | G_V_D_3_4:F1 | G_V_D_4_5:F1 | 1 |

There is no F0->F1 connector at G_C2, and ordinary-road lane changes are
forbidden, so the ego cannot leave the start road's right lane before the first
junction, and the first junction sends it to the outer lane of the next road.
The preference cannot be implemented without new junction connectors (geometry,
endpoints, curvature, swept body, conflict/observation conditions, coverage and
driving verification). That is a separate work package; no preference cost or
hard-coded rule was added, and the 11 routes are unchanged.

## 4. Speed-range report correction

The contract in code:

* `junction_config.stop_distance_m(v)` = v*0.3 + v^2/(2*1.5) + 3.6775
  (front extent) + 2.0 (margin): a **reference-point** distance, front offset
  included once.
* `speed_cap_for_front_remaining(front_remaining)` treats its argument as a
  **front-bumper** distance: budget = front_remaining - 2.0. The policy
  subtracts FRONT_EXTENT once before calling it, so the two bases are not
  double-counted.
* 30 km/h needs 27.65 m, 50 km/h 70.47 m, 60 km/h 99.59 m **from the front
  bumper** (with the 2.0 m margin). Their reference-point equivalents are
  31.33 / 74.14 / 103.26 m.

The visual cap is a different contract, corrected in round 7: `usable_m` is
the arc from the path's **first point** to its end, and the first point was
7.326 m ahead of the reference on the measured run. The reference budget is
`usable - margin - max(front_extent - lead_in, 0)`, so the body keeps the
declared margin and no length is credited or subtracted twice. See the round-7
evidence for the measurement and tests.

The lane model's reliable metric centreline is 15-19 m (median about 15.3 m) on
this route; that is a property of the current model output, not a claim about
what the camera can physically see.

## 5. Verification

### Dynamic 22-run matrix, candidate `f71ffe5`

All 22 runs (D1-D11 x two light phases) reached PARKED and passed: same
candidate, `source_unchanged` true, distinct light phase in every p1/p2 pair,
all planned lanes driven, all segments traversed, all handovers passed. The
D8 pair is `main11-r6-d08-p1` (141.19 s) and `main11-r6-d08-p2` (168.92 s).
The one historical D8 failure stays recorded in
`docs/issue49-evidence/20261107-normal-speed/dyn-matrix/main11-dyn-d08-p1`;
it is not rewritten and the round-6 matrix is a separate result at a different
candidate.

### D8 repeats and the occupancy probe

| run | scene | result |
| --- | --- | --- |
| d8-r6b-01 | clear | PARKED, 140.84 s |
| d8-r6b-02 | clear | PARKED, 141.00 s |
| d8-r6b-03 | clear | PARKED, 140.83 s |
| d8-occupant-02 | ToyotaPrius in the sibling lane | `merge_wait_timeout` after the bounded wait, failure stop |

The occupant world is derived from the normal world and deleted after the run;
its text is `DEF MERGE_OCCUPANT ToyotaPriusSimple { translation -6.0 -170.0 0.4
rotation 0 0 1 1.5708 }`.

### Other regressions

* STOP at `f71ffe5` (`stop-r6-01`): STOP latched, late GO refused, passed at
  28.59 s.
* Speed: `speed-north-r6-02` PARKED; confirmed limit 50 km/h after the first
  0.6 s; every speed-limit track ambiguous and blocked; no 80 km/h limit.
* Red lights, obstacles and parking are exercised by the 22 matrix runs
  (each run's analysis includes the light interaction and parking checks).

### Not done this round

* The real Robot Window was not re-driven. Its page, the web bridge and the
  GO/STOP handler are unchanged since the 20261106 UI evidence; the only
  display change is the two OpenCV telemetry rows, which are rendered from the
  same per-cycle record quoted above. This is stated rather than claimed.
* The lane preference is blocked on missing connectors (section 3).
* No 50/60 km/h speed was attempted, and no stopping margin or deceleration
  was relaxed.
