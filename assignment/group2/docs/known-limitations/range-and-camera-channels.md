# Known limitations: the range and camera channels

Status: **items (A), (B) and 5 are resolved** by the issue 31 round-2 pull
request ([#38](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/38)).
(B) is resolved with A4 recorded as FAIL: the maintainer accepted it as a
criterion-definition issue
([decision](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/38#issuecomment-6381190293)). The measurement limits in sections 1 and 2 remain
recorded, not fixed. This page collects the measurement limits that issues #29
and #31 measured, with the number and the evidence file that produced it.
Nothing here is a regression introduced by issue #31.

The evidence paths are relative to the repository root. The analysis files are
written in Chinese; the section numbers below are the ones in those files.

## 1. Camera channel (issue #31 item 3)

| limitation | measured value | evidence |
|---|---|---|
| Lateral compression of the bounding box | a 4.5 m car seen along its side has its lateral interval compressed by **~1.13 m**, because every column is projected at the nearest range instead of per-column depth | `docs/issue29-evidence/issue29-rootcause-20261022-a1/ROOT_CAUSE.md` section 0 (line 32) and section 3 (line 136) |
| Range biased far | `distance_m` is **+1.73 to +2.98 m** farther than the true rear-face-to-rear-axle distance over 120 cycles (t = 2.05-3.30 s), **median +1.94 m** | `docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md` section 1.2 (table, lines 53-65) |
| Near-field saturation | bottom-edge clipping saturates `distance_m` at **7.373 m**; the lowest ground point the model can project is at **5.59 m** (`h / tan(vfov/2)` = 1.7178 / 0.30730) | `ROOT_CAUSE.md` section 5 (lines 168, 202-204); `docs/issue29-evidence/issue29-round2-20261022-b1/ROUND2_ANALYSIS.md` section 1 (lines 91-93) |
| Target lost at close range | YOLO reports `detection_count = 0` from t = 3.35 s; the last detection is at t = 3.64 s at a **0.993 m bumper gap**, and nothing is detected afterwards | `ROUND3_ANALYSIS.md` section 1.2 (lines 67-78) |

Consequence: with `stop_distance_m = 5.0` defined on the bumper clearance, a lead
car closer than 7.373 m was unreachable for the camera channel alone - the
reported range saturates above the stop threshold. That is why #29 round 3 added
the range channel as a second, independent near-field source rather than trying to
fix the camera's geometry model.

What issue #31 does not change: the camera's projection model, its truncation
handling and its range bias. The camera channel is only rewired for a degenerate
path (see section 4).

## 2. Range channel (issue #31 item 4)

* The lidar is **single-layer, horizontal, 0.7888 m above the road**, and it is the
  only near-field source.
  Evidence: `ROUND3_ANALYSIS.md` section 5.4 item 1;
  `docs/issue29-evidence/issue29-round3-20261023-c1/FOLLOWUP_ISSUE.md` section 4.
* At that height a `TeslaModel3Simple` is seen only as its cabin box (x from -0.77
  to 2.13 m, half width 0.75 m): 0.11 m shorter and 0.15 m narrower than the
  collision box. For `Lincoln MKZ` / `Range Rover` the lower-body box top clears
  the plane by only **9 mm / 6 mm**, so suspension pitch alone can shrink the
  visible section.
  Evidence: `ROUND3_ANALYSIS.md` section 5.4 item 1; `FOLLOWUP_ISSUE.md` section 4.
* Anything **lower than ~0.79 m** (kerbs, low bollards, fallen objects) is
  invisible to the range channel and can only come from the camera.
  Evidence: `FOLLOWUP_ISSUE.md` section 4.
* Hard braking pitches the body and the horizontal scan hits the ground: the S2 run
  has **8 consecutive in-corridor, unattributable short-range cycles** just before
  contact (t = 3.80-3.90 s).
  Evidence: `ROUND3_ANALYSIS.md` section 5.4 item 2; `FOLLOWUP_ISSUE.md` section 4.
* The extrinsics were checked against a truth oracle (median nearest-point error
  **0.043 m**), but there is **no pitch compensation**: the scan is treated as
  horizontal even while the body pitches.
  Evidence: `FOLLOWUP_ISSUE.md` section 4; `ROUND3_ANALYSIS.md` section 2.4.

Since issue #31 the demo trace records `imu_pitch_rad` per cycle (shadow only,
see `PHASE3_IMU_PITCH.md` in the #31 evidence directory), so a future fix can
correlate the recorded attitude with the ground returns instead of guessing.

## 3. Stop line and stop sign semantics (issue #31 item 5) — resolved

`stop_distance_m` is defined on the **bumper clearance**: every obstacle
comparison subtracts `front_overhang_m` first (`ROUND3_ANALYSIS.md` section 3.2).
Traffic distances used to be compared as a **distance to the line**, and the
reference point was not even the same: the apparent-size estimator measured from
the camera optical centre (1.72 m ahead of the vehicle origin) while the planner
compared it with a bumper clearance. The stop line was already measured from the
vehicle origin; only its docstring said otherwise.

Round 2 resolves it in one direction:

* the estimator takes `forward_offset_m` and adds it once, and the pipeline feeds
  it `camera_info["camera_forward_offset_m"]`, so signs and lamps reach the
  planner as distances from the vehicle origin;
* `_speed_from_traffic_conditions` converts every traffic distance to a bumper
  gap once, at the top of the condition loop, before red / yellow / STOP /
  crossing / red-light-cache rules read it.

With the demo's `front_overhang_m = 3.6775` the stop point moves **1.96 m earlier**
(1.9575 = 3.6775 - 1.72): a red light now stops with a **+1.00 m** bumper gap
instead of **-0.96 m** (0.96 m past the line), and a STOP sign with **+5.00 m**
instead of **+3.04 m**. No existing Webots scenario asserted a stop position, so
no scenario changed. Details and code lines:
`docs/issue31-evidence/issue31-r2-20261024-a1/PHASE3_REFERENCE_POINTS.md`.

## 4. Fixed by issue #31 (kept here for contrast)

A planned path with fewer than two usable points used to make **every** range
cluster and **every** camera detection count as an obstacle, because a corridor
that cannot be built was read as "cannot rule it out". The round-3 N2 run shows
the cost: 77 cycles whose only cluster was a car parked in the *adjacent* lane
reported `obstacles_mps = 0.0`.

Issue #31 replaces it with a straight corridor along the ego +x axis, labelled
`corridor_source = "ego_heading_fallback"`, plus an optional
`degraded_path_speed_cap_mps`. The measured effect is in `PHASE1_CORRIDOR_FALLBACK.md`
and `phase1_n2_replay.json` in the #31 evidence directory.

## 5. The obstacle envelope past the path end (issue #31 item A) — resolved

The camera channel used to treat every detection beyond the end of the planned
path as a fail-closed overlap, so the kinematic envelope acted on objects that
were not on the road ahead. In the round-4 `normal_F_left` trace this limited 45
cycles below the 25 m/s cruise speed with detections about 39 m ahead and
4.9-7.9 m to the left, i.e. in the adjacent lane.

Round 2 projects such a detection onto the same tangent extension the range
channel uses (`slow_distance_m + front_overhang_m` along the last segment).
Inside the extended corridor the detection is an overlap with reason
`path_projection_extended`; outside it, it is not an overlap; past the end of
the extension it still fails closed. The 45 recorded cycles are all
6.56-11.73 m past the extension end, so **none of them changes** - the replay
is in `PHASE1_EXTENDED_PATH.md` and `phase1_extended_path_replay.json`.

## 6. A straight 8 m/s approach (issue #31 item B) - resolved (maintainer accepted A4 as a criterion-definition issue)

A new case (`straight_080mps_F0`) drives the straight `G_V_D_4_5:F0` lane, which
has 97.5 m of `follow` edges, curvature cap 25 m/s and no traffic signal within
78 m, against a `physics_solid_stationary` box 40 m past the lane change. The
offline model predicts a 4.15 m final bumper gap from 8 m/s.

The first run failed A1, A3 and A4, and the explanation recorded here - a
lane-change map kink plus a schema that forces a lane change onto every route -
was **wrong**. R1 (`PHASE2_RESULT.md`, section "Correction: root cause") showed
that 909 of the 911 limited cycles started the local path at a route waypoint
behind the ego: `navigation_guidance` built the path from the nearest waypoint
and only then inserted the origin, so the source path folded back 180 degrees
and the curvature rule capped it at the minimum speed. The same held for the
round-4 approach run (2010 of 2013 cycles).

Round 2 fixes it (`098c05f`: drop the leading behind-ego points, never the
source waypoint of a pending lane change, never the whole path) and re-runs the
scenario (`PHASE2_RESULT_R2.md`):

* A1 **PASS** - 276 cycles with speed >= 7 m/s and gap >= 15 m, first at 7.00 m/s
  and a 36.19 m gap, peak 7.886 m/s;
* A2 **PASS** - minimum bumper gap 4.669 m;
* A3 **PASS** - standstill from 13.72 s, final gap 4.669 m, no restart;
* A4 **FAIL** - 8 of 1760 approach cycles still report `curvature_mps = 1.0`.
The eight are the lane-change tail (3 while the manoeuvre is still ACTIVE, 5
within 3 s of completion, where the planner still carries the frozen
lane-change path). The preregistered A4 window is "gap <= 40 m" and the change
completes at about a 37 m gap, so the window and the geometry cannot both hold;
the criterion was not changed after the run.

Net effect: the phantom curvature limits after t = 9 s fell from 911 to 3, and
the range channel now drives a real 8 m/s approach and stops with a 4.67 m
bumper gap. Evidence: `PHASE2_RESULT.md`, `PHASE2_RESULT_R2.md`,
`phase2_root_cause.json`, `phase2_root_cause_fixed.json`,
`phase2_oracle_summary.json`, `phase2_gap_speed.png`,
`phase2_gap_speed_r2.png`.

Maintainer decision (2026-10-24, [comment](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/38#issuecomment-6381190293)): A4 is recorded as
FAIL and accepted as a criterion-definition issue. The preregistered window
"every cycle with a gap <= 40 m" necessarily contains the lane-change tail
because the change completes at about a 37 m gap (3 cycles while the manoeuvre
is ACTIVE, 5 within 3 s of completion). What A4 was meant to show - that the
straight approach is not curvature-limited - is shown by A1 (276 cycles with
speed >= 7 m/s at a gap >= 15 m) and by the 3 curvature-limited cycles after
t >= 9 s. The criteria were not changed and the run was not repeated; (B) is
judged complete on that basis.

## 7. References

| file | what it holds |
|---|---|
| `docs/issue29-evidence/issue29-rootcause-20261022-a1/ROOT_CAUSE.md` | camera extrinsics, the +1.13 m compression, the 5.59 / 7.373 m limits |
| `docs/issue29-evidence/issue29-round2-20261022-b1/ROUND2_ANALYSIS.md` | stop-rule reachability table, the 7.373 m saturation |
| `docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md` | measured camera bias, the YOLO loss timeline, the lidar limitations (section 5.4) |
| `docs/issue29-evidence/issue29-round3-20261023-c1/FOLLOWUP_ISSUE.md` | the same limitations written up as a follow-up issue |
| `docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md` | the envelope, the 30.5 degree map kink, the approach measurements |
| `docs/issue31-evidence/issue31-r2-20261024-a1/PHASE1_EXTENDED_PATH.md` | item A: the extended-path projection and the 45-cycle replay |
| `docs/issue31-evidence/issue31-r2-20261024-a1/PHASE2_RESULT.md` | item B: the straight approach scenario and why the runtime criteria failed |
| `docs/issue31-evidence/issue31-r2-20261024-a1/PHASE3_REFERENCE_POINTS.md` | item 5: reference points, code lines and the 1.96 m stop shift |
