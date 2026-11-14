# Phase 2 result — straight 8 m/s approach

Status: **FAIL on A1, A3 and A4; A2 passes.** The run is kept as evidence and was
not repeated. The pre-registration is unchanged; the geometry correction at the
end of this file is an addition, not an edit.

## Run record

| Item | Value |
|---|---|
| Run directory | `docs/issue31-evidence/issue31-r2-20261024-a1/phase2-straight-8mps-run/` |
| Working tree at launch | `6d7c3b7` (the phase 2 pre-registration commit; the phase 3 edits started after the Webots process had already imported the controller) |
| Runner exit code | 0 |
| Verifier exit code | 0, status PASS (lane change accepted and completed) |
| Webots wall clock | 120.70 s of the 420 s budget |
| Simulated time | 25.0 s, 2500 trace cycles |
| Actor truth | stationary, drift 0.0 m over 2499 packets |
| Lane change completed at | 7.83 s |

## Pre-registered prediction vs actual

| Quantity | Predicted (model) | Actual (trace) |
|---|---:|---:|
| Peak speed | 7.76 m/s (from rest) / 7.91 m/s (5 m/s entry) | **6.77 m/s** |
| Gap when the envelope starts to limit | 17.66 m | the obstacle cap was active from about 25 m, but never below the curvature cap |
| Minimum bumper gap | 4.15 m | 7.15 m at the 25 s limit, still moving |
| Standstill | 12.6 s | **never reached** |

## Criteria

| Criterion | Result | Measurement |
|---|---|---|
| A1 speed >= 7.0 m/s at gap >= 15 m | **FAIL** | 0 qualifying cycles; the maximum speed was 6.77 m/s |
| A2 no contact (min gap > 0) | **PASS** | minimum bumper gap 7.15 m |
| A3 stopped, gap >= 2.0 m, no restart | **FAIL** | the ego was still moving at 1.52 m/s when the 25 s limit ended; no 1 s standstill window exists |
| A4 curvature_mps >= 8 for every cycle with gap <= 40 m | **FAIL** | 1760 approach cycles, `curvature_mps` = 1.0 in 980 of them, minimum 1.0 |

## Why it failed

The lane change itself completes, and the route after it is straight: the
recorded `planned_local_path_m` re-evaluated with
`BasicPlanner._speed_from_path_curvature` gives 23.5-25.0 m/s at 12 s and 16 s.
But the trace's `speed_limit_sources.curvature_mps` is
`min(source_curve_speed, resampled_curve_speed)`, and the **source** path still
carries the lane-change edge `G_V_D_4_5:F1:00020 -> G_V_D_4_5:F0:00022`: its map
geometry jumps 3.5 m laterally over 5.9 m longitudinally (about 31 degrees), so
the source-path curvature cap collapses to the planner's minimum speed (1.0 m/s).
That is the same mechanism as round 4, just with a different road. With the cap
at 1.0-2.0 m/s for most of the approach the ego never reaches 7 m/s, and it
cannot cover the last 25 m inside the 25 s budget.

The scenario harness cannot express a run without a lane change: the case schema
requires a `lane_change` block and the preflight requires that edge to be on the
route, so every runnable case routes through a change edge and inherits its
kink. That is the structural blocker for item (B) as specified ("a straight run
of at least 60 m with no lane-change edge"), not a mistake in the geometry: the
target lane used here really is 97.5 m of straight `follow` edges with a 25 m/s
curvature cap.

## What was not done

* No second run. The pre-registration said one run, and a longer simulation would
  still fail A1 and A4: the 1.0 m/s curvature cap is present for the whole
  approach, not just at the start.
* No change to the harness, the schema or the lane-change gate. Removing the
  requirement would be a design change outside this issue.
* The range-channel stop at 8 m/s therefore still rests on the offline model
  (`approach_model_straight_summary.json`: final gap 4.15 m), exactly as round 4
left it.

Evidence kept on disk: the full run directory (19.5 MB ego trace and 22 MB
packet stream, not committed), the pre-registration, the model output, the
oracle summary (`phase2_oracle_summary.json`, the 2500-cycle sample list stays
out of git) and the gap/speed plot (`phase2_gap_speed.png`).
## Geometry correction (found by the phase 2 test)

The scenario builder placed the actor's rear face 40 m past the modelled
completion station **measured from the ego origin**, so the true bumper gap at
completion is 36.32 m, not 40.0 m as the pre-registration states (the
difference is exactly the 3.6775 m front overhang). The run is unaffected - it
used the committed geometry - but the offline model was run with a 40 m gap and
is therefore 3.7 m optimistic. Re-running the model is not needed for the
verdict: the envelope starts limiting at a 17.66 m gap in both cases, and the
ego never got near that speed anyway.

## Correction: root cause (R1)

The conclusion above — that the 1.0 m/s cap came from the lane-change edge's
map kink and from the scenario schema that forces a lane change onto every
route — is **wrong** and is kept here only as the record of the first run.

The real cause is in `navigation_guidance.make_instruction`: it selects the
nearest route waypoint, builds the local path from there, and only then inserts
`(0, 0)` at the front. When the nearest waypoint is already behind the car, the
source path runs `origin -> behind -> ahead`, a 180 degree reversal, and
`_speed_from_path_curvature` caps it at `minimum_speed_mps`.

`phase2_root_cause.py` rebuilds every cycle with the real function (carried
`route_index`, completed / active lane-change edge keys) and recomputes the cap:

| Run | cycles t >= 9 s | agreement with recorded `< 8` | recorded limited | of those, first point behind | kink only | neither |
|---|---:|---:|---:|---:|---:|---:|
| phase-2 straight 8 m/s | 1601 | 1577 (98.5%) | 911 | 909 (99.8%) | 2 | 0 |
| round-4 approach 8 m/s | 2101 | 2079 (99.0%) | 2013 | 2010 (99.9%) | 3 | 0 |

So the kink is not the dominant cause in either run: the behind-ego waypoint is.
After the R2 fix the same replay recomputes a limited cap in **26 of 1601** and
**25 of 2101** cycles (`phase2_root_cause_fixed.json`).
