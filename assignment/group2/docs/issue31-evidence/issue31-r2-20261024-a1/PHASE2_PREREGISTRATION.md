# Phase 2 pre-registration — straight 8 m/s approach (item B)

Written **before** the Webots run. After the run this file is not edited; the
results go to `PHASE2_RESULT.md`.

## Scenario

| Item | Value |
|---|---|
| World | `examples/webots_demo/worlds/group2_city_demo.wbt` |
| Road | `G_V_D_4_5` (50 km/h, two lanes per direction, x = 144.75 / 148.25) |
| Lane change | `G_V_D_4_5:F1:00020` -> `G_V_D_4_5:F0:00022` (`change_right`) |
| Ego start | x = 144.75, y = 228.5698 (3.5 m before the edge), at rest |
| Navigation cap | 8.0 m/s (`ego.target_speed_mps`, exported as the test speed) |
| Lane change completes | about y = 253.57 (25 m S-curve) |
| Actor | `physics_solid_stationary`, `GRID_PARKED_001`, x = 148.25, y = 295.6698 |
| Actor body | 4.2 x 1.8 x 1.25 m imported box, collidable rear face 2.1 m behind the origin |
| Bumper gap at completion | 40.0 m |
| Straight lane after completion | 46.4 m to the end of the road, no lane-change edge, curvature cap 25 m/s |
| Simulation / wall budget | 25 s / 420 s |

Why this segment: `pick_straight_road.py` ranks the target-lane runs by
curvature cap and traffic clearance. The run from `G_V_D_4_5:F0:00022` to the end
of the road is 62 m of `follow` edges, no lane-change edge, curvature cap
25.0 m/s (`BasicPlanner._speed_from_path_curvature`), and the nearest traffic
signal or stop sign is about 78 m away.

The scenario schema of the issue22 harness requires a `lane_change` block and a
route through that edge, so the run starts with the lane change; the 8 m/s
approach is measured **after completion**, on the straight target lane. This is
the only deviation from "the ego starts on the straight segment": the harness
cannot express a run with no lane change at all. The approach itself is exactly
the specified straight geometry, and the picker's 60 m / curvature >= 8 rule is
applied to the segment the ego approaches on.

## Offline prediction (approach_model_straight.py, run before the Webots run)

| Quantity | From rest, 40 m gap | Entering at 5 m/s (lane-change exit), 40 m gap |
|---|---:|---:|
| Peak speed | 7.755 m/s | 7.908 m/s |
| Gap when the envelope starts to limit | 17.66 m | 17.41 m |
| Final bumper gap | 4.154 m | 4.157 m |
| Gap when speed first reaches 7 m/s | 26.23 m | 33.03 m |
| Standstill time | 12.62 s | 10.78 s |

The model is the production decision path (BasicPlanner._speed_from_obstacles,
BasicController with speed_gain 0.5, the round-4 calibrated longitudinal law),
driven by a lidar detection at gap + 3.6775 m. It contains no camera lane path,
so it is an upper bound on speed and a lower bound on the stopping gap. The
Webots run also starts from rest, but cannot reach the straight lane below the
lane-change speed, so the real peak should sit between the two columns.

## Criteria

* **A1** — at least one cycle with ego speed >= 7.0 m/s while the true bumper gap
  is >= 15.0 m.
* **A2** — no contact: the oracle's minimum bumper gap over the whole run is
  > 0 m.
* **A3** — after the ego has been standing still (speed < 0.05 m/s) for at least
  1 s, the bumper gap is >= 2.0 m and the ego does not move again afterwards.
* **A4** — every cycle whose true bumper gap is <= 40.0 m has
  `speed_limit_sources.curvature_mps` >= 8.0, i.e. the approach is not
  curvature-limited.

The gap is always the true bumper gap computed from the ego pose of the trace and
the actor pose of the scenario, with the 2.1 m physics-Solid rear offset and the
3.6775 m ego front overhang.

## Run

```
python examples/webots_demo/tools/run_issue22_scenario.py \
  --scenario docs/issue31-evidence/issue31-r2-20261024-a1/straight_approach_matrix.json \
  --case straight_080mps_F0 \
  --output docs/issue31-evidence/issue31-r2-20261024-a1/phase2-straight-8mps-run
```

Check-only preflight already passed (`check_result: CHECKED`, no errors). One
run, no retry to pick a better result. If a criterion fails, the evidence stays
and the failure is reported.

## Second run (after the R2 fix)

Added 2026-10-24, after the first run finished. The section above is unchanged.

**Why a second run.** R1 (`phase2_root_cause.py`, `phase2_root_cause.json`)
showed that the first run never measured the range channel: the recorded 1.0
m/s curvature cap came from a route waypoint behind the ego
(`navigation_guidance` built the local path from the nearest waypoint and only
then inserted the origin, so the source path folded back 180 degrees). The
lane-change map kink is not the dominant cause: 909 of the 911 limited cycles
start with a behind-ego point, 2 with a kink and none with neither.

**Fix under test.** `098c05f` drops the leading behind-ego points from the local
path (never the source waypoint of a pending lane change, and never the whole
path). Regression tests: `examples/webots_demo/tests/test_navigation_local_path_behind_ego.py`.

**Offline prediction** (`approach_model_straight.py --gap 36.32`,
`approach_model_straight_r2.json`; the true bumper gap at completion is 36.32 m,
see the geometry correction in `PHASE2_RESULT.md`):

| Quantity | From rest, 36.32 m gap | Entering at 5 m/s, 36.32 m gap |
|---|---:|---:|
| Peak speed | 7.589 m/s | 7.842 m/s |
| Gap when the envelope starts to limit | 17.43 m | 17.67 m |
| Final bumper gap | 4.147 m | 4.152 m |
| Gap when speed first reaches 7 m/s | 22.55 m | 29.35 m |
| Standstill time | 12.15 s | 10.32 s |

**Criteria.** A1-A4 are unchanged, the matrix is unchanged, and the run goes to
a new directory (`phase2-straight-8mps-run-r2`). The first run's evidence stays
in `phase2-straight-8mps-run/`.
