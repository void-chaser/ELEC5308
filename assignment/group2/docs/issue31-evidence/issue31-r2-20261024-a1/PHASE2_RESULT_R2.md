# Phase 2 second run — straight 8 m/s approach after the local-path fix

Run directory: `phase2-straight-8mps-run-r2/`. Same matrix, same case, same
A1-A4 as the pre-registration; the only change is the R2 fix (`098c05f`) that
drops behind-ego route points from the local path.

| Item | Value |
|---|---|
| Runner exit code | 0 |
| Verifier exit code | 0, status PASS |
| Webots wall clock | 115.71 s of the 420 s budget |
| Simulated time | 25.0 s, 2500 cycles |
| Actor | stationary, 0.0 m drift over 2499 packets |
| Head working tree | `098c05f` |

## Criteria

| Criterion | Result | Measurement |
|---|---|---|
| A1 speed >= 7.0 m/s at gap >= 15 m | **PASS** | 276 qualifying cycles; first at 7.0016 m/s with a 36.185 m gap; peak 7.886 m/s |
| A2 no contact | **PASS** | minimum bumper gap 4.669 m |
| A3 standstill, gap >= 2.0 m, no restart | **PASS** | standstill from 13.72 s, final gap 4.669 m, no restart |
| A4 curvature >= 8 for every gap <= 40 m | **FAIL** | 8 of 1760 approach cycles report 1.0 m/s |

## Why A4 still fails

```
t = 7.41  gap 39.98  lane_change ACTIVE
t = 7.73  gap 38.30  ACTIVE
t = 7.74  gap 38.25  ACTIVE
t = 7.91  gap 37.21  IDLE (0.1 s after completion)
t = 8.33  gap 34.23  IDLE
t = 9.11  gap 28.30  IDLE
t = 9.49  gap 25.34  IDLE
t = 10.62 gap 16.48  IDLE
```

The preregistered A4 window is "every cycle with a bumper gap <= 40 m". The
lane change completes at about a 37 m gap, so the window necessarily contains
cycles that are still inside the manoeuvre (3 ACTIVE) and cycles where the
planner still carries the frozen lane-change path it froze at acceptance (5
within 3 s of completion). Those cycles report the lane-change path's curvature,
not the straight-lane approach's. With the criteria fixed in advance and the
run not repeated, A4 stays FAIL: the criterion and the geometry are inconsistent
for this scenario, and that is reported rather than adjusted after the fact.

## Comparison with the first run

| Quantity | Run 1 (before the fix) | Run 2 (after the fix) |
|---|---:|---:|
| Peak speed | 6.772 m/s | 7.886 m/s |
| Cycles with speed >= 7 and gap >= 15 | 0 | 276 |
| Curvature-limited cycles, t >= 9 s | 911 | **3** |
| Final state at 25 s | still moving, gap 7.15 m | stopped at 13.72 s, gap 4.669 m |
| A1 / A2 / A3 / A4 | FAIL / PASS / FAIL / FAIL | PASS / PASS / PASS / FAIL |

## Offline replay of the first trace with the fixed code

`phase2_root_cause_fixed.json` (same script, first run's trace): recomputed
curvature-limited cycles drop from 935 to **26** of 1601 after t = 9 s. On the
second run's own trace (`phase2_root_cause_r2.json`) the recorded limits after
t = 9 s are down to 3 cycles.

## Effect on the item

The range channel now drives a genuine 8 m/s approach: 7.0 m/s at a 36 m gap,
7.89 m/s peak, standstill with a 4.67 m bumper gap. What A4 wanted to prove -
that the approach is not curvature-limited - holds for the straight-lane
approach itself, but not for the whole "gap <= 40 m" window, which also covers
the lane-change tail. The (B) item therefore stays open in the PR.

## Maintainer decision

Recorded 2026-10-24 in [PR #38 comment](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/pull/38#issuecomment-6381190293).

The maintainer accepted the second run's A4 result: A4 stays **FAIL** as
preregistered, and is treated as a criterion-definition issue rather than a
behaviour failure. The window "every cycle with a gap <= 40 m" necessarily
includes the lane-change tail, because the change completes at about a 37 m gap
(3 cycles while the manoeuvre is ACTIVE, 5 within 3 s of completion). What A4
was meant to prove - that the straight approach is not curvature-limited - is
shown by A1 (276 cycles with speed >= 7 m/s at a gap >= 15 m) and by the 3
curvature-limited cycles after t = 9 s. The criteria were not changed and the
run was not repeated; (B) is judged complete.