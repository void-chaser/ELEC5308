# A straight, high-speed approach scenario (8 m/s) for the range channel

Labels: test coverage, follow-up to #31 (B) and #29 round 4.

## Problem

There is no Webots evidence that the range channel stops the car from an 8 m/s
approach. The round-4 approach scenarios could not answer it, because the map's
lane-change edge bends sharply enough that the curvature rule, not the obstacle
rule, decides the speed.

## The geometric fact that blocks the current scenarios

The lane-change edge `G_V_B_2_3:F0:00016 -> F1:00018` moves **3.5 m laterally in
5.94 m** along the road, a **30.5 degree** kink
(`docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md` section 2).
`_speed_from_path_curvature` therefore keeps `curvature_mps` at 1.0 for most of
the approach.

## What that does to the measurements

From the round-4 runs (`ROUND4_ANALYSIS.md` section 5.2 and section 6):

* 8 m/s case: peak approach speed **5.75-5.78 m/s**, and only at a bumper gap of
  about **12 m**; at a 10 m gap 3.62 m/s, at 8 m 2.74 m/s, at 6 m **1.79 m/s**,
  and **1.0-1.1 m/s** just before stopping;
* 5 m/s case: peak **3.98 m/s**, and below an 8 m gap at most **1.84 m/s**;
* `curvature_mps` was driven to 1.0 in **1915 of 3000 cycles** in the 5 m/s run.

So the current evidence for "8 m/s approaches stop" is the offline model (final
gap 4.15 m with the envelope at 2.5 m/s^2) plus the kinematic margin (measured
full braking is about 4.3 m/s^2), not a closed-loop Webots run.

## Proposed new scenario

Add one issue #22 city case whose approach leg is **straight** (no lane-change
edge with a kink): the ego accelerates along a straight road toward a stationary
actor in its own lane, with enough run-up to reach 8 m/s before the
`slow_distance_m` horizon. Pre-register, before the run:

1. the approach speed profile (peak >= 7.5 m/s at a gap >= 15 m);
2. the final bumper gap must be >= 2.0 m and no contact;
3. `curvature_mps` must stay at `cruise` for the whole approach leg, proving the
   curvature rule is not the thing being measured;
4. `obstacles_mps` must be the value that stops the car, i.e. the run's minimum
   `obstacles_mps` occurs on the cycle that first commands 0.

## Why this matters

The envelope and the stop rule are both tuned against an offline model whose
braking assumption (2.5 m/s^2) is deliberately weaker than the vehicle
(~4.3 m/s^2). A closed-loop 8 m/s run is the only way to show the combination
still stops with margin, rather than merely predicting it.

## Evidence

* `docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md` section 2
  (the 30.5 degree kink), section 5.2 (curvature vs measurement), section 6
  (final-head regression runs);
* `docs/issue29-evidence/issue29-round4-20261023-d1/phase3b_replay_envelope.json`
  and `phase4_final_check.json`;
* `examples/webots_demo/tools/generate_issue22_city_matrix.py` for how a case and
  its budgets are declared.
