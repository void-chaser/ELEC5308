## Issue #49: navigation graph and route reasonableness (round 12)

Status: implementation complete, formal 11x2 matrix re-run at one frozen
candidate. Issue #49 remains open and PR #51 is updated, not merged.

| item | value |
| --- | --- |
| branch | feat/issue49-vision-road-foundation |
| previous baseline | 2fab1ac |
| implementation commit | ec57cd6 |
| frozen candidate | f30067e |
| formal matrix candidate | f30067ee088e1d8ee90b9551daee75d6c8afd9c8 |
| graph sha256 | 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb |
| criteria | vision_navigation_main11_formal.json |

The graph file is byte-identical to the previous round: no connector was added,
removed or renumbered, so every existing connector identity still points at the
same geometry. The changes are in route cost, connector admission and coverage
measurement.

### 1. Route cost was wrong for this vehicle

The router minimised distance / map speed limit, up to 22.2 m/s, on a vehicle
capped at 5.0 m/s. The estimate was about 60% below the observed completion
time, and it made fast roads look cheap. The new shared model
(vision_route_time_v2) is seconds at the executed speeds:

* lanes: min(road limit, 5.0 m/s);
* connectors: their own curvature cap, sqrt(1.5 m/s^2 * real radius), 3.17-5.00 m/s;
* +1.0 s per connector exit for the visual reacquire.

Measured effect: D10 (EXIT_G_H_4_A_B) 944.6 m -> 921.4 m, same six junctions,
same two left turns. The other ten routes are unchanged. Predicted vs observed
time is now within 12-18% (D1: 210.0 s predicted, 246.7 s observed) instead of
about 60% low.

### 2. Connection audit: no connector was added, on purpose

232 non-present entry/exit candidates were rebuilt with the generator's own
cubic and checked:

* 228 generated connectors: 0 violate the painted lane-arrow entry rule;
* 0 are removed by the route policy and 0 by the vehicle geometry, so the
  detours are not caused by a hidden filter;
* 232/232 candidates are rejected with at least one reason: 183 lane changes
  inside the junction, 172 not the straight exit mapping, 60 not the leftmost
  left exit, 140 conflicting with a permitted path from the same approach;
* 27 of them would shorten a main route; each is reported with its saving.

The review's specific candidate G_V_C_1_2:F0 -> G_V_C_2_3:F2 at G_C2 was
rebuilt and measured: 2-lane (7.0 m) shift, minimum radius 53.1 m, steering
0.056 rad, swept body on tarmac - the geometry alone would pass - but its
minimum clearance to the permitted F1 -> F2 connector is 0.351 m against a
1.73 m vehicle width, i.e. it drives through the path that movement already
owns. It is rejected. The D8 saving it would give is 582 m, which is why it
needed a measured rejection rather than an assertion.

### 3. Connectors are now filtered before the search

The steering / endpoint / swept-body checks moved into one shared module. The
search removes a connector whose geometry fails before it searches, and a
rejected plan retries with that connector banned (bounded at 3), instead of
declaring the destination unsupported on the first candidate.

### 4. Coverage is measured from the trajectory

The old matrix counted a lane because it was in the plan and a connector because
its id had been latched. It now uses the recorded poses: a lane needs >= 10 m
covered in >= 5 frames with the right heading; a connector needs one continuous
pass through its whole station window within 2 m lateral. The logged id is
reported beside the result, never as proof.

Result over the 22 runs: 128/128 planned lane instances driven, 106/106
connector windows passed, 106/106 exit-lane handovers on the declared lane,
0 ambiguous frames. Sanity check: running the same analysis on last round's
frames flags exactly the two D10 runs, because their trajectory follows the old
route - the measurement is sensitive to the change.

### 5. Formal matrix (11 x 2, two light phases)

All 22 runs: PARKED / PARK_COMPLETE in the associated bay, source unchanged,
same candidate, no crash. All 11 light pairs differ; the first route-relevant
red hold is recorded per run, and the D1 pair reproduces last round's signature
(61.48 s / 5.01 s unlatched vs 90.62 s / 3.87 s latched at 113.9 m). Position
error <= 0.048 m, heading error <= 4.97 deg.

### 6. Failure-handling regressions after the shared change

All PASS:

| run | result |
| --- | --- |
| regression-stop-01 | STOPPED at 24.28 s, late GO refused, 0 cycles moved after rest |
| regression-parking-blocked-01 | PARKING_FAILED parking_bay_occupied, no execute |
| regression-obs-missing-01 | PARKING_FAILED parking_occupancy_unavailable |
| regression-obs-lost-01 | PARKING_FAILED parking_observation_lost |

### 7. Detours that remain, and why

* The fixed start lane G_V_C_1_2:F0 is the inner (right) lane; its painted arrow
  is straight + right, so no left turn at G_C2 without a lane change. Westward
  destinations approach from the east; D1, D6 and D8 share that legal loop.
* Every validated bay is approached from the left-hand outer lane because that
  is where the authored forward-in manoeuvre starts. D8 needs
  G_H_3_A_B:B2 and only reaches it through the B3 left turn from
  G_V_B_2_3:F1, which is why it is 1100 m.
* Ordinary-road lane changes stay forbidden, so the car cannot reposition to
  unlock the shorter left turn.

These are constraints, not oversights; the audit lists the saving each would
produce.

### 8. Robot Window operations (gap, stated)

Real Robot Window operator sessions were not re-performed this round. The
window could not be opened reliably through the available automation, so no new
UI evidence is claimed and the previous round's UI sessions are not re-labelled.
The formal runs exercise the same request schema and the same handler the window
uses; the missing part is only the operator interaction itself.

### 9. Evidence

Root: docs/issue49-evidence/20261106-route-audit/

* README.md - full report, generated from the measured artefacts;
* connection_audit.json/md - all 232 candidates with reasons and savings;
* route_audit.json/md - baseline vs now for the 11 routes;
* main11_analysis.json/md - the 22-run matrix and trajectory coverage;
* hashes.json - candidate, graph, world, criteria, model and per-file hashes;
* 22 formal run directories + 4 regression directories + d10-explore-p1.

Rules: docs/issue49-route-graph-design.md.

No merge, no upstream push, no Issue close.
