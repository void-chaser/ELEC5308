# Issue #49: bounded parking into a validated bay

Status: implemented on `feat/issue49-vision-road-foundation`; round 2 final
code candidate **a721338**, evidence in
`docs/issue49-evidence/20261105-parking/ROUND2.md`. Issue #49 stays open for
review.

## 1. Scope

This delivery adds **one new validated mid-block parking destination** to the
normal vision-navigation entry. Round 2 additionally restores the original city
start and the 12 original `EXIT_G_*` destinations as aliases for their real PARK
bays; see section 10.

| item | value |
| --- | --- |
| destination id | `PARK_G_V_D_3_4_L_03` |
| road | `G_V_D_3_4` (3 northbound lanes, 60 km/h) |
| physical side | left-hand kerb of the northbound direction |
| approach lane | `G_V_D_3_4:F2` (leftmost northbound lane) |
| entry waypoint | `G_V_D_3_4:F2:00013` |
| bay stop | `PARK_G_V_D_3_4_L_03:016` |
| bay centre / heading | (137.75, 79.66667) / 90 deg |
| bay box | 9.333 m along the road x 3.5 m wide (authored slot pitch and lane offset) |
| authored manoeuvre | 16 waypoints, 17.38 m, forward-only, min radius 16.96 m |
| static neighbours | slot 1 Tesla (137.75, 61.0), slot 4 Range Rover (137.75, 89.0) |
| final clearances | 3.11 m to the front car, 1.49 m minimum swept clearance, 0.885 m to the bay side boundary |

It is a **forward-in parallel park**. The authored trajectory starts in the
left-hand lane, sweeps 3.5 m left over 17 m and ends parallel to the kerb at
1.6 m/s. No reverse gear is used or claimed; the adapter is forward-only and the
plan refuses a start after the bay entry.

Other real bays are recognised and shown in the window, but are not validated:

| bay | authored status | UI reason | can GO |
| --- | --- | --- | --- |
| `PARK_G_V_D_3_4_L_03` | available | available | yes |
| `PARK_G_V_D_3_4_L_01`, `L_04` | occupied | occupied | no |
| `PARK_G_V_D_3_4_L_02`, `L_05` | blocked_approach | blocked_approach | no |
| `PARK_G_V_D_3_4_L_00` | available but unvalidated | unsupported_bay | no |

`available` in the authored catalogue is a static authoring fact, **not** a
runtime guarantee. The runtime bay-occupancy probe and the obstacle channel
remain in force.

## 2. Approach route and lane discipline

The parking route is planned from the lane the vehicle actually occupies
(`G_V_C_1_2:F0` at the declared start) to the bay stop waypoint:

1. `G_C2` straight: `G_V_C_1_2:F0 -> G_V_C_2_3:F0`
2. `G_C3` right: `G_V_C_2_3:F0 -> G_H_3_C_D:F0` (the single eastbound lane)
3. `G_D3` left: `G_H_3_C_D:F0 -> G_V_D_3_4:F2` (the left-hand northbound lane)
4. follow `G_V_D_3_4:F2`, then the authored parking-lane waypoints into the bay.

The bay is on the **physical left** of the travel direction: the bay centre is
3.5 m left of the approach-lane centre, and `F2` is the leftmost of the three
northbound lanes. This is checked from the world geometry, not from
`lane_index == 0` or a maximum index.

For parking routes the router additionally requires **lane-continuous junction
exits**: a right turn must leave the right-hand lane and enter the right-hand
lane, a left turn must leave the left-hand lane and enter the left-hand lane,
and a straight connector must preserve the relative lateral position. The base
generator's all-lanes "candidate movements" are therefore not usable to disguise
a lane change as a junction exit. The four accepted road destinations keep their
existing connector policy so their verified history is not rewritten.

A request whose only legal approach is not lane-continuous is refused with
`parking_approach_unreachable`; a request for an occupied or blocked bay is
refused with `parking_occupied` / `parking_blocked_approach`; a real but
unvalidated bay with `unsupported_destination`.

## 3. Three control responsibilities

| region | lateral source | speed | bounds |
| --- | --- | --- | --- |
| ordinary road | real `ego_corridor` lane model | planner road rules, 5 m/s cap | accepted vision validity |
| junction (existing) | locked map connector + declared exit lane | connector curvature cap | approach/traverse/reacquire bounds |
| parking (new) | declared approach lane + authored parking lane | 1.6 m/s in the bay, deceleration from the takeover | approach/confirm/execute/complete bounds |

The parking takeover is a **separate, bounded map takeover** after every
declared junction has been handed back to vision. It is not map-following on the
ordinary road.

## 4. Parking phases

`parking_policy.ParkingPolicy` owns one manoeuvre:

* `PARK_APPROACH` - from the takeover station (18 m before the bay-lane entry)
  to 2.5 m before it. Follows the declared lane and parking geometry, decelerates
  to parking speed, and enforces lateral <= 0.75 m and heading <= 10 deg.
* `PARK_CONFIRM` - inside the 2.5 m window. Requires speed <= 2.0 m/s,
  lateral <= 0.5 m, heading <= 8 deg, a **fresh** occupancy observation
  (<= 0.6 s) proving the bay clear, and a 0.3 s dwell. Occupied -> stop;
  stale -> controlled wait for up to 2 s, then stop.
* `PARK_EXECUTE` - the authored trajectory. Lateral <= 0.7 m, heading <= 30 deg,
  60 s time bound, progress-stall bound, overshoot bound. The path ends at the
  bay reference point with a 0.05 m terminal margin: the road "front bumper 2 m
  before the goal" rule is **not** applied.
* `PARK_COMPLETE` - the reference point at the bay stop, standstill for 0.8 s.
  The runtime then checks the whole body inside the bay, heading <= 5 deg,
  reference position <= 0.40 m from the bay centre, and >= 0.30 m clearance to
  the authored parked cars before latching `PARKED`.
* `PARK_FAILED` - a latched bounded stop on the last executed geometry.

STOP is intercepted before the parking policy in every phase, is latched, and a
later GO is refused. A parking failure or completion is latched the same way.

## 5. Road arrival versus parking completion

The previous `ARRIVED` test accepted any pose whose route station was near the
goal and whose speed was low; a vehicle one lane to the side could be reported as
arrived. The road check now requires all of:

* every declared junction handed back (phase `ROAD_LANE_KEEP`, no latched
  connector);
* route station within 0.90 m of the declared front contract
  (`goal_station - front_extent - stop_margin`);
* route lateral <= 1.00 m and real position within 1.00 m of the declared goal
  lane centreline;
* heading within 12 deg of that lane's travel direction;
* speed <= 0.05 m/s for the 1.0 s hold.

A parking goal never uses `ARRIVED`. It uses the separate whole-body completion
above and reports `PARKED`; approaching the bay entry is reported as
`PARKING_APPROACH` / `PARKING_CONFIRM`, never as completion.

## 6. Obstacles and occupancy

* The static bay catalogue is not trusted at runtime.
* At confirmation, LiDAR points and camera detection centres are projected into
  the bay's inner rectangle (bay shrunk by 0.4 m). Any point inside means
  occupied; no entry.
* During parking, the planner's obstacle admission hook may admit only the
  **authored static cars beside the bay**, and only when the swept body of this
  cycle's executed path keeps >= 0.25 m clearance from that car's authored box.
  Unmatched objects, newly appearing obstacles and detections without usable
  geometry stay obstacles; the normal obstacle stop still applies.
* The sweep is checked over the actual executed path (0.2 m sampling), not only
  at the reference point.

## 7. UI contract

`destination_routes.ui_catalog()`, `WebotsMapBridge._make_map()` and the Robot
Window HTML share one entry shape:

```
{id, label, kind: "road"|"parking", x, y,
 available: bool, status, reason}
```

The bridge preserves labels, availability and reasons. A legacy
navigation-guidance catalogue without `available` is still accepted by deriving
it from `status`; an explicit boolean is never overridden. The window lists
supported destinations in selectable groups and unavailable ones in a disabled
group with their reason. GO sends `navigate` only for an available entry.

## 8. Supported / unverified

Supported: the new validated bay from either declared start when the matrix says
drive-verified, through lane-continuous junctions, at parking speed, with the
runtime observation gate and obstacle channel active. Round 2 adds the 12
original EXIT aliases; 3 are driven (B12, D45, H4DE), the rest are plan-only or
unreachable and are shown as such.

Unverified / not claimed: reverse parking, perpendicular or angled bays, parking
from an arbitrary pose, multi-bay search, dynamic space negotiation, a guarantee
that the static catalogue is true at runtime, or a legal route for a combination
the no-lane-change search cannot reach.

## 9. Acceptance result (2026-11-05)

Formal candidate **0105c71** (controller unchanged from 6848efb). Frozen
criteria: `scenarios/vision_navigation_parking_tolerances.json` (parking) and
`scenarios/vision_navigation_c2_right_tolerances.json` (road regression).

| run | result | key measurement |
| --- | --- | --- |
| parking-01 (headless) | PASS | PARKED; final (137.749, 79.695), heading 92.84 deg; body inside; run-min body clearance 1.389 m; all four parking phases |
| road-c2-right-01 | PASS | ARRIVED 239.625 / 245.249 m, 2.0 s hold |
| road-two-junctions-01 (C3_RIGHT) | PASS | ARRIVED 389.625 m |
| road-detour-01 (LEFT_EXIT_DETOUR) | PASS | legal_detour, five connectors, G_C2 passes 1 and 2, ARRIVED 839.325 m |
| parking-reject-01 | PASS | occupied bay ERROR, 0 movement |
| parking-blocked-01 (derived world) | PASS | PARKING_FAILED parking_bay_occupied at confirm, no execute, body outside bay |
| parking-stop-02 (headless) | PASS | STOP in PARK_EXECUTE, rest 0.21 s, late GO refused |
| ui-c2-right-01 (Robot Window) | PASS | C2_RIGHT selected and GO accepted (ui-1), ARRIVED; late GO refused |
| ui-parking-01 (Robot Window) | PASS | bay selected and GO accepted (ui-1); PARKED, position error 0.033 m, heading error 2.81 deg; late GO refused |
| ui-parking-stop-01 (Robot Window) | PASS | STOP accepted in PARK_EXECUTE (ui-2); final STOPPED, not PARKED; late GO refused |

Raw traces, screenshots, per-run records and the UI manifest are under
`docs/issue49-evidence/20261105-parking/`. The derived occupied-bay scene is
`examples/webots_demo/worlds/group2_vision_navigation_parking_blocked.wbt`
(one added static car in the bay; nothing moved, widened or removed).

Known limits: the 12 EXIT bays are geometry-validated, but only 3 are drive
verified (plus the new mid-block bay); reverse/angled/multi-bay parking is not
implemented; the static catalogue is not trusted at runtime.

## 10. Round 2: the observation contract and the original start/EXITs

### 10.1 Parking observation

The first implementation refreshed a snapshot on every perception result and
considered a bay clear when no point fell inside it. An empty scan plus no
detections therefore produced a fresh, clear snapshot; after the 0.3 s confirm
dwell the car entered the bay with no valid observation. The fix is the explicit
contract in `controllers/group2_demo/parking_observation.py`:

- the **scan** timestamp, not the wrapper result timestamp, defines age
  (maximum 0.60 s); a future/non-finite timestamp is invalid; a scan newer than
  its result is invalid;
- the scan's signed angle increment, range field, beam count and value domain
  are validated; the real Webots scan uses a negative increment;
- the inner bay is sampled on a 5 x 3 grid; each sample must be in range, inside
  the angular field and not occluded by a nearer return;
- a return or camera detection inside the inner bay means occupied;
- a valid empty scan can prove clear; a camera-only no-detection cannot;
- status is one of clear / occupied / no_observation / invalid / stale /
  uncovered, with the coverage fraction and reason in the trace.

At confirmation only a fresh clear status releases the manoeuvre. Unknown
states wait at a controlled stop for at most 2 s and then fail with a specific
reason. During execute, losing the observation before the ego is committed into
the bay stops it after 1 s; after entry the live planner obstacle channel and the
authored remaining trajectory take over. At the terminal stop point the
completion hold outranks a planner obstacle hold; a mid-path obstacle hold
latches `parking_path_obstructed`. Fault injection is test-only and stripped by
the normal launcher.

### 10.2 Start profiles

Two declared profiles replace the implicit single start:

| profile | pose / lane | world |
| --- | --- | --- |
| vision_default | (-1.75, -300, pi/2) / G_V_C_1_2:F0 | group2_vision_navigation.wbt |
| city_default | (-301.68114796640856, -148.19999999925815, 0) / G_H_2_A_B:F0 | group2_vision_navigation_city_start.wbt |

The city world is derived by changing only the ego translation/rotation in the
accepted vision world; the controller argument stays `vision_navigation`. GO
checks the actual pose (2.5 m / 15 deg) and lane; no teleport is used.

### 10.3 Original EXITs and coverage

The 12 `EXIT_G_*` records are preserved as aliases for their real PARK bays.
Each uses the same approach, confirm, execute and whole-body completion checks;
the alias cannot bypass bay validity. All 12 bays pass the geometry validator
(forward-only, 16 points, min radius 13.846 m, steering 0.213 rad, body inside).
The perimeter bays have no authored neighbours, so their clearance values are
null; the new mid-block bay is the between-cars case.

The profile x destination matrix is generated by
`tools/build_destination_coverage.py` and bound to graph sha256
`95b39c21...` and rule version
`vision_road_no_lane_change_v1+lane_continuous_parking_v1`. It distinguishes:

- drive-verified combinations (formal run evidence);
- plan-executable but not driven (selectable only with the test override, never
  in the normal UI);
- unreachable under the no-lane-change rule (`not_executable`);
- unreachable parking approach (`parking_approach_unreachable`);
- invalid data (occupied / blocked approach / unvalidated geometry).

Final counts: vision_default 7 drive-verified, 6 plan-only, 4 unreachable
approach; city_default 1 drive-verified, 1 plan-only, 12 unreachable approach and
3 unreachable through lane changes. This is a reported limitation, not a hidden
relaxation: no fixed connector chain or adjacent-lane substitution is used.

### 10.4 Round 2 acceptance

Final code candidate **a721338**. Primary headless positive
`parking-clear-04`: PASS, PARKED at (137.749, 79.696), heading 92.858 deg,
all four parking phases, run-min body clearance 1.389 m. Missing observation
`parking-obs-missing-02`: PASS, PARKING_FAILED
`parking_occupancy_unavailable`, no execute. Lost observation
`parking-obs-lost-01`: PASS, PARKING_FAILED `parking_observation_lost` in
execute, no PARKED. Occupied bay `parking-blocked-03`: PASS,
`parking_bay_occupied`, no execute. Original city EXIT
`city-exit-01`: PASS, PARKED in PARK_G_V_B_1_2_R_04. Vision EXITs
`vision-exit-d45-01` and `vision-exit-h4de-01`: PASS, PARKED in their bays.
Real Robot Window sessions `ui-vision-d45` and `ui-city-b12` ended PARKED /
PARK_COMPLETE. Full records: `docs/issue49-evidence/20261105-parking/ROUND2.md`.

## 11. Round 3: fixed start S, 11 destinations, full-map matrix

### 11.1 One junction rule

The parking-only `lane_continuous_connector` was replaced by
`junction_exit_connector`, shared by road and parking routes. Ordinary-road
`change_left`/`change_right` edges are still removed before the search. At a
junction:

* a right turn must enter from the rightmost lane and may select a verified
  target exit lane (the generator's authored rule);
* a left turn must enter and leave on the leftmost lanes;
* a straight movement uses the generator's relative-lane exit.

Entry/exit identity, direction, endpoints, steering and swept body are still
checked when the plan is built. The search, not a fixed chain, chooses the
route. This made the four previously strict-filter-rejected EXITs reachable:
B45, D12, H2AB and H3DE.

### 11.2 Main surface

The main menu is fixed S `vision_default` (-1.75, -300, pi/2 on
`G_V_C_1_2:F0`) plus D1-D11 (the 11 EXIT ids other than C12). C12 is retained
for regression but excluded from the main menu. The four road goals and the
mid-block bay remain a separate regression group. All 11 main combinations are
drive verified in the matrix.

### 11.3 Formal matrix and coverage

Frozen formal candidate **ea1cb93**; criteria
`scenarios/vision_navigation_main11_formal.json`. 22 independent runs from S
(11 destinations x phase A GO 4 s / phase B GO 34 s), normal vision chain, real
lights, no test override. All 22 ended PARKED / PARK_COMPLETE; position error
<= 0.051 m and heading error <= 4.96 deg. Actual light-state pairs were extracted
from the frames: phase B starts with a map-verified red latched about 113.8 m
ahead; the first red stops are separated by about 29 s. D7 reaches its signals
on green in both phases, so its pair differs at departure only and is reported
as such.

Coverage: 9/9 internal junctions, 24/24 road names, 29/48 directed road
directions, 33/124 lanes, 32 unique segments; 42 straight, 44 right and 20 left
turn executions; 6 left-side and 5 right-side parking approaches. The remaining
directed roads/lanes are the opposite directions not needed by these 11
destinations and are stated as gaps, not claimed as coverage.

### 11.4 Red-light deadlock counterexample

Runs `main11-explore-d06` and `main11-explore-v2-d08` stopped just past a
latched red (remaining -1.58 m / -0.72 m) and then hit the 20 s traverse timeout
because the old -2.0 m geometric-release threshold could not be reached while
the red cap was zero. The release condition is now `remaining < -0.05 m`, with
`geometric_passage_past_stop_line` recorded; approaching a red from behind is
unchanged. This is why the formal matrix uses `1c6ea9b` or later.

### 11.5 Route note for D8

The D8 loop is the shortest route available in the verified connector set. The
shorter C2-straight-to-F2 -> C3-left route has no C2 connector from F0 to F2;
the graph only has F0->F0 and F1->F2. Reaching F2 from F0 at C2 would be a
two-lane change inside the junction and is not authorized. A C2 left from F0 is
also illegal (left turns require leftmost entry). Adding that connector would
need a new explicit geometry/swept-body/marking review and is not done merely to
shorten the route.
