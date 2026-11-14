# Webots city lane-change data contract

## Scene and map permission

The active navigation scene is `examples/webots_demo/worlds/group2_city_demo.wbt`.
`group2_demo.wbt` is a separate scene and its `RoadLine` nodes do not describe
the city markings. The city `Road` nodes have `lines []`; the marking evidence
is in the generated mesh layers.

`generate_grid_roads.py` creates 3.5 m lanes, 0.15 m white dashed dividers
between same-direction lanes (4 m stripe / 10 m pitch), solid double-yellow
centre lines, solid white outer edges, raised curb/sidewalk meshes, zebra
crossings and junction patches. City Road geometry and ten road-marking/curb
mesh layers are tested against the checked-in `.wbt`.

The version 2 sidecar
`examples/webots_demo/worlds/group2_city_demo.lane_change_policy.json` stores
candidate, directed `from_lane_id` → `to_lane_id` crossings. It records the
marking layer and generator, the exact source world SHA-256, lane width, side,
and an allowed `road_s_m` interval. It also records the source mesh and rule
for dashed white lane dividers, double yellow lines, road edges/curbs, and
junction/crosswalk markings. It currently contains 152 directed
crossings over same-direction dashed-white dividers. The 20 m junction
exclusion plus a 25 m trajectory reserve keeps candidates away from junctions
and crosswalks. Double-yellow, curb, junction, and unknown boundaries have no
allow record and are denied. This is a rule for this simulation mesh, not a
claim about real-road law.

`group2_city_demo_waypoints.json` and
`group2_city_navigation_waypoints.json` carry `lane_boundaries` plus
`lane_change_map` freshness metadata. Each candidate graph edge also records
source/target lanes, side, and longitudinal location. Loading rejects a
missing/malformed policy, world hash mismatch, policy hash mismatch, lane
width/count/direction mismatch, asymmetric adjacency, invalid range, or
conflicting boundary entry. An absent directed record means prohibited.

Regenerate the world and policy together with `generate_grid_roads.py`, then
regenerate both checked-in waypoint graphs with these commands:

```powershell
python examples/webots_demo/tools/generate_webots_waypoints.py examples/webots_demo/worlds/group2_city_demo.wbt --spacing 3 --turn-spacing 2 --traffic-side left
python examples/webots_demo/tools/generate_webots_waypoints.py examples/webots_demo/worlds/group2_city_demo.wbt --spacing 3 --turn-spacing 2 --traffic-side left --destination-graph-template examples/webots_demo/waypoints/group2_city_navigation_waypoints.json -o examples/webots_demo/waypoints/group2_city_navigation_waypoints.json
```

The first command regenerates the core waypoint graph. The second preserves
the existing exit and parking connectors while regenerating the navigation
graph. Destination merging verifies that the old connectors still match every
road, lane, and core waypoint position/heading; it refuses changed geometry
rather than copying stale connections. The runtime independently checks world
and policy hashes and disables lane changes when they do not match.

## Truth packet validity and trace evidence

The channel-42 payload is schema version 2 and carries
`source=webots_supervisor_world_truth`, a per-controller `session_id`, a
monotone `sequence`, the original simulation `timestamp_s`, the declared actor
registry, the live supported-vehicle inventory, and actor pose/velocity data.
The publisher compares the expected registry against a fresh inventory of
supported vehicles under the root `children` and the explicitly traversed
`Group`, `Pose`, `Transform`, `Solid`, and `Slot` containers. It reads concrete
and inherited PROTO names through R2025a `Node.getProto()` and
`Proto.getParent()`, plus `Node.getBaseTypeName()`. It stops at each vehicle
candidate, de-duplicates by Webots node ID, and rescans every publish cycle so
runtime insertions, removals, and restoration are visible. A recognized car
without a DEF is recorded as `UNDEF_NODE_ID:<node-id>@<node-path>` and makes
coverage incomplete. A likely vehicle outside the supported type list is
counted as an unclassified vehicle and also invalidates coverage. Unknown
non-vehicle decoration is not counted as an actor. The receiver rejects
duplicate, conflicting, out-of-order, non-advancing, stale, future, malformed,
mixed-invalid batches, and controller-session changes. A session change needs
one fresh packet to re-handshake; a rejected batch latches a failure until a
newer valid packet arrives. A missing packet has null source timestamp and
sequence; it is never stamped with the current planning time. Cached packets
keep their original timestamp and expire after 0.15 s.

Set `LANE_CHANGE_TRACE_PATH` in the Webots controller environment to opt into
one strict-JSON JSONL record per planning cycle. The path is opened with
exclusive creation, so choose a new path per run; ordinary city demonstrations
produce no trace file unless this variable is set. `LANE_CHANGE_RUN_ID` and
`LANE_CHANGE_SCENARIO_ID` identify records. The trace explicitly labels the
obstacle source as Webots Supervisor world truth (simulation-only), includes
packet timestamp/sequence/source and rejection reason, actor coverage and
inventory IDs, ego/state time, route lanes/direction/side, front/rear actor
position and projected speed, centre gap, closing speed, finite TTC or an
explicit `clear`/`no_closing` status, final bridge gate reason/state, and
controller output. Non-finite numbers serialize as JSON `null`.

The observation-layer fault injector is a separate explicit mode. It is inert unless both
`LANE_CHANGE_TEST_MODE=1` and `LANE_CHANGE_TEST_FAULT_CONFIG` point at a
schema-version-1 config with `test_only: true` and `enabled: true`. Supported
bounded faults include dropped/stale observations, wrong edge identity,
boundary denial, and removed front coverage. Those remain bridge/observation
tests; they do not prove Receiver TTL, channel transport, or live inventory.
The Issue #22 scenario runtime is a separate Supervisor-side harness. It
pauses the real publisher, changes the Emitter channel, emits bad sequence
packets, or removes/inserts actual scene nodes. It is active only when an
explicit scenario file and `LANE_CHANGE_TEST_MODE=1` are both supplied.
Default city demonstrations do not enable either injector.

`examples/webots_demo/tools/run_issue22_scenario.ps1` accepts a schema-checked
scenario matrix and a unique output directory. Its scenario runner verifies
the world, policy and graph hashes, controllerArgs actor registry, road/lane
permission, Python imports, perception checkpoints, and recursive local
PROTO/mesh/texture closure before starting Webots. `-CheckOnly` records
`CHECKED` or `BLOCKED` with `runtime_result: NOT_RUN`; it never reports a
simulation PASS. Real runs preserve the exact request, controller trace,
publisher packets, Supervisor events, actor motion, Webots stdout/stderr,
command, and independent acceptance summary.

Dynamic test traffic uses a Physics-backed Webots `Solid` with a vehicle-sized
bounding box and an explicit `Issue22DynamicVehicle` model marker. It replaces
a registered parked actor under the same DEF only in test mode. Supervisor
`getVelocity()` and position-difference velocity are logged independently;
the checked-in `*Simple` parked-car PROTOs are not assumed to support
`setVelocity()`.

## Observation fields

`TargetLaneObservation` is built once per planning cycle by
`lane_change_observation.py`. It is produced only for an exact route change
edge that is within the local horizon and near its source. The bridge strips
observations without a typed route request.

| Field | Meaning and source |
|---|---|
| `from_lane_id`, `to_lane_id`, `change_side` | Exact directed route edge; side is relative to travel direction. |
| `boundary_crossing_allowed` | Exact versioned map record and longitudinal interval; a candidate waypoint edge alone does not set it. |
| `lateral_offset_m` | Signed **perpendicular** distance from the current ego reference point to the target-lane centreline, positive when the target centre is to the ego's left. Let `p` be the nearest projected point on the target centreline, `t` the lane tangent there and `n = (-t_y, t_x)` its left normal; with `d = n · (ego - p)`, `lateral_offset_m = -d`. This is a **lane-normal** distance, not the `y` intercept of the target centreline on the ego's transverse axis; that intercept is `d / cos(Δψ_lane)`, so the two differ by `d·(1/cos(Δψ_lane) - 1)` (at most 5.8 cm on the recorded traces at 2.15 m and 13.15°, and 7.7 cm for 3.5 m at the 12° start limit). It is recomputed from the current pose and the map centreline every cycle and is not copied from the source-lane detector or fixed at 3.5 m. |
| `lane_geometry_valid` | Map target exists; source/target are reciprocal neighbours on the same road/direction; station, spacing and local centre-lines are continuous; GPS/heading are finite, fresh and compatible; the ego is in the source lane before starting; the lane detector does not conflict with the mapped source lane; and the local road stays within the straight-road planner limit. |
| `nearest_front_gap_m`, `nearest_rear_gap_m` | Nearest target-lane actor centre-to-centre separation along the lane direction, in metres. `None` is permitted **only** when `*_clear` is exactly `True` and `*_closing_speed_mps` is `None`; a numeric gap requires `*_clear` exactly `False`. Any other combination is a contradictory sample and is rejected with `{side}_clearance_inconsistent`. |
| `front_closing_speed_mps`, `rear_closing_speed_mps` | Non-negative closing speed in m/s, projected onto the target-lane tangent. `None` only with `gap=None`; a numeric gap requires a finite, non-negative speed. Occupied lanes require at least 3 s estimated TTC. |
| `observation_timestamp_s` | Older of the current vehicle-state timestamp and actual Supervisor packet timestamp. It is checked against the current planning timestamp; cached packets retain their original time. |
| `front_coverage_valid`, `rear_coverage_valid` | True only when the latest packet contains every registered non-ego city vehicle and all poses are finite. Missing device, packet, actor, registry mismatch or stale packet makes clearance invalid. |

A denied observation carries `lateral_offset_m = NaN` internally and the trace
serialises it as `null`; it never carries a plausible `0.0`. An early builder
denial (before the truth block) also has `observation_timestamp_s = None`, so
the planner reports `observation_timestamp_invalid` before it reaches the
geometry check. The geometry-before-offset order only changes a sample that
has a fresh timestamp but invalid geometry (for example
`visual_map_conflict`). The builder's own cause is always
`builder_denial_reason` in the trace; do not read the planner reason as a
replacement for it.

## Freshness clocks

Every freshness decision uses the planning clock. The full chain is:

| Value | Produced by | Meaning / comparison |
|---|---|---|
| `driver.getTime()` | Webots, read in `src/group2_autonomy/adapters/webots/adapter.py:577` (also every `read_frame`/`read_range_scan`) | Simulation time of the current control step. |
| `VehicleState.timestamp` | `adapter.py:577,604-610` | Stamped from `driver.getTime()` in the same call that reads GPS, gyro and IMU. `run_autonomy_step` calls this once per cycle (`demo_pipeline.py:93`). |
| Truth packet `timestamp_s` | Supervisor `getTime()` at publish time (`lane_change_truth.py:353`) | Parsed once and never restamped by the receiver; a cached packet keeps its original stamp and is re-validated on every cycle (`lane_change_observation.py:367-387`). |
| `observation_timestamp_s` | `min(state.timestamp, packet timestamp)` after the pose/truth checks pass (`lane_change_observation.py:1387`) | Compared with the planning timestamp by the planner (`lane_change.py:190-196`); `None` on every earlier denial. |
| Camera frame timestamp | Most recent camera sampling boundary (`adapter.py:298-304,396`) | Used only by the visual-consistency gate; it is deliberately not the lane-change clock. |
| Builder `now_s` | `float(state.timestamp)` (`group2_demo.py:1534`) | Pose skew and truth age. |
| Bridge `gate_time_s` | `vehicle_state.timestamp` (`navigation_planner_bridge.py:407`) | Observation age at the gate. |
| BasicPlanner start / HOLD | `vehicle_state.timestamp` / `state.timestamp` (`basic_planner.py:564,811`) | Observation age at latch and during HOLD. |

Two consequences are part of the contract rather than implementation accidents:

1. The builder's `MAX_STATE_SKEW_S = 0.05` pose check (`lane_change_observation.py:1193`) is only meaningful when its caller passes a `now_s` that is independent of `state.timestamp`. The shipped controller passes `state.timestamp` itself, so the check is intentionally a no-op in that wiring; the state cannot silently age because the adapter rebuilds it from `driver.getTime()` every cycle.
2. `VehicleState` carries no sensor acquisition timestamp. The adapter re-reads GPS/IMU every cycle and validates finiteness, but a device that freezes while `driver.getTime()` advances cannot be distinguished from a fresh sample. This is a known residual limitation, recorded as an issue-#20 follow-up candidate; it is not a freshness guarantee for sensor hardware.

The current city vehicles are 58 stationary `*Simple` parked-car PROTOs. The
Supervisor truth adapter reads their `translation`, `rotation`, and velocity
through Webots Supervisor APIs and emits timestamped actor poses over a
channel-42 Emitter/Receiver pair. This is explicitly **Webots-only world
truth**, not camera/LiDAR perception. It has no sensor range or visual
occlusion limit because the Supervisor reads every registered world node. The
checks include actors beyond the Sick LMS291's range and overlapping actors;
the truth snapshot still sees them. If a scene actor is absent from the
registry, full coverage is false and the builder does not infer an empty lane.

The ego pose comes from the existing Webots GPS and inertial unit. The current
front Sick LMS291 and camera do not supply rear target-lane coverage. The lane
detector, deep lane backend and multitask corridor backend describe the source
lane/corridor; they do not provide a target-lane centreline or reliable solid
versus dashed classification. The integration only uses source-lane vision as
a conflict check and never infers marking type from a mask.

`LaneChangePlanner` is documented for local straight changes. The builder
rejects more than 3 degrees of local heading change over the planning region,
vehicle/target heading mismatch, weak localization, missing map geometry, or
conflict between mapped source lane and confident lane detection. New changes
require 15 m front and rear centre gaps and at least 3 s TTC. Loss or expiry of
data before or during an authorized change fails closed through the bridge and
BasicPlanner state machine.

### Clearance combinations and denial reasons

`LaneChangePlanner._clearance_reason` is shared by the target (`front`,
`rear`) and source-return (`source_front`, `source_rear`) checks. The
producer has exactly two consistent shapes: no actor in the lane
(`gap=None, closing=None, clear=True`) or an actor present (`gap=numeric,
closing=numeric, clear=False`). The decision order is:

1. `coverage is not True` → `{side}_coverage_invalid`;
2. `clear` is not a strict `bool` → `{side}_clearance_inconsistent`;
3. `gap is None`: `clear is not True` → `{side}_clearance_unproven`;
   `closing is not None` → `{side}_clearance_inconsistent`;
4. numeric gap with `clear is True` → `{side}_clearance_inconsistent`;
5. otherwise the original finite/non-negative gap, 15 m floor, finite
   non-negative closing speed and 3 s TTC checks.

`{side}_clearance_inconsistent` is the only new reason code. A numeric gap
with `clear=True`, a `None` gap with a closing speed, or a non-boolean
`clear`/coverage value is never interpreted as "clear". The exhaustive
784-row truth table is in
`docs/issue24-evidence/issue24-r1-20261024-a/artifacts/clearance_truth_table.json`
and is pinned by `tests/unit/test_lane_change_clearance_contract.py`.

### Real-scene limits measured for this contract

**Centre-to-centre gap.** The stored gap is centre-to-centre along the lane
(`lane_change_observation.py:725`), not a bumper gap. With the R2025a BmwX5
front/rear extents 3.6775/0.8775 m and the Prius 3.50/0.70 m
(`tools/generate_issue22_city_matrix.py:40-47`), the 15 m floor corresponds
to **10.6225 m** bumper-to-bumper in front and behind. The floor is rechecked
on every execution cycle: on the B-right run the first below-minimum sample
was 14.9701 m at 10.02 s, the planner entered HOLD with brake 1.0 and offset
−0.0168 m, and the gap continued to 14.4891 m at 10.23 s completion (a further
0.481 m of coasting under full braking). This is the barrier working, not a
missing check.

**Straight-road limit.** Two different heading errors are reported and must not
be conflated:

- *lane-tangent heading error*: ego heading minus the target lane tangent at
  the nearest projection. Its worst recorded value on the accepted traces is
  13.15° (`open_lane_B_left`, t=13.60 s, offset 2.1521 m).
- *trajectory-relative heading error*: `ego_heading_error_rad`, the ego
  heading minus the frozen trajectory's expected heading at the current
  station. Its maximum during the three complete executions is 2.16°.

The builder rejects a lane-tangent difference above 12° before execution. At
that limit, placing the lane-normal offset `d` along the start heading leaves a
lateral residual of `d·(1−cos12°) = 7.7 cm` for d=3.5 m, inside both the 0.5 m
target-match and 1.5 m completion tolerances. Measured arrival residuals are
+0.4 mm, +1.9 mm and −1.6 mm at normal speed, and −5.4 cm on the #29 8 m/s
approach.

**B-direction start window.** `directed_permission_ranges` needs the whole
25 m trajectory plus the 7 m source reserve above the lower bound for B travel,
so the B start window is `[low+32, high]`. On the shipped city map the selected
B crossings have `[52.0, 59.0]` (7.00 m wide) while F has `[27.0, 59.0]`
(32.00 m). The change-edge source waypoint must be inside the window; a B
scenario may start the ego upstream and drive into it. A "no available change
edge" result from a source waypoint outside the window is a scenario artefact,
not a safety decision (`artifacts/start_window.json`).

## Safe route handling

`NavigationPlannerBridge` examines every typed lane-change edge in the local
route horizon. It restricts the ordinary `NavigationGoal` to the edge's source
point and reduces speed before the boundary while waiting. An exact, fresh,
safe observation is required before BasicPlanner can latch that edge. While a
change is active, the same lane pair is revalidated each cycle; missing,
expired, mismatched, or unsafe evidence is not replaced with an empty detection
or fixed distance.

Route search first tries a path with no lane-change edges. If no route exists,
it tries map-permitted crossings. A typed raw candidate route is retained only
as an approach path when no statically valid route exists; the bridge still
stops before an unapproved edge. There is no route-start stop just because a
later lane change is present.

The repo tests exercise the city map, straight/curved geometry, both directions
and sides, ego lateral progress, actor gaps and timestamps, incomplete
coverage, route edge order and navigation bridge gating. These are static and
synthetic integration checks; they do not constitute a Webots closed-loop
lane-change demonstration.

## Navigation request identity and stopping envelope

Every new route receives a monotonically increasing `route_epoch`. Each A*
edge has a stable key within that epoch (`epoch:index:from->to:type`). A change
edge is bound to its exact directed lane pair, side, source and target waypoint,
boundary permission record hash, direction, source `road_s_m`, and permission
interval. `next_maneuver` is only a UI hint. Progress stays behind the earliest
uncompleted edge until the planner reports completion for that same identity.
The completion cycle itself returns a braking hold; only the following cycle
may consider a later change edge.

The local guidance horizon is 35 m. When a change source waypoint enters it,
guidance may carry one target point beyond the horizon so the typed edge remains
available for validation. `to_navigation_goal()` and the bridge both cut the
ordinary path at the change source, then the bridge cuts again to a 3.0 m
source-lane waiting margin. The target lane geometry is only supplied to
`BasicPlanner` with the exact observation request. The bridge considers the
handover complete only after `BasicPlanner` reports `EXECUTING` with the exact
`(route_epoch, edge_key)` identity.

The navigation operating speed is capped at 8 m/s even though the demo's
ordinary cruise setting is 25 m/s. The stopping envelope is
`d = 3.0 + 0.20*v + v^2/(2*1.5)` metres: 3.0 m for front sweep (2.2 m), pose
allowance (0.35 m) and residual clearance (0.45 m); 0.20 s for cycle/actuation
delay; and 1.5 m/s² as a testable design deceleration floor. Fitting 8 m/s into
the 35 m horizon with the stated margin and delay requires at least
`8^2 / (2 * (35 - 3 - 0.20*8)) = 1.06 m/s²` in this model; selecting 1.5
reduces the modelled stop distance to 25.94 m. The 1.5 m/s² value is a design
assumption, not a measured Webots brake result. The bridge lowers speed
to this envelope as the edge approaches and commands throttle zero/full brake
if the current speed is already infeasible. Webots closed-loop measurement is
still required before claiming this is a physical stop-distance guarantee.

During an active change, the planner keeps the original world-frame path and
request identity. If evidence disappears, expires, mismatches, becomes unsafe,
or the route is cancelled, the controller receives an emergency-stop path:
zero throttle and full braking, while steering remains directed toward the
same fixed path. The vehicle can stop while straddling the boundary; the system
does not invent a snap-back trajectory. Fresh valid evidence can resume the
same path. Completion tolerance, route cancellation, and a following change
are handled as distinct transitions.

## Webots acceptance run

The installed Webots R2025a is at
`C:\Users\ziyan\AppData\Local\Programs\Webots`. The Issue #22 second-round
preflight and bounded startup attempts are recorded in
`docs/issue22-evidence/webots_environment.md`; the current city run is blocked
by missing local PROTO resources and production Python dependencies. No real
city packet, dynamic motion, or lane-change trace is claimed. Once the local
dependencies are supplied, run from the repository root using a new output
directory:

```powershell
& .\examples\webots_demo\tools\run_issue22_scenario.ps1 `
  -Scenario .\examples\webots_demo\scenarios\issue22_city_matrix.json `
  -Case open_lane_F_left `
  -Output .\docs\issue22-evidence\runs\open-lane-F-left-20261022-01
```

Choose one of the 36 cases in
`examples/webots_demo/scenarios/issue22_city_matrix.json`. The independent
verifier reads recorded channel packets, trace and scene geometry; it does not
use the production observation builder or its denial reason as its only
oracle. Observation-layer fault tests remain distinct from publisher and
scene-topology fault cases.

## Lane-change evidence loss during execution (exit policy)

This section supersedes the single sentence above that says the system "does
not invent a snap-back trajectory" on evidence loss. That sentence described
the pre-2026-10-22 behaviour, where `BasicPlanner` held the frozen path and
zero speed with no timeout, so a vehicle that stopped while straddling the
divider could never move again. The policy below adds a bounded exit while
keeping the frozen path invariant.

### 1. States

| State | Meaning | Transitions |
|---|---|---|
| `IDLE` | No lane change in progress. | `IDLE -> EXECUTING` when a fresh, safe, identity-matching observation is accepted. |
| `EXECUTING` | A frozen world-frame quintic is being followed. Sub-phase `EXECUTING_ACTIVE` (fresh legal evidence this cycle) or `EXECUTING_HOLD` (evidence lost). | `EXECUTING -> IDLE` on completion (completion feedback) or on abort completion (no feedback). `EXECUTING -> RETURNING` on abort. |
| `RETURNING` | A second frozen world-frame quintic returns the vehicle to the source lane centre. No completion feedback is ever produced in this state. | `RETURNING -> IDLE` when the return path is complete or `T_return_max` expires. |

The trace keeps `planner_state` in `IDLE` / `EXECUTING` / `RETURNING` and adds
`lane_change_phase` = `IDLE` / `ACTIVE` / `HOLD` / `WAIT_IN_PLACE` /
`RETURNING` so the two `EXECUTING` sub-phases are distinguishable without
changing the existing field.

### 2. Behaviour while holding

- The frozen world path (`frozen_world_path_m`) is byte-identical for every
  cycle of the manoeuvre; the planner never re-plans, never restarts from the
  current pose, and never changes the manoeuvre start point.
- `target_speed_mps = 0`, `emergency_stop = true`, throttle zero, brake 1.0,
  steering still following the frozen path. This is the existing
  `frozen_world_path_retained` / `emergency_brake_output` contract.
- The remaining path handed to the controller is still a truncation of the
  same world polyline, not a new trajectory.

### 3. Resuming

HOLD returns to ACTIVE only after **three consecutive fresh** observations
(`visual_lane_is_fresh = true`, i.e. one new camera sample each) that are
safe and carry the **same identity**: same `route_epoch`, same `edge_key`,
same `boundary_permission_key`, same `from_waypoint_id` / `to_waypoint_id`.

Three camera periods at the 50 ms camera contract are 150 ms. One cycle is
not enough because a single re-acquisition can still be a transient frame;
two periods (100 ms) are shorter than the 0.15 s truth-packet TTL that
already fails closed, so a third period is the first window that is provably
longer than the packet contract. An observation with a different identity is
never accepted as a resume, even if it is fresh and safe.

### 4. Hold deadline

`T_hold_max = 3.0 s`. The only fault window the acceptance matrix injects is
`execution_loss_recovery` with 0.6 s of dropped observations. Worst-case
recovery latency is 0.6 s of fault + up to 50 ms of camera phase + 150 ms of
the three-sample rule = 0.80 s, so 3.0 s keeps a 2.2 s margin over the
documented fault and cannot abandon a recoverable manoeuvre. In the other
direction it bounds the time a stopped vehicle may occupy the divider: at
the 8 m/s navigation cap a following vehicle covers 24 m in 3 s, which is
already beyond the 15 m minimum target-lane gap that authorized the change,
so waiting longer cannot be justified by the original clearance.

### 5. Exit decision at the deadline

The decision is geometric and uses the frozen manoeuvre start frame, not the
current camera. Let `p` be the ego lateral progress from the manoeuvre start
along the start-heading normal (positive toward the target lane) and `w` the
vehicle half width (0.865 m). The divider sits 1.75 m from the source lane
centre (half of the 3.5 m lane spacing).

1. **Return to the source lane** when the body has not passed the divider:
   `|p| + w < 1.75 + 0.30 m`, i.e. `|p| < 1.185 m` with the 0.30 m
   dimensional margin. Additional requirements: the source-lane truth captured
   in the same observation is safe (front and rear coverage valid, gaps above
   the 8 m return minimum, TTC at least 3 s, packet fresh). A reverse quintic
   is frozen in world coordinates from the decision pose back to the source
   lane centre, length `max(6.0, 2.0*|p| + 4.0)` m, driven at no more than
   `2.0 m/s`, and the edge is marked aborted. **No completion feedback is
   sent.** The route keeps the edge uncompleted, so normal route-epoch rules
   decide whether it may be requested again.
2. **Complete on truth evidence** when the body has already passed the
   divider, the *only* failing condition is the visual consistency gate
   (`evidence_status = visual_map_conflict`, `geometry_internally_valid =
   true`), and the target-lane truth in the same observation is safe under
   the unchanged `LaneChangePlanner` clearance rules. The planner resumes the
   same frozen path at no more than `2.0 m/s` and records
   `lane_change_exit_decision = complete_under_truth_after_visual_timeout`.
   This is deliberately *not* "skip the visual gate": the gate still runs and
   still denies every cycle, the manoeuvre is already committed past the
   divider so reversing would cross the marking a second time, and the target
   lane is truth-verified clear. The alternative (holding forever on the
   marking) is the exact defect this section removes.
3. **Wait in place** otherwise, i.e. when neither side has safe, fresh,
   complete coverage. Braking continues, the frozen path is kept, the denial
   reason and `lane_change_hold_elapsed_s` keep updating, and the planner
   never resumes on its own. This is the only unbounded stop the policy
   allows, and the trace always states why.

`T_return_max = 10 s` bounds the return manoeuvre; if the return path is not
complete by then the vehicle brakes and reports `return_timeout_wait` instead
of driving indefinitely.

### 6. Completion feedback

`completion_feedback` is produced only by a completed `EXECUTING` manoeuvre
whose identity equals the authorized `(route_epoch, edge_key)`. Abort,
return, wait, and truth-only completion of the *return* path never emit it.

### 7. Trace fields

| Field | Values |
|---|---|
| `planner_state` | `IDLE`, `EXECUTING`, `RETURNING` (existing field, one value added). |
| `lane_change_phase` | `IDLE`, `ACTIVE`, `HOLD`, `WAIT_IN_PLACE`, `RETURNING`. |
| `lane_change_hold_elapsed_s` | Seconds since the current HOLD began, or `null`. |
| `lane_change_hold_reason` | The planner safety denial that opened the hold. |
| `lane_change_recovery_count` | Consecutive fresh same-identity observations accumulated while holding (0-3). |
| `lane_change_exit_decision` | `null`, `return_to_source`, `complete_under_truth_after_visual_timeout`, `wait_in_place`, `return_hold`, `return_timeout_wait`. |
| `lane_change_aborted_identity` | `(route_epoch, edge_key)` of the abandoned edge, or `null`. |
| `builder_denial_reason` | Unchanged: the observation builder reason. |
| `final_gate_reason` | Unchanged: the bridge reason; a denied gate during HOLD is what the analyzer counts as a hold cycle. |
