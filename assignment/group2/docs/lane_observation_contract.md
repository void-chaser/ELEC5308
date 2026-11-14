# Lane perception and lane-change observation responsibilities

## Detected lane: perception output

`LaneResult.lateral_offset_m` describes the detected ego-lane centreline in
vehicle-local metres, positive left and negative right. It is the lateral
coordinate of the nearest forward centreline sample, not an extrapolation to
forward=0. Supported classical, deep lane and corridor backends share this
sample convention. It is not the distance to an adjacent target lane.

Unavailable or non-finite metric centreline samples yield `None`. Classical
perception also yields `None` when its existing acceptance checks reject the
current lane or when it reuses historical geometry after a dropout. Boundaries,
confidence and backend acceptance policies remain separate and unchanged.
A single observed boundary may support an estimated ego-lane centreline using
the backend's existing lane-width policy; this does not establish a target lane.

## Target lane: planner input

`TargetLaneObservation.lateral_offset_m` is the current ego-relative distance
to the selected target-lane centre. The observation producer must recompute it
from the current vehicle pose and matching target-lane geometry each planning
cycle. Do not copy the ego-lane sample offset, retain a manoeuvre-start value,
or infer a target lane by adding a fixed lane width.

The exact definition is a **lane-normal** signed perpendicular distance. Let
`p` be the nearest point on the target centreline, `t` the lane tangent there
and `n = (-t_y, t_x)` its left normal. With `d = n · (ego - p)`, the
observation is `lateral_offset_m = -d`: positive when the target centre lies
to the ego's left. This is not the `y` intercept of the target centreline on
the ego's transverse axis; that intercept is `d / cos(Δψ_lane)`, and the two
differ by at most 5.8 cm on the recorded traces (2.15 m offset, 13.15°) and
7.7 cm at the 12° start limit. `BasicPlanner._lane_change_target_matches_observation`
divides its expected offset by `cos(current - start)`, which targets the
vehicle-frame intercept; the residual lane-normal mismatch is the same
second-order term and stays inside the 0.5 m tolerance. The full formula and
measurements are in `docs/lane_change_data_contract.md`.

`TargetLaneObservation.boundary_crossing_allowed` belongs to a directed
map/scenario policy for the current-to-target lane pair and allowed road
interval. Waypoint headings and candidate connectivity do not establish crossing
permission. Unknown, mismatched or unsupported map/policy data must deny crossing.
A detected boundary or confident ego corridor cannot authorize a crossing.
LaneResult therefore does not expose boundary-crossing permission.

`lane_geometry_valid` remains the responsibility of the target-lane observation
producer and is outside this perception change. Existing ego-lane geometry
cannot establish target-lane validity. Target-lane front/rear clearance is a
separate traffic input; missing rear coverage or stale observations cannot mean
clear. Navigation/planning must consume qualified observations through the
appropriate route-edge gate rather than treating an ordinary waypoint as
permission to change lanes.

The clearance contract is strict: `gap=None` requires `clear is True` **and**
a `None` closing speed; a numeric gap requires `clear is False`; `clear` and
the coverage flags must be booleans. Any contradictory combination is rejected
with `{side}_clearance_inconsistent` instead of being read as clear. The
same rule applies to the source-lane return fields. See
`docs/lane_change_data_contract.md` for the truth table and the 15 m
centre-gap / bumper-gap conversion.

Freshness is judged on the planning clock (`VehicleState.timestamp`, itself
stamped from `driver.getTime()` every cycle), never on the camera clock. The
truth packet keeps its original publish timestamp and is re-validated on every
cycle. The builder's pose-skew guard is only effective when its caller passes
an independent `now_s`; the shipped controller passes the state timestamp
itself, and `VehicleState` carries no separate sensor-acquisition timestamp.
The clock table and this residual limitation are in
`docs/lane_change_data_contract.md`.

## Integration status and validation limits

This change improves and tests ego-lane offset output only. It does not implement
a map policy, a target-lane observation builder, Supervisor traffic snapshots,
or navigation route-edge gating. An unmerged prototype mentioned in the team's
integration plan must be inspected and coordinated separately before integration.

Automated lane tests do not validate a running Webots lane change. Integration
still requires scene cases for an allowed crossing, a prohibited boundary,
blocked front clearance, an approaching rear vehicle, stale/missing observations,
and route recovery, including checks for stopping and control behavior.
