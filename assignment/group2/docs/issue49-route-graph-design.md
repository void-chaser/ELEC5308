# City navigation graph: lane connections, rules and route cost

This document records how the city waypoint graph, its junction connections and
its route cost are produced, and which parts of that are real road geometry,
which are project rules, and which are explicit simplifications. It is the
design reference for Issue #49's route-graph round.

## 1. The production chain

The graph is produced from the world, never hand-edited:

```
group2_city_demo.wbt                          (road widths, lane counts, junction topology)
  -> group2_city_demo.lane_change_policy.json (lane markings / crossing permission)
  -> group2_city_demo_waypoints.json          (generated lane-level graph)
  -> group2_city_navigation_waypoints.json    (destination + parking connectors merged)
```

Commands (repository root, Windows CRLF checkout):

```
python examples/webots_demo/tools/generate_webots_waypoints.py \
  examples/webots_demo/worlds/group2_city_demo.wbt \
  -o examples/webots_demo/waypoints/group2_city_demo_waypoints.json \
  --spacing 3 --turn-spacing 2 --traffic-side left
python examples/webots_demo/tools/merge_navigation_destinations.py \
  examples/webots_demo/waypoints/group2_city_demo_waypoints.json \
  examples/webots_demo/waypoints/group2_city_navigation_waypoints.json \
  -o examples/webots_demo/waypoints/group2_city_navigation_waypoints.json
```

The navigation graph used by this round is
`examples/webots_demo/waypoints/group2_city_navigation_waypoints.json`,
sha256 `95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb`.
This round did **not** change the graph file: no connector was added, removed or
re-routed, so every connector identity (`G_xx:Cnnnnn`) still points at the same
geometry and the same validation evidence. The changes are in how a route is
costed and in how a connector is admitted to the search.

## 2. Lanes, direction and index

Every road is two-way and centred on its own centreline. `traffic_side` is
`left` (Australia). Lane index `0` is the rightmost lane **in the direction of
travel**, which in left-hand traffic is the lane nearest the centreline; the
last index is the outer (kerb-side) lane of that direction. Lane-count changes
always add or remove the outer lane, because all roads share the same
centreline and the same 3.5 m lane width.

## 3. What the world actually paints

`examples/webots_demo/tools/generate_grid_roads.py:road_markings` paints, for
every lane that has a junction ahead:

* a straight arrow on every lane;
* an extra right branch on lane `0` (the rightmost/inner lane);
* an extra left branch on the last lane (the leftmost/outer lane).

That is the whole lane-permission rule the real scene expresses, and it is the
rule the generator implements for entries:

| lane | painted manoeuvres | generator entry filter |
| --- | --- | --- |
| `0` of 2+ | straight, right | straight, right |
| middle | straight | straight |
| last of 2+ | straight, left | straight, left |
| only lane | straight, left, right | straight, left, right |

The audit tool re-derives this rule from the graph and checks every generated
connector against it: **0 violations** among the 228 connectors. The entry
restriction is therefore not an arbitrary planner filter; it is painted on the
road.

## 4. Junction exit rules

No arrow constrains the *exit* lane, so the exit choice is a project modelling
rule. The generator emits:

* **straight**: one exit, the same relative lateral position
  (`(i + 0.5) * n_exit / n_entry - 0.5`, rounded, clamped);
* **left**: leftmost entry lane into the leftmost exit lane;
* **right**: rightmost entry lane, with a selectable exit lane.

These are project rules, not a claim about Australian Road Rules. In
particular, the generator's "right turn may select any exit lane" is more
permissive than a driver would normally use; it exists so a route can reach a
parking approach lane that is not the outermost one. The left turn keeps the
tightest, lane-continuous exit. Nothing in this repository should be read as a
legal opinion that a specific simulated movement is permitted on a real road.

### Why the straight exit keeps its *relative* position

When a road widens from two to three lanes, the geometric neighbour of the
leftmost approach lane is the *middle* lane of the wider road, but the
generator maps it to the new leftmost lane. That is deliberate: ordinary-road
lane changes are forbidden in this delivery, so a vehicle that entered on the
left lane must stay able to use a left-turn-only lane at the next junction.
Mapping by physical proximity would silently remove that ability. The
consequence is a 3.5 m lateral drift inside the junction, taken by the
generated cubic over the 46 m between the lane ends; the audit records it as
`lane_change_inside_the_junction` for every candidate that does more than that.

840 of the 2293 generated straight connectors would move to a different exit
lane under pure geometric continuity. The audit report lists them; this round
keeps the relative-position rule and does not renumber connector identities for
a cosmetic change.

## 5. The route policy

`vision_road_route` deletes every `change_left`/`change_right` edge before the
search, then admits a junction connector only if `junction_exit_connector`
passes (the table above) and the connector's real geometry passes
`connector_geometry.connector_geometry` (steering from curvature, endpoint
continuity, swept body on tarmac). The policy removes **0** of the 228
generated connectors on this graph; the geometry removes **0** as well. That is
a result worth stating explicitly: the detours in the 11 routes are not caused
by an over-strict planner filter over the generated graph.

The 232 absent candidates are a different question, and the audit answers it in
four separate buckets rather than one verdict:

| bucket | meaning |
| --- | --- |
| `geometry_failure` | steering, endpoint or swept-body check fails |
| `potential_conflict` | the candidate sweeps across a permitted through movement, or crosses it away from the lane mouth |
| `policy_excluded` | the project lane rule (entry arrow, straight mapping, left-leftmost) excludes it; geometry and conflict checks do not |
| `undetermined` | the audit cannot decide (currently: real-world legality, which it never decides) |

A present connector and an absent candidate go through the same relation
function. The minimum centreline distance is an indicator, never a verdict: the
graph's own lane drop at `G_C4:C00128/C00129` touches at the lane mouth and is
classified as a merge. A candidate is never called geometrically wrong when only
the project rule excludes it.

A connector that fails geometry is removed *before* the search (not after it),
and if the built plan still rejects a connector, `DestinationRouter` retries
with that connector banned, up to `MAX_ROUTE_REPAIRS = 3`. A destination is
never declared unsupported on the first candidate.

## 6. Route cost

`tools/route_cost_model.py` (id `vision_route_time_v2`) is the single cost
function for the router, the plan and the reports. It estimates seconds:

```
road edge:        length / min(road limit, ROAD_SPEED_CAP_MPS = 5.0)
connector edge:   length / connector curvature cap
                  cap = clamp(sqrt(1.5 m/s^2 * real radius), 1.5, 5.0)
connector exit:   + REACQUIRE_MAX_DISTANCE / REACQUIRE_SPEED_CAP
                  - REACQUIRE_MAX_DISTANCE / ROAD_SPEED_CAP   (= 1.0 s)
```

Every term is a declared speed or distance from `junction_config`; there is no
tuning weight. The previous estimator divided by the map speed limit (up to
22.2 m/s) on a vehicle capped at 5.0 m/s, which made a fast road look cheaper
than a shorter slow one.

What the estimate covers, and what it does not:

* it covers the route from its start to the bay stop waypoint, including the
  authored parking-lane traversal at 1.6 m/s;
* it does not cover the wait before GO, traffic-light and queueing stops, or the
  bounded parking phase (confirm, execute, completion hold).

The old "about 60% low" figure compared this estimate with the whole mission
clock, which includes those waits. On the frozen 22 runs the current estimate is
5.6-9.8% below the measured *moving* time (frames above 0.5 m/s), median -7.7%
for the phase-A runs and -6.8% for phase B; the residual is junction slowdowns
and the end-of-route stop. See
`docs/issue49-evidence/20261106-final-local-review/time_analysis.md`.

## 7. What is verified, and where

| question | tool | stored result |
| --- | --- | --- |
| is every painted entry manoeuvre present, and how is every absent exit classified (project rule / geometry / potential conflict / undetermined)? | `tools/audit_junction_connections.py` | `connection_audit.json/md` |
| which route does each destination take, and what would a rejected shortcut save? | same tool | `route_audit.json/md` |
| did the car really drive the planned lanes and connectors? | `tools/route_trajectory_coverage.py` via `analyze_main11_matrix.py` | `main11_analysis.json/md` |
| is the matrix at one candidate, with two different light phases? | `analyze_main11_matrix.py` | same |
| do the rules still behave after a change? | `pytest examples/webots_demo/tests` | CI |

## 8. Limits

* Only the fixed start S and the 11 main destinations are in scope.
* No ordinary-road lane change, overtaking, arbitrary start or reverse parking.
* The graph's right-turn exit choice and the straight exit mapping are project
  rules; they are documented, not derived from a road authority.
* Whether an absent candidate would be legal on a real road is undetermined by
  this audit. A candidate excluded only by the project lane rule is reported as
  `policy_excluded`, not as geometrically wrong.
* The 3.5 m lane-count-change drift is a known modelling simplification.
* `city_default` stays a compatibility profile.
