# Rule review: direction, side, B intervals and graph edges (issue #23)

run-id: issue23-r1-20261023-a
artefact: rule_review.py -> rule_review.json
inputs: group2_city_demo.wbt (aa689ec1...f22b),
group2_city_demo.lane_change_policy.json (6e39ee15...7ac3),
group2_city_demo_waypoints.json (c1b9cbfc...0da9),
group2_city_navigation_waypoints.json (7b30c051...18a0)

Evidence levels used below:

- STATIC - read directly off the checked-in JSON world/policy/graph bytes.
- UNIT - the checked-in pytest suite plus the production function itself
  (graph_with_safe_lane_changes) are exercised and cross-checked.
- ORACLE - recomputed here from geometry, without trusting the module under
  test.

Overall: every check below is PASS.

| # | conclusion | level | result |
|---|---|---|---|
| 1 | declared side equals the side implied by the cross product of travel direction and lane displacement | ORACLE | 152/152 |
| 2 | B-direction interval conversion keeps the whole 25 m trajectory inside the sweep with the 7 m source reserve | ORACLE | 76/76 |
| 3 | the 23 m Road.wayPoints truncation matches the real endpoints | STATIC | 24/24, residual 0.0 m |
| 4 | every retained change_* edge maps to exactly one policy crossing | UNIT | 1424/1424 |
| 5 | both graphs carry the same validated lane-change metadata | STATIC | 2/2 |

## 1. Direction and side, decided from geometry (ORACLE)

Method, per crossing:

1. take the from_lane waypoint list from the graph and compute the circular
   mean of its heading_rad (all waypoints of a lane are straight, so the mean
   is its travel direction);
2. pick the from_lane waypoint nearest the middle of the lane and the to_lane
   waypoint with the closest road_s_m, so both samples sit at the same
   station;
3. form the displacement d = (to_xy - from_xy) and the cross product
   cross_z = forward_x * d_y - forward_y * d_x;
4. declare "left" when cross_z > 0 and "right" when cross_z < 0, and compare
   with the record's from_side.

Deliberately NOT used: from_lane_index, to_lane_index, or the
adjacent_left_lane pointer. Lane numbers alone cannot decide this, because the
world-space left side flips between the two directions: on G_V_B_2_3 (road unit
+Y, left normal (-1, 0)) F-left is -X, while on the same road B travel (-Y) has
left normal (+1, 0), so B-left is +X. The same k -> k+1 index step is a
world-space -X step for F and a +X step for B.

Result over all 152 records:

- F: 76 records, B: 76 records; left: 76, right: 76;
- max |along-track displacement| = 0.000001 m (floating point noise), so the
  two lane centre lines are parallel at the sampled station;
- lateral displacement is exactly 3.500 m for every record;
- cross_z is +3.5 for every "left" record and -3.5 for every "right" record;
- 0 failures.

Worked examples from the artefact:

| crossing | heading | cross_z | derived | declared |
|---|---|---|---|---|
| G_V_B_2_3:F0->G_V_B_2_3:F1:left | +1.570796 rad (north) | +3.5 | left | left |
| G_V_C_3_4:B2->G_V_C_3_4:B3:left | -1.570796 rad (south) | +3.5 | left | left |
| G_H_3_A_B:F1->G_H_3_A_B:F2:left | 0.0 rad (east) | +3.5 | left | left |

Cross-check of the physical layout, taken from the graph rather than the
policy, for G_V_B_2_3 (centre line x = -150, left normal (-1, 0)):

| lane | x | travel | offset from centre |
|---|---|---|---|
| F0 | -151.75 | +Y | +1.75 |
| F1 | -155.25 | +Y | +5.25 |
| B0 | -148.25 | -Y | -1.75 |
| B1 | -144.75 | -Y | -5.25 |

The F0/F1 boundary is at x = -153.5, that is offset +3.5, which is exactly the
boundary_offset_from_road_center_m of the F crossings on that line; the B0/B1
boundary is at x = -146.5, offset -3.5, matching the B crossings. So the
declared offset really is the midpoint between the two declared lanes.

## 2. B-direction interval conversion (ORACLE)

directed_permission_ranges stores a source-station window that already reserves
the 25 m trajectory for F travel, then for B travel raises the lower bound to
low + 25 + 7. Recomputing it from the policy bytes gives, for every B record,
start_range = [low + 32, high] and sweep = [low, high + 25].

All 76 B records:

- the whole trajectory [start, start - 25] lies inside sweep;
- the trajectory end stays at or above sweep_low + 7 (the 7 m source reserve):
  worst case margin is exactly 0.000000 m, i.e. on the design boundary, never
  inside it;
- distances to the junctions, measured on the Road.wayPoints station:
  - start to the near junction arm end: minimum 59.0 m;
  - trajectory end to the near junction arm end: minimum 34.0 m;
  - start to the far junction arm end: minimum 45.0 m;
  - trajectory end to the far junction arm end: minimum 70.0 m;
- worst case inside the start window (start = low + 32) the trajectory end is
  at low + 7 = 27.0 m from the near arm end, still above the 20 m exclusion.

0 failures.

## 3. ROAD_JUNCTION_REACH_M = 23.0 truncation (STATIC)

The generator trims each Road by 23 m at every linked junction, so
Road.wayPoints spans 150 - 23 * (number of linked junctions):

| length | roads | junctions |
|---|---|---|
| 104.0 m | 12 | both ends |
| 127.0 m | 12 | one end |
| 150.0 m | 0 | none |

Measured on all 24 roads:

- max |policy length_m - graph length_m| = 0.000000 m (validate_policy allows
  0.15 m, so the tolerance is not load-bearing here);
- max |graph centerline length - (150 - 23 x junctions)| = 0.000000 m.

So the 23 m reach is exact, not an approximation.

## 4. Every change_* graph edge (UNIT)

The demo graph contains 5072 candidate change_left / change_right edges.
graph_with_safe_lane_changes(graph, allow_changes=True) keeps 1424 of them
(28.1 %) and removes 3648. Classifying each edge by the first failing clause of
the production predicate:

| reason | edges |
|---|---|
| kept (exact crossing, direction matches, start inside the start range) | 1424 |
| start before the start range (road_s_m < low + 7, or < low + 32 for B) | 1672 |
| start after the start range (road_s_m > high) | 1976 |
| no exact directed policy crossing | 0 |
| edge type vs crossing side mismatch | 0 |
| waypoint lane id mismatch | 0 |
| road or direction mismatch | 0 |
| undefined permission range | 0 |

The counts sum to 5072, so the classification is total. allow_changes=False
removes all 5072 and keeps none, which is the fail-closed path used when the map
is invalid.

For the 1424 retained edges:

- each resolves to exactly one record in lane_boundaries (same from_lane,
  to_lane and side): 0 failures;
- the record's direction and road_id equal the source waypoint's: 0 failures;
- the source road_s_m lies inside directed_permission_ranges(...)[0]: 0
  failures;
- the retained edges jointly use 152 distinct crossings, i.e. every policy
  crossing has at least one usable start waypoint;
- crossings_without_any_kept_edge is empty.

## 5. Graph metadata (STATIC)

Both group2_city_demo_waypoints.json and group2_city_navigation_waypoints.json:

- record source_world_sha256 = aa689ec1...f22b;
- record lane_change_map.policy_sha256 = 6e39ee15...7ac3;
- carry 152 lane_boundaries records and boundary_count = 152;
- return (True, None) from validated_graph_map.

validate_policy(POLICY, graph=GRAPH, world_path=WORLD) also returns
(True, None).

## What this review does not claim

- It says nothing about real-road law. The policy is a statement about this
  project's generated mesh.
- It does not re-derive the marking geometry; that is the separate
  mesh_policy_oracle.py evidence, which reads only the world text.
- It does not review runtime consumption (lane_change_observation.py,
  navigation_planner_bridge.py, src/group2_autonomy/planning/lane_change.py,
  basic_planner.py). Those belong to issue #24.
