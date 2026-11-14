## Purpose

Continues Issue #49 from the fixed-start 11-destination matrix. This round
addresses the navigation graph and the global route choice rather than one
destination: route cost, connector admission, and how coverage is verified.

## Changes

1. **Route cost at executed speeds.** examples/webots_demo/tools/route_cost_model.py
   (vision_route_time_v2) is the single time model for the search, the plan and
   the reports. Lanes are costed at min(map limit, 5 m/s); connectors at their
   own curvature cap; each connector exit adds the visual reacquire. The old
   estimator used the map limit (up to 22.2 m/s) on a 5 m/s vehicle.
2. **Connector geometry before the search.** connector_geometry.py owns the
   steering / endpoint / swept-body checks. vision_road_route removes a failing
   connector before A*, and DestinationRouter retries with it banned (bounded
   at 3) instead of returning unsupported on the first candidate.
3. **Trajectory-based coverage.** route_trajectory_coverage.py measures lanes
   and connector windows from the recorded poses; analyze_main11_matrix.py
   reports plan coverage and actual coverage separately and never treats a
   latched connector id as proof.
4. **Connection audit.** audit_junction_connections.py enumerates every absent
   entry/exit candidate, rebuilds it with the generator's cubic, and records the
   reason and the saving. No connector was added to the graph.

## Evidence

* Previous baseline 2fab1ac; implementation ec57cd6; frozen candidate f30067e;
  formal matrix candidate f30067ee088e1d8ee90b9551daee75d6c8afd9c8.
* Graph unchanged: sha256 95b39c21b327bf7f1b027b6c6fdbd158ae0bdbd59f41ab1d69d242547ebfdabb.
* 22/22 PARKED at the frozen candidate, 11/11 light pairs differ, 128/128
  planned lane instances driven, 106/106 connector windows passed by
  trajectory, 0 ambiguous frames.
* 4 failure-handling regressions PASS (STOP, occupied bay, missing and lost
  parking observation).
* 232/232 absent connections rejected with a reason; the review's
  C2 F0 -> F2 candidate fails on a measured 0.351 m clearance to the permitted
  F1 -> F2 path.
* D10 944.6 m -> 921.4 m; the other ten routes unchanged.

Full report: docs/issue49-evidence/20261106-route-audit/README.md.
Rules: docs/issue49-route-graph-design.md.

## Engineering decisions

* The right-turn exit choice and the straight relative-lane exit are project
  rules, documented as such. The left turn stays lane-continuous. Nothing here
  is claimed to be a real-world legal permission.
* The graph file was deliberately not regenerated: a connector-identity change
  would invalidate the existing 22-run evidence for a cosmetic gain.
* The estimate excludes signal waits and the parking manoeuvre, so it is
  expected to be 12-18% below the observed run time.

## Verification

* pytest examples/webots_demo/tests: 971 passed (17 new tests for the cost
  model, the geometry filter/repair and the trajectory coverage).
* ruff check examples/webots_demo: clean.
* Formal matrix analysis: all_22_parked, all_22_source_unchanged,
  all_22_same_candidate, all_pairs_light_different, all_22_planned_lanes_driven,
  all_22_segments_traversed, all_22_handovers_passed = True.

## Unresolved matters

* Real Robot Window operator runs were not re-performed this round; the
  previous round's UI sessions remain the UI evidence and are not re-labelled.
  The request path the window uses is the same one the formal runs exercise.
* 840 straight connectors would map to a different exit lane under pure
  geometric continuity; the relative-lane rule is kept on purpose.
