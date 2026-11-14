## Issue #49 normal usage entry: integrated and accepted (candidate 4a8502d)

This adds the user-facing entry on top of the already accepted components. Two
different claims are involved and are kept separate:

- component/scenario validation (obstacles, lights, combined) remains the
  item-5 acceptance at candidate e199ce8;
- the **normal entry** (destination choice -> planning -> driving -> arrival,
  with GO/STOP) is accepted at candidate 4a8502d.

Issue #49 stays OPEN for final review.

### How a user starts it

    python examples/webots_demo/tools/launch_vision_navigation.py

The launcher builds this child's environment (mode authorisation and exactly
objects + LiDAR + lights), removes the test-only switches it knows about, and
opens examples/webots_demo/worlds/group2_vision_navigation.wbt. The world differs
from the accepted road-only world only in the ego controller argument. The
Robot Window already existed but nothing consumed its GO/STOP actions; the new
runtime does.

Supported destinations: C2_STRAIGHT, C2_RIGHT, C3_RIGHT, LEFT_EXIT_DETOUR.
Parking (PARK_*) and unknown ids are refused with a reason.

### What the entry does

- Before GO the executed path is empty and the target is zero; the window shows
  WAITING_FOR_DESTINATION. GO is accepted only while stationary, from the lane
  the vehicle actually occupies, for a supported executable destination, and
  creates a route epoch. A refused GO never falls back to cruising or map
  following.
- STOP latches in every phase. A late or stale GO is refused with
  restart_requires_reset; this delivery restarts only after a simulator reset.
- Arrival latches when the reference point rests within one front extent plus
  the stop margin of the goal, and the window shows ARRIVED.
- Ordinary roads stay on the real ego_corridor model; only the locked connector
  (and the bounded exit hand-back) uses map geometry. One controller compute per
  cycle is preserved.
- Real object detection, tracking, LiDAR fusion, obstacle stop/release and real
  traffic-light recognition stay active. No test schedule, no fault injection,
  no scene stimulus, no timed-green or left-turn exemption.

### Lane-level routing and the legal detour

destination_routes.py locates the start from the actual pose (a pose between
lanes is refused, never snapped), removes change edges and unaccepted connectors
before A*, and classifies the result: direct_legal, legal_detour,
not_executable (topologically reachable but needs prohibited edges),
unreachable, or unsupported_geometry. The connector chain becomes a RouteSpec
and junction_plan verifies identity, lanes, endpoints, curvature and swept body.

The representative detour is real: to LEFT_EXIT_DETOUR the unfiltered shortest
route is 21.6 s and needs a lane change; the legal route is the 76.8 s loop
C2 -> C3 -> D3 -> D2 -> C2 through five connectors, passing G_C2 twice. That
route comes close to itself in the C2 junction box, so the phase machine now
projects inside a station window; without it a single cycle jumped from station
139.7 to 746.3 and latched a false departed_connector failure.

### Acceptance matrix (candidate 4a8502d, seven runs, all PASS)

| scenario | result | key measurement |
| --- | --- | --- |
| idle | PASS | 1240 cycles, max speed 0.014 m/s, target 0 |
| single_junction | PASS | GO 4.8 s, G_C2:C00073, arrival 226.804/232.429 m, all moving road cycles ego_corridor |
| two_junctions | PASS | G_C2:C00073 then G_C3:C00102, arrival 389.625/395.249 m, 0 map-on-road cycles |
| phase_shift | PASS | same destination started at a different light phase, arrival 226.804 m |
| detour | PASS | legal_detour, five connectors, G_C2 occurrences 1 and 2, arrival 839.325/844.949 m |
| stop | PASS | STOP at 24.28 s, rest in 0.59 s, 0 restarts, late GO refused |
| reject | PASS | ERROR with reason, 0 accepted requests, 0 motion |

Each run records the candidate, clean tree, hashes of code/world/graph/criteria/
checkpoint, the world meta, interpreter, Webots version and the full per-cycle
trace (gzipped). source_unchanged is true for all seven.

### Evidence

docs/issue49-evidence/20261105-vision-navigation/ contains RESULTS.md, the
acceptance-final matrix, acceptance_summary.json, the runner and the analyzer.

### Supported / not supported / not verified

Supported: visual road keeping, selected-connector junction crossing and visual
reacquisition, obstacle and traffic-light decisions, GO/STOP, legal detour
routing, in-lane arrival.

Not supported: parking into PARK bays, lane changes, overtaking, obstacle
avoidance by lane change, arbitrary city destinations, restart after STOP or
arrival without a simulator reset.

Not verified here: the sign channel (off), LiDAR-only obstacle handling, and
destinations outside the four-entry catalogue.

### Remote

Branch feat/issue49-vision-road-foundation is pushed to the personal fork at
ed2086b (acceptance candidate 4a8502d). Nothing was pushed to upstream and no
merge into main was performed.
