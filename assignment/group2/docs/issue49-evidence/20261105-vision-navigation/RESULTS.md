# Issue #49 normal entry: vision navigation demo, end-to-end acceptance

Status: **the normal user entry is integrated and accepted on the declared routes
and scenes** (2026-11-05, candidate 4a8502d). Issue #49 stays OPEN for review.
The item-5 component/scenario evidence (obstacles, lights, combined) remains the
separate acceptance at candidate e199ce8 described in
docs/issue49-evidence/20261105-item5/.

## 1. Candidate and history

| item | value |
| --- | --- |
| accepted item-5 candidate | e199ce8 |
| group mainline (unchanged, includes #47) | 67426b7 |
| normal-entry acceptance candidate | 4a8502d |
| branch | feat/issue49-vision-road-foundation |
| criteria | examples/webots_demo/scenarios/vision_navigation_tolerances.json, sha256 15e717ecc842a1de271214cc6d2db7cb07b4093099565c4ac251f6db162253ae |
| world | examples/webots_demo/worlds/group2_vision_navigation.wbt, sha256 05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a |

The world differs from the accepted road-only base world by one line: the ego
controller argument becomes vision_navigation. The base hash and the derived
hash are in group2_vision_navigation.meta.json.

## 2. The entry and the real call chain

Launcher: examples/webots_demo/tools/launch_vision_navigation.py

    python examples/webots_demo/tools/launch_vision_navigation.py

It sets GROUP2_VISION_NAV_AUTHORISED and the objects/lidar/lights switches for
this child process only, removes every test-only switch it knows about, and
opens the derived world at normal (not fast) speed.

Call chain: world -> controller group2_demo (argument vision_navigation) ->
vision_navigation_config.resolve_run_mode -> VisionNavigationRuntime (destination
router + GO/STOP + status + accepted JunctionDrivePolicy) -> BasicPlanner
(road_only_vision with junction_path_policy = the runtime) -> real
ego_corridor model on ordinary roads, locked connector in a junction -> one
Controller.compute per cycle.

The Robot Window actions (navigate/stop/hello) are consumed by WebotsMapBridge
and passed to VisionNavigationRuntime.handle_request. A headless request file
(GROUP2_VISION_NAV_REQUEST) carries the same JSON schema to the same handler, so
the acceptance runner exercises the user path rather than writing a planned
path.

## 3. Destination planning (legal lane-level routing)

destination_routes.py:

- the start is the lane the vehicle actually occupies: exactly one travel lane
  within 1.9 m with a heading within 30 degrees and a lateral offset within
  1.2 m. A pose between lanes is refused (start_lane_ambiguous), never snapped;
- lane-change edges and junction connectors that fail the accepted connector
  policy are removed before A*; the search cost is approximate travel time
  (distance / edge speed), unchanged from the existing A*;
- the result is classified as direct_legal, legal_detour (a shorter route exists
  but uses prohibited edges), not_executable (topologically reachable but needs
  prohibited edges), unreachable, or unsupported_geometry (legal route, connector
  geometry fails);
- the connector chain becomes a RouteSpec and junction_plan.build_plan verifies
  identity, entry/exit lanes, endpoints, curvature/steering and the swept body.

Supported destinations: C2_STRAIGHT, C2_RIGHT, C3_RIGHT, LEFT_EXIT_DETOUR.
Parking and unknown ids are rejected with a reason. The LEFT_EXIT_DETOUR case is
the genuine legal detour: the shorter 21.6 s route needs a lane change, so the
planner returns the 76.8 s loop C2 -> C3 -> D3 -> D2 -> C2 and passes G_C2
twice. The route's final connector crosses the first pass within centimetres;
the policy projects inside a station window around the previous station so the
phase machine cannot jump laps.

## 4. GO / STOP / arrival semantics

- Before GO the runtime returns an empty path with target 0, so the vehicle is
  braked; the window shows WAITING_FOR_DESTINATION.
- GO is accepted only while stationary, from a unique lane, for a supported,
  executable destination; it creates a new route_epoch. A refused GO leaves the
  vehicle stopped and reports the reason; it never falls back to cruising or map
  following.
- STOP latches (emergency stop in every phase). A later GO, including a stale
  request, is refused with restart_requires_reset; this delivery only restarts
  after a simulator reset.
- Arrival latches when the reference point rests within one front extent plus the
  stop margin of the goal (226.80 of 232.43 m in the single-junction run), and is
  reported as ARRIVED. Restart again requires a reset.
- Status messages carry the state, destination, junction phase, executed path
  source and the stop/refusal reason.

## 5. Acceptance matrix (candidate 4a8502d, seven runs, all PASS)

| scenario | result | key measurement |
| --- | --- | --- |
| idle | PASS | 1240 cycles, max speed 0.014 m/s, target 0, state WAITING_FOR_DESTINATION |
| single_junction (C2_STRAIGHT) | PASS | GO at 4.8 s, one connector G_C2:C00073, arrived at 226.804/232.429 m, hold 1.65 s, every moving road cycle ego_corridor |
| two_junctions (C3_RIGHT) | PASS | G_C2:C00073 then G_C3:C00102, arrived at 389.625/395.249 m, 60 vision-loss cycles all under the degraded cap, 0 map-on-road cycles |
| phase_shift (GO at 11 s) | PASS | same route at a different light phase, arrived at 226.804 m, hold 1.23 s |
| detour (LEFT_EXIT_DETOUR) | PASS | classification legal_detour, five connectors C00073/C00102/C00197/C00164/C00100, G_C2 occurrences 1 and 2, arrived at 839.325/844.949 m, 207 s |
| stop | PASS | STOP accepted at 24.28 s, rest in 0.59 s, 0 cycles restarted, late GO refused, final state STOPPED |
| reject (PARK_01) | PASS | final state ERROR, reason "parking into a PARK bay is outside this delivery", 0 accepted requests, 0 moving cycles |

Every run: source_unchanged true, same candidate and criteria hash, channels
exactly objects+lidar+lights, no controller crash, no test-only environment.

## 6. Evidence and reproduction

docs/issue49-evidence/20261105-vision-navigation/acceptance-final/<scenario>/
contains run_record.json (candidate, clean tree, all hashes, world meta,
criteria, interpreter, Webots version), run_result.json, the per-cycle frames
(gzipped, full JSONL) and analysis.json/analysis.md.

    python examples/webots_demo/tools/run_vision_navigation_acceptance.py --scenario detour --run-id vn-detour-final --output <dir> --world examples/webots_demo/worlds/group2_vision_navigation.wbt --criteria examples/webots_demo/scenarios/vision_navigation_tolerances.json
    python examples/webots_demo/tools/analyze_vision_navigation_run.py --run-dir <dir> --criteria examples/webots_demo/scenarios/vision_navigation_tolerances.json

The analyzer reads plain or gzipped frames. Summary: acceptance_summary.json.

## 7. Engineering iterations before the frozen candidate

1. The first single-junction run stopped correctly at 226.80 m but never latched
   arrival: the test used a 2.5 m margin while the route-end boundary leaves the
   reference point one front extent plus the stop margin short. The margin now
   derives from the same constants (6.5 m).
2. The first detour run failed inside the first C2 connector at station 139.7:
   a global projection jumped to station 746.35, where the final connector
   crosses the first pass 0.8 cm away, and the phase machine read that as
   departed_connector. The projection now uses a station window; the same
   junction is still recognised on its second pass.
3. A stop-run check counted standstill jitter as movement; the check now uses
   displacement and a gross speed bound.
4. The normal-entry status now reports a junction failure as ERROR with its
   reason instead of DRIVING.
5. The monitor no longer treats a legal red-light rest as the route end.

These are code/analyzer corrections, not criteria relaxations; the criteria file
was fixed before the acceptance matrix. The earlier matrix (acceptance/) ran six
passes and the detour failure; it is retained on the workstation but not
archived, and is superseded by acceptance-final/.

## 8. Supported, not supported, not verified

Supported: visual road keeps, selected-connector junction crossing and visual
reacquisition, object detection/tracking/LiDAR fusion with obstacle stop and
release, real traffic-light colour recognition and red/green handling, GO/STOP,
legal detour routing, in-lane arrival.

Not supported: parking into PARK bays, lane changes, overtaking, obstacle
avoidance by lane change, arbitrary city destinations, restart after STOP or
arrival without a simulator reset.

Not verified in this round: the sign channel (off), LiDAR-only (camera-missing)
obstacle handling, and destinations outside the four-entry catalogue.

## 9. Legacy navigation_guidance

The older group2_city_demo.wbt + navigation_guidance mode is unchanged and still
makes the planner prefer the map route on ordinary roads. It is not the
recommended entry; README and CITY_DEMO_README say so explicitly.
