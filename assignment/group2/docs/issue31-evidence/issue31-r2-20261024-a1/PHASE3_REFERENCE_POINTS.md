# Phase 3 — (5) every traffic stop distance is a front-bumper gap

## Reference points, verified in the code

| Distance | Producer | Reference point before | Evidence |
|---|---|---|---|
| `stop_sign` `distance_m` | `TrafficSignDistanceEstimator.estimate` | **camera optical centre**: `f * sign_width / box_width`, no offset | `src/group2_autonomy/perception/traffic_sign_distance.py` (estimate, and the new `forward_offset_m` at lines 19-44) |
| `traffic_light` `distance_m` | `PerceptionPipeline._add_traffic_sign_distances` runs the **same** estimator over every condition with a bounding box (the recognizer alone leaves `distance_m=None`) | **camera optical centre** | `src/group2_autonomy/perception/pipeline.py:337-338`; `traffic_light.py` recognizes the state only |
| `stop_line_distance_m` | `StopLineDetector.detect` -> `LaneDetector._pixel_to_local_ground(camera_forward_offset_m=forward_offset)` | **vehicle origin (rear axle)**: the ground projection adds the camera offset | `src/group2_autonomy/perception/stop_line.py:58`, `lane.py:126` |
| obstacle clearance | `clearance = forward - front_overhang_m` | **front bumper**; the demo passes `FRONT_SWEEP_M = 3.6775` | `src/group2_autonomy/planning/basic_planner.py` (`_speed_from_obstacles`), `examples/webots_demo/controllers/group2_demo/group2_demo.py:1479` |
| red-light cache anchor | `vehicle_state.position + distance * (cos, sin)` | the **same** vehicle origin used for `distance_m`; recorded and reused at that same point, so the cache is internally consistent either way | `basic_planner.py:2144` and `2163` |

The camera offset itself is measured: `CAMERA_FORWARD_OFFSET_M = 1.72`
(`examples/webots_demo/controllers/group2_demo/camera_geometry.py`), i.e. the
camera optical centre sits 1.72 m ahead of the vehicle origin.

So the planning notes were right on three of four rows and the traffic-light row
shares the stop-sign path: signs and lamps were measured from the camera
optical centre while the planner compared them as if they were measured from the
vehicle origin. The stop line already was origin-referenced (only its docstring
said "camera ground origin").

## What changed

1. `TrafficSignDistanceEstimator` gained `forward_offset_m: float = 0.0`
   (finite, non-negative, `ValueError` otherwise) and adds it once to the
   apparent-size estimate. The default keeps every existing caller identical.
2. `PerceptionPipeline._add_traffic_sign_distances` passes
   `camera_info["camera_forward_offset_m"]`, which the adapter already publishes
   from the demo's `CAMERA_FORWARD_OFFSET_M`. Signs **and** lamps therefore reach
   the planner as distances from the vehicle origin. With a producer that omits
   the field the offset is 0.
3. `BasicPlanner._speed_from_traffic_conditions` converts every traffic distance
   to a bumper gap **once**, at the top of the condition loop
   (`max(0, distance - front_overhang_m)`, `basic_planner.py:2267`), and every
   branch (red, green, yellow, STOP, pedestrian crossing, red-light cache) uses
   that value. `front_overhang_m` defaults to 0, so legacy callers are unchanged.
4. `core/types.py`: `TrafficCondition.distance_m` documents the vehicle-origin
   contract (line 331) and `PerceptionResult.stop_line_distance_m` no longer says
   "camera ground origin" (line 377).

## Where the bumper stops now

`_approach_speed` (line 2045) keeps its 1 m stand-off; after the change that
1 m is a **bumper** stand-off.

| Rule | Old bumper gap at the stop command | New bumper gap | Shift |
|---|---:|---:|---:|
| red / yellow light (`distance - 1.0` reaches 0) | -0.96 m (bumper 0.96 m **past** the line) | +1.00 m | +1.96 m earlier |
| STOP sign (`distance <= stop_distance_m = 5.0`) | +3.04 m | +5.00 m | +1.96 m earlier |
| pedestrian crossing (same `_approach_speed`) | -0.96 m | +1.00 m | +1.96 m earlier |

The shift is `front_overhang_m - 1.72 = 3.6775 - 1.72 = 1.9575 m` in every row:
the producer stopped underestimating by 1.72 m and the planner stopped comparing
an origin distance with a bumper clearance.

The red-light cache anchor moves 1.72 m forward with the distance (it now equals
the true signal position) and 3.6775 m closer relative to the vehicle origin; it
is still recorded and read at the same point, so the cached constraint stays
consistent with the observation that created it.

## Impact check (done before changing code)

| Place | Result |
|---|---|
| `examples/webots_demo/scenarios/*.json` | no `stop_line`, `stop_sign` or `traffic_light` key at all (0 matches): no scenario asserts a stop position |
| `examples/webots_demo/tools/verify_issue22_scenario.py` | checks lane-change gates, TTC and completion; no stop-line/light/STOP geometry |
| `examples/webots_demo/tests/` | one hit, `test_lane_change_policy_fail_closed.py:226`, is the marking-type string `zebra_and_stop_line`, unrelated |
| `tests/unit/test_stop_line.py` | exercises the detector, whose output reference did not change |
| `tests/unit/test_traffic_light_integration.py` | builds planners without `front_overhang_m` (default 0), so every assertion is bit-identical |
| full unit suite, `-k "traffic or stop or sign or basic_planner"` | 313 passed after the change |

No existing Webots scenario asserts a stopping position, so no scenario changes.
The change is visible only to callers that pass `front_overhang_m` — the demo
does, which is the point of the item.

## Tests

`tests/unit/test_issue31_traffic_stop_reference.py` — 23 tests:

* red, green, yellow, STOP and pedestrian-crossing limits are bit-identical to
  the pre-change planner (loaded with `git show upstream/main:...`) when
  `front_overhang_m = 0`, including a five-frame red-light cache sequence;
* the STOP sign stops with a 4.32 m bumper gap at 8 m measured distance, and the
  red light reaches zero with the bumper still behind the line;
* a distance smaller than the front overhang clamps to a 0 m gap and stops
  without an exception;
* `TrafficSignDistanceEstimator`: default offset changes nothing, 1.72 adds
  exactly 1.72, and -1 / NaN / inf raise `ValueError`.

## Two further semantics moved by the same conversion (R4)

* **Pedestrian crossing, `2 x slow_distance_m` threshold.**
  `_speed_from_traffic_conditions` gates the crossing cap on
  `distance_m <= slow_distance_m * 2`. After the conversion that distance is a
  bumper gap, so the cap now starts 3.6775 m earlier (at a 20 m bumper gap
  instead of a 20 m origin distance, i.e. a 16.32 m gap).
* **Red-light cache release at `remaining < -2.0`.**
  The anchor is recorded as `vehicle_state.position + distance * (cos, sin)`
  with the same converted distance, so `remaining` is the bumper-referenced
  distance along the cached heading. The cache is now released 2 m after the
  **bumper** passes the anchor, instead of 2 m after the vehicle origin does,
  i.e. 3.6775 m later in space.
