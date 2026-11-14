# D2 direct route through the official City Demo entry

Status: **PASS**.  This is a native-entry run: Webots opens
`examples/webots_demo/worlds/group2_city_demo.wbt`, the world's own
`controllerArgs ["vision_navigation", "demo"]` starts the normal runtime, the
simulation is played in real time, **D2** is selected in the real **Robot
Window** page and **GO · PLAN & DRIVE** is pressed.  The drive ends **PARKED** in
the original bay `PARK_G_V_B_4_5_L_04`.

The new route is 673.2 m instead of the 946.7 m detour that went east through
G_D2 and G_D3: S → C2 straight → C3 left → B3 right → B4 straight → original bay.

| item | value |
| --- | --- |
| world | `examples/webots_demo/worlds/group2_city_demo.wbt` |
| world SHA-256 | `febf6dc7024939754cd5e8f2d62329131fc9f9221553de3bd0c0ba9f17edbdfa` |
| controller entry | `vision_navigation demo` (the world's own controllerArgs) |
| simulation start | Webots Real-time (Play), `--mode=realtime` |
| Robot Window | `http://localhost:1234/robot_windows/group2_navigation_map/group2_navigation_map.html?name=vehicle` |
| destination | **D2** = `EXIT_G_V_B_4_5`, bay `PARK_G_V_B_4_5_L_04` |
| exit-selection config SHA-256 | `ee8821bf05411bd071814a7ac1e519c5b44a79b851d72116c2b0355bfa127b3d` |
| derived graph SHA-256 | `d33a31a438249126f935ca76434002a1e102bff63f7d5b523d0dce197d34fa0c` |
| coverage matrix loaded by the run | `70d8798657444b50d27ca0593e8416ee47e4e19cafbf8adb331cfa5f43d88972` |
| committed coverage matrix | `e5d6ba273b581cb1f2563259c321ede78544fa48a6df9a0a54b28bdf0eaa05d0` (D2 and D10 evidence paths updated after the runs; same graph) |
| frame trace | 14,350 D2 frames, 168,375,208 bytes, SHA-256 `00e73c030a326d41742aa174544b8f5b89ce7c9bc4f390310aac74e4932a6003` |
| result | **PARKED**, `PARK_COMPLETE`, "parked in the declared bay; restart requires a simulator reset" |

## Method and controls

The normal entry was not replaced and no navigation request file was written.
The world's controller started the vision-navigation runtime and built the
object + LiDAR + traffic-light + speed-sign channels itself.  The only
environment variable set for this run was `GROUP2_FRAME_TRACE`, which makes the
controller record its own per-cycle diagnostic frame; it is not a request and it
does not change control, the graph or the route.

The real Robot Window page served by Webots was opened in Edge and driven
through the Chrome DevTools Protocol: the actual `<select id="destination">`
was set to `EXIT_G_V_B_4_5`, the actual `#go` button was clicked, and the page
status/detail were read until `PARKED`.  The page uses the same RobotWindow.js
bridge and controller handler as the docked window.

`route.json` is produced by `analyze_native_d2.py` from the frame trace, not
from the plan.  It records the connector that was actually traversed, the exit
lane reached, the visual-handover interval and the final parking state.

## Recorded route (frame trace, not the plan)

| junction | connector | action | entry lane | exit lane | heading change | traversal |
| --- | --- | --- | --- | --- | --- | --- |
| G_C2 | `G_C2:X08763026` | straight | `G_V_C_1_2:F0` | `G_V_C_2_3:F2` | 92.5° → 89.7° | 72.00–85.57 s |
| G_C3 | `G_C3:X03760562` | **left** | `G_V_C_2_3:F2` | **`G_H_3_B_C:B0`** | 89.7° → −178.9° | 95.50–109.67 s |
| G_B3 | `G_B3:C00041` | **right** | `G_H_3_B_C:B0` | `G_V_B_3_4:F2` | −179.1° → 88.5° | 118.00–131.35 s |
| G_B4 | `G_B4:C00050` | straight | `G_V_B_3_4:F2` | `G_V_B_4_5:F1` | 89.6° → 90.2° | 139.92–160.94 s |

There is no G_D2 or G_D3 traversal.  The C3 exit lane in the trace is
`G_H_3_B_C:B0`, the rightmost westbound lane, which is the entry lane of the
B3 right turn.  The B3 traversal turns from heading −179.1° to 88.5°, i.e. it
completes the west-to-north right turn; B4 then continues straight into
`G_V_B_4_5:F1`, the declared parking-approach lane.

## Visual handover after every junction

| junction | reacquire | distance after reacquire start | lane confidence at handover |
| --- | --- | --- | --- |
| G_C2 | 0.31 s | 1.384 m | 0.8937 |
| G_C3 | 0.31 s | 1.132 m | 0.8929 |
| G_B3 | 0.31 s | 1.356 m | 0.8934 |
| G_B4 | 0.31 s | 1.387 m | 0.8933 |

Every junction leaves `LANE_REACQUIRE` and returns to `ROAD_LANE_KEEP` with
`path_source = ego_corridor` after 0.31 s; vision tracking is reacquired after
the C3 left turn as well as after the other connectors.

## C3 merge-yield coverage

The new left exit shares `G_H_3_B_C:B0` with the present southbound right turn
`G_C3:C00107`.  Both C3 approaches are on the same `NS` signal axis
(`TL_C3_S` on `G_V_C_2_3` and `TL_C3_N` on `G_V_C_3_4` in
`traffic_light_positions.json`), and `city_traffic_lights.py` drives both from
the same `ns` phase.  The conflict is therefore real and the connector is
released with `merge_yield = true` and `yield_connectors = ["G_C3:C00107"]`.
The eastbound straight `G_C3:C00124`, which also ends on B0, is on the `EW`
axis and is recorded as signal-separated, not yielded to.

The native run observed the gate on every C3 traverse frame:

- lidar coverage of the `merge:G_C3:C00107` path: **1.0**;
- state counts: **clear 975**, **unknown 79**, **not_required 351** after the
  merge commit distance;
- maximum conflict wait: **0.0 s**; maximum unknown wait: **0.79 s**, below the
  8 s bounded wait; no merge hold or stop occurred;
- the transient unknowns are unconfirmed isolated lidar returns, not a
  vehicle-sized cluster.

This run has no second moving vehicle, so it covers the normal clear case.  The
conflict case is a **policy test**, not a run with a conflicting vehicle:
`test_c3_d2_left_exit_arms_the_merge_gate_against_the_same_phase_right_turn`
drives the real `JunctionDrivePolicy` against the real `G_C3:C00107` path.  An
empty covered sector is `clear`; a three-beam vehicle cluster placed on that
path is `conflict` on `merge:G_C3:C00107`; a missing scan is `unknown`, never
clear.

## Distance and parking result

| measurement | value |
| --- | --- |
| planned route before (the old D2 detour) | 946.7 m |
| planned route now | **673.17 m** |
| driven road distance to the parking takeover | 638.74 m |
| parking phase distance (takeover → bay stop) | 34.71 m |
| driven total (road + parking) | 673.47 m |
| final pose | (−158.752, 236.528, 94.95°) |
| bay reference | (−158.75, 236.5) |
| position error | **0.028 m** |
| heading error | 4.95° |
| final speed | 0.0 m/s |

The planned 673.17 m is the same route measurement used in the D1–D11 table; it
includes the 34.71 m parking approach.  The driven total differs from the plan
by +0.30 m, which is the normal lane-keeping wiggle rather than a different
route.

## Screenshots

| file | content |
| --- | --- |
| `00-world-opened.png` | `group2_city_demo.wbt` open in Webots, Real-time at 1.00×, telemetry started, car braked at S |
| `01-ready.png` | Robot Window at `WAITING_FOR_DESTINATION` with D2 in the selectable original-exits group |
| `02-go-clicked.png` | D2 selected and GO clicked |
| `03-driving.png` | driving after the B4 red-light wait |
| `04-traffic-wait.png` | `TRAFFIC_WAIT` during the B4 traverse |
| `05-parking-approach.png` | `PARKING_APPROACH` |
| `07-parking-execute.png` | `PARKING_EXECUTE` |
| `08-parked.png` | final **PARKED** page, route drawn to the original bay |
| `09-final.png` | final page state |
| `10-webots-parked.png` | Webots desktop at the end, 0.0 km/h, brake held |

The raw `frames.jsonl` (168 MB) is not committed; its size and SHA-256 are in
`route.json`, and the committed `route.json` is the complete connector-level
summary of it.

## D1-D11 regression and the D10 side effect

`main11_route_regression.md` compares all eleven destinations with the same
fixed start and the same planner/cost model.  Nine routes are byte-identical in
connector sequence; only D2 and D10 change:

| D | before m | after m | delta m | before ETA s | after ETA s | delta s |
| --- | --- | --- | --- | --- | --- | --- |
| D2 | 946.7 | 673.2 | −273.5 | 208.31 | 148.27 | −60.04 |
| D10 | 663.1 | 647.9 | −15.2 | 146.01 | 145.48 | −0.53 |

D3 is unchanged and still goes C2 X → `G_V_C_2_3:F1` (middle of three), C3
`C00103` → `G_V_C_3_4:F2` (central of four), and only then C4 X →
`G_V_C_4_5:F2`.  D11 is unchanged: C2 `C00073` → F0, C3 `C00101` → F0,
C4 `C00127`, D4 `C00224`.

The new C3 left exit also shortens D10, whose old route stayed on C through C4
and approached B4 from the east.  Because that is a route change, D10 was
re-driven on the final graph and ended **PARKED** in the same bay; its evidence
is in `d10-recheck/` and its coverage entry now points there.
