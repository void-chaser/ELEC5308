# D3 through the official City Demo entry (real Robot Window)

Status: **PARKED**.  This is the run the acceptance harness cannot produce: a
person opens `group2_city_demo.wbt`, the world's own `controllerArgs
["vision_navigation", "demo"]` selects the normal entry, Play is pressed, D3 is
chosen in the **real Robot Window** and **GO · PLAN & DRIVE** is pressed.  No
navigation request is written and no other world's content is copied in.

## What was done

1. Webots R2025a opened `examples/webots_demo/worlds/group2_city_demo.wbt`
   directly (`--mode=realtime`, no launcher, no environment overrides).
2. Play.  The scene tree selection shows `Selection: BmwX5 (Robot)`, the
   telemetry window reports the object, LiDAR, light and speed-sign channels
   (`Objects 4  Signs 0`, `sign: type=traffic_light ...` in the console), so the
   demo entry activated its four channels by itself.
3. Robot Window (`group2_navigation_map`, served at `localhost:1234`):
   destination `EXIT_G_V_C_4_5`, then **GO · PLAN & DRIVE**.

The Robot Window is opened from the robot node: right-click the `DEF
EGO_GROUP2_RED_CAR BmwX5 (Robot)` row in the scene tree and choose **Show Robot
Window** (right-clicking the car body in the 3D view selects a child Solid, whose
menu answers `Cannot show <none> robot window`).  Webots then opens the page in
the system browser.

## Two runs, same clicks

| run | extra environment | result |
| --- | --- | --- |
| plain | none | `PARKED`, `Phase PARK_COMPLETE`, "parked in the declared bay" |
| traced | `GROUP2_FRAME_TRACE` (frame recorder only) | `PARKED`, and the connector-level record below |

The first run is the pure default entry.  The second repeats the same GO with the
controller's frame recorder on so the lane sequence is recorded rather than only
seen; the recorder is a diagnostic, not a request and not a graph override.
`parked-detail.png` is the Robot Window line at the end of the traced run.

## Recorded route (`route.json`)

| junction | connector | exit lane |
| --- | --- | --- |
| G_C2 | `G_C2:X02727882` | `G_V_C_2_3:F1` (middle of three) |
| G_C3 | `G_C3:C00103` | `G_V_C_3_4:F2` (central lane of four) |
| G_C4 | `G_C4:X03283745` | `G_V_C_4_5:F2` (bay approach lane) |

Then `PARK_APPROACH → PARK_CONFIRM → PARK_EXECUTE → PARK_COMPLETE` into
`PARK_G_V_C_4_5_L_04`: final pose `(-12.252, 236.533, 1.657)`, **0.033 m** from
the declared bay stop `PARK_G_V_C_4_5_L_04:016`, heading 4.94° off, speed
0.0 m/s, 19689 recorded frames.

The derived graph is the default configuration
(`d59a2fdce910df66fcf284a3ebc83edc875c48bd1afd0656c41f0387aa32acf9`), i.e. the
same graph the D1-D11 planning comparison and the acceptance run used.

## Merge-yield coverage

The C4 connector carries `merge_yield` against `G_C4:C00130`.  The City Demo world
has no second moving vehicle, so the conflict case is covered by
`test_c4_new_exit_arms_the_merge_gate_against_its_sibling`, which drives the real
`JunctionDrivePolicy` with the real sibling path: an empty covered sector is
`clear`, a vehicle-sized return cluster is `conflict` on `merge:G_C4:C00130`,
and a missing scan is `unknown`.  This run covers the normal, clear case.
