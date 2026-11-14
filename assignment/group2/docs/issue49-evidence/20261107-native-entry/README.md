# Native entry acceptance - 2026-11-07

Status: **PASS**. The promoted world was opened directly from the Webots GUI,
started with the Simulation > **Real-time** (Play) action, **D3** was selected in
the vehicle's Robot Window, **GO** was clicked, and the drive ended **PARKED**.

## What was opened

| item | value |
| --- | --- |
| world | examples/webots_demo/worlds/group2_city_demo.wbt |
| world SHA-256 | febf6dc7024939754cd5e8f2d62329131fc9f9221553de3bd0c0ba9f17edbdfa |
| launch | Webots R2025a GUI, the world path passed on the command line (same as File > Open World) |
| startup switches | none. No GROUP2_* or CITY_TRAFFIC_* variable was set before or during the run |
| Play | Simulation menu, **Real-time** (Ctrl+2) |
| destination | **D3** = exactly `EXIT_G_V_C_4_5` |

The authored grid map is still preserved byte-for-byte at
`examples/webots_demo/worlds/group2_city_demo_baseline.wbt`
(SHA-256 `0d0abc9255e97af95217330c2698a9f9807b8c6a9cc6d15402823ca2816dc3a5`)
with its policy (`e86ba1bf...`); the run above used the promoted demo world, not
the baseline.

## What the run proved

The Webots console (`webots_console.log`) records the controller arguments the
world supplied and the configuration the native entry resolved:

```text
INFO: group2_demo: Starting controller: ...python.exe -u group2_demo.py vision_navigation demo
[traffic-lights] native LED instances: 165 configured: 108 copies: 57
[demo-entry] native world entry: mode=vision_navigation entry=demo start=vision_default speed=dynamic layout=traffic_light_positions_vision_navigation.json
[demo-entry] configuration: {'entry': 'demo', 'mode': 'vision_navigation', ..., 'traffic_light_layout': '...\\traffic_light_positions_vision_navigation.json', 'channels': ['GROUP2_INTEGRATION_LIDAR', 'GROUP2_INTEGRATION_LIGHTS', 'GROUP2_INTEGRATION_OBJECTS', 'GROUP2_INTEGRATION_SIGNS']}
```

- `vision_navigation demo` is the world's own `controllerArgs`; the normal
  entry is the new vision-navigation runtime, not `navigation_guidance`.
- The entry selected `vision_default`, the default `dynamic` road-limit
  profile, and the object + LiDAR + traffic-light + speed-sign channels.
- The traffic-light controller enumerated **165 native LED instances** against
  **108 configured** LEDs: 55 physical heads for 36 logical signals. That is the
  B4 head count (54 heads on the authored map plus `TL_B4_W(1)`), and 57 copies
  is the B4 layout. The matcher layout is the same
  `traffic_light_positions_vision_navigation.json`.

Robot Window result (`ui_result.json`):

| field | value |
| --- | --- |
| ready status | WAITING_FOR_DESTINATION |
| options | 22 (12 selectable, 10 shown unavailable) |
| selected | D3 - value `EXIT_G_V_C_4_5`, enabled |
| GO -> DRIVING | 2026-11-07 14:43:09 Sydney |
| PARKING_APPROACH | 14:44:39 |
| PARKING_EXECUTE | 14:44:43 |
| final | **PARKED** at 14:45:01, `Phase PARK_COMPLETE`, "parked in the declared bay; restart requires a simulator reset" |

## Screenshots

| file | content |
| --- | --- |
| 01-world-opened-paused.png | the promoted world opened in Webots, still paused at 0:00 |
| 02-simulation-menu-real-time.png | the Simulation menu used to start the run (Real-time = Play) |
| 03-running-telemetry.png | the running demo: model lane, objects, speed sign, telemetry |
| 04-robot-window-ready.png | Robot Window at WAITING_FOR_DESTINATION, map loaded |
| 05-robot-window-go-clicked.png | D3 selected and GO clicked |
| 06-robot-window-driving.png | the Robot Window while driving |
| 07-robot-window-parked.png | the final **PARKED** state, destination `EXIT_G_V_C_4_5` |
| 08-webots-parked.png | the Webots desktop at the end, simulation time 3:33, speed 0.0 |

## Method and limits

The Robot Window page was the one Webots serves for the vehicle's
`window "group2_navigation_map"` field:
`http://localhost:1234/robot_windows/group2_navigation_map/group2_navigation_map.html?name=vehicle`.
It was driven through the Chrome DevTools Protocol, clicking the real
destination select and the real GO button and reading the page status. The page
uses the same RobotWindow.js bridge and the same controller handler as the
docked window (the same method as docs/issue49-evidence/20261106-ui). No request
file was written and no test-only environment variable was set.

This is one GUI session. It does not re-run the 22-scene matrix and it is not a
claim about every destination.
