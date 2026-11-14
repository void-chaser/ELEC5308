# Real Robot Window acceptance

Status: **the normal entry, the real Robot Window page and the STOP latch were
exercised through the page controls**, not by writing a request file.

## Method

The normal launcher was started unchanged:

    python examples/webots_demo/tools/launch_vision_navigation.py

Webots served the real Robot Window at:

    http://localhost:1234/robot_windows/group2_navigation_map/group2_navigation_map.html?name=vehicle

Microsoft Edge was opened against that URL and driven through the Chrome
DevTools Protocol. The automation clicked the actual destination input, the
actual GO button and the actual STOP button, and read the page status and
detail elements. The screenshots are CDP captures of that page. No request
file was written and no test-only bootstrap (GROUP2_VISION_NAV_ALLOW_PLAN_ONLY
or GROUP2_VISION_NAV_TEST_FAULTS) was set.

## 1. Menu and GO/park on D1

The destination menu contains the 11 main targets D1-D11 under "Original city
exits (EXIT_*)" and all 11 are enabled. The other 10 options (C2_STRAIGHT,
C2_RIGHT, C3_RIGHT, LEFT_EXIT_DETOUR and the six parking-bay probes) are shown
in the disabled "Unavailable (not selectable)" group with their reasons. The
screenshot menu.png shows the expanded list.

The automation selected EXIT_G_V_B_1_2 (D1), pressed GO, and observed:

| field | value |
| --- | --- |
| ready status | WAITING_FOR_DESTINATION |
| final status | PARKED |
| final detail | Destination EXIT_G_V_B_1_2, Phase PARK_COMPLETE, parked in the declared bay; restart requires a simulator reset |
| available destinations | 11 |
| disabled options | 10 |
| status samples | 101 |

This is a normal-entry GO through the real page. D1 uses the C2 generated exit
selection and the final bay, so it covers the new exit-selection route through
the same handler the headless acceptance uses. The updated coverage matrix was
loaded before this session; no plan-only override was accepted or needed.

Screenshots:

* ui-d1-park/01-ready.png
* ui-d1-park/02-go-clicked.png
* ui-d1-park/03-parked.png
* ui-d1-park/04-menu.png

## 2. STOP during driving and a late GO

A fresh simulation was used. The same page sent:

| request | simulation time | accepted | reason |
| --- | --- | --- | --- |
| ui-1 navigate EXIT_G_V_B_1_2 | 4.15 s | true | - |
| ui-2 stop | 10.79 s | true | operator_stop |
| ui-3 navigate EXIT_G_V_B_1_2 (late GO) | 16.40 s | false | restart_requires_reset |

After ui-2 the page status was STOPPED and the detail was
"Destination EXIT_G_V_B_1_2 - Phase STOP - Path none - operator_stop". After
the late GO ui-3 the status remained STOPPED; the controller recorded the
refusal as restart_requires_reset. The frame trace ends at 136.84 s with state
STOPPED, speed 0.0. The raw trace is 13,684 frames and 133,988,054 bytes; it
stays on the workstation and its SHA-256 is in ui-stop-v2/request_refusal.json.

The late navigation request is rejected because the STOP latch is permanent
until a simulator reset. This is the same rule the headless stop/parking_stop
scenarios test.

Screenshots:

* ui-stop-v2/01-ready.png
* ui-stop-v2/02-go-clicked.png
* ui-stop-v2/03-driving.png
* ui-stop-v2/04-stopped.png
* ui-stop-v2/05-late-go.png

## 3. What this does not claim

* The browser page is the real Robot Window page served by Webots; it is not
  the embedded dock of the Webots main window. The page uses the same
  RobotWindow.js WebSocket bridge and the same controller handler.
* The screen captures use a headless Edge viewport (750x485 for the status
  shots and 1280x980 for the menu), not the full Webots desktop.
* No UI session is counted in the 22-run driving matrix. The UI evidence is
  separate and is not a substitute for the per-run camera and telemetry.
