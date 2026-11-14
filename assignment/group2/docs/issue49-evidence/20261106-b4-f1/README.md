# B4 F1 observed-red fix and acceptance

Status: **fixed and driven in two arrival light phases**. The B4 F1 approach now
has a real, visible secondary physical head for the existing TL_B4_W logical
signal. The production world, production signal layout and their historical
hash chain are unchanged; the head exists only in the versioned derived probe
world used by this acceptance.

| item | value |
| --- | --- |
| driving candidate (same as the 22-run matrix) | 2f1a7b29024e10cc388a5b67e5fab29dfa74947d |
| B4 run-record commit (coverage/evidence commit) | 550c1d231b782bd35dbf1dcee2f4c3ccb0b7058f |
| logical signal | TL_B4_W (site 1010) |
| physical heads | TL_B4_W (primary) and TL_B4_W(1) (secondary) |
| derived world | examples/webots_demo/worlds/group2_exit_probe_probe_G_B4_exit_straight_f1.wbt |
| world sha256 | 9a9f25605a4412a50488718d3a0d0cb44232e024d7465ba2ce7d1fe08a4630a6 |
| base world sha256 | 700b38ccd6d00a60195b354de85d9acf051cfd69b5e7353420ae74b4821b6437 |
| derived layout | docs/issue49-evidence/20261106-b4-f1/probe-worlds/traffic_light_positions_probe_G_B4_exit_straight_f1.json |
| layout sha256 | 50cfe6afe051d11f05b12bd4e7e660b90bdde47dfb91305ff69cf22ad08854bd |
| layout inventory | 55 physical heads on 36 logical signals |
| probe config | examples/webots_demo/config/junction_exit_selection_b4_probe.json (89dec30339ceeabc606306df8e47c930c7c0c3a401904cd239f0774fcc3832c0) |
| matcher sha256 | 3c50e48794079edbc0cbdc0489541f87b423235330c4aecde02f75e739721135 |
| criteria sha256 | 91e46a8196cf05bb00a64f316294364f8a8624a66aed4048371d3caf76cad73f |

## 1. What was wrong

The only B4 west head was at (-172.038, 164.4481), on the NW sidewalk corner.
At the F1 stop pose the ego is at about (-188.93, 155.25); the head projected
outside the 1280x720 frame. The red was latched from farther away, but no later
green could be observed at the stop. This is the limitation recorded in
20261106-junction-exit/B4_F1_LIMITATION.md.

## 2. What was added

A copied physical head TL_B4_W(1) at (-172.038, 150.0, 0.158), on the B4 west
approach centreline. It keeps the DEF GRID_SIGNAL_TL_B4_W and the LED names
TL_B4_W_red/yellow/green, so the real city_traffic_lights controller discovers
the extra devices by their canonical names and drives them on the same logical
phase. No second logical signal, no second schedule and no map-truth colour is
introduced.

The layout is extracted from the derived world and declares 55 physical heads
on 36 logical signals. The primary remains the first head and the site ID stays
1010. At the F1 stop pose the primary projects at u = -72.5 (outside the left
edge) and the copy at u = 1043.7 (inside). The copy is also visible from the
adjacent F0 lane (y = 151.75).

## 3. Acceptance runs

Both runs use the real inference_fp32.pt model, objects + LiDAR + lights, the
production Webots signal schedule, the real CityTrafficLightMatcher and the
normal Planner. The only enabled channels are objects, lidar and lights.
Timed-green, left-turn exemption, map-reference injection and obstacle release
are absent. The probe destination is PROBE:probe_G_B4_exit_straight_f1 on the
existing base connector G_B4:C00063 (G_H_4_A_B:F1 to G_H_4_B_C:F1, straight).

| run | arrival phase | red observation | B4 stop | green release | final |
| --- | --- | --- | --- | --- | --- |
| b4-f1-red-01 | red / stopped | red on both heads at 21.6 s, x = -190.605, 2.492 m/s | 23.13-27.52 s, 4.39 s at <= 0.05 m/s, front gap 2.837 m | 27.5 s on TL_B4_W(1), reason map_verified_same_signal_green, target 5.0 m/s | ARRIVED at x = -105.881 |
| b4-f1-green-01 | green / rolling | red on both heads at 12.8 s, x = -190.804, 2.632 m/s | no B4 stop (rolling green arrival) | 13.5 s on TL_B4_W(1), reason map_verified_same_signal_green, target 5.0 m/s, speed 1.384 m/s | ARRIVED at x = -105.881 |

### Red arrival: full stop and release

* GO accepted at 16.2 s on PROBE:probe_G_B4_exit_straight_f1.
* First mapped red at 20.3 s: both TL_B4_W and TL_B4_W(1), id 1010, 12.75 m before the stop.
* At 21.6 s both heads are still mapped red while the car is moving at 2.492 m/s.
* The car stopped at x = -188.934, y = 155.248 for 4.39 s; maximum speed 0.049 m/s.
* The painted stop line is at x = -182.42; the ego reference is 6.514 m before it and the front is 2.837 m before it (red_light remaining 2.834 m).
* The stop interval has 437 frames with the red latch active and 39 logged map-verified RED observations (the condition log is sampled at about 10 Hz).
* Green appeared on TL_B4_W(1) at 27.5 s, confidence 0.6796. Release reason map_verified_same_signal_green, signal 1010, target 5.0 m/s. The car moved from the same stop pose.

### Green arrival: rolling release

* GO accepted at 7.49 s.
* Red was mapped on both heads at 12.8 s (x = -190.804, 2.632 m/s).
* The light turned green at 13.5 s while the car was still rolling at 1.384 m/s. Release reason map_verified_same_signal_green on TL_B4_W(1), confidence 0.8576, target 5.0 m/s.
* No B4 stop is recorded; the car continued through the connector and arrived at x = -105.881.

## 4. Junction and exit lane

Both runs used G_B4:C00063 and the existing exit-selection analysis reports:

| run | connector coverage | exit lane | vision reacquire | distance/time past |
| --- | --- | --- | --- | --- |
| b4-f1-red-01 | 1.0 (2106 frames) | G_H_4_B_C:F1 | 31 frames / 673 stable | 3.398 m / 0.31 s |
| b4-f1-green-01 | 1.0 (1346 frames) | G_H_4_B_C:F1 | 30 frames / 674 stable | 3.365 m / 0.30 s |

The analyses report PASS for provenance, channels, sources, connectivity,
exit handover, merge, motion and final state.

## 5. Camera frames

The raw JPG files are the exact Camera.saveImage output at the recorded
simulation time. The annotated JPG files add a circle at the calibrated
projection of the physical head and the logged detector identity/confidence.
They are not a re-render and they do not feed the planner.

| run | frame | image t (s) | evidence row (s) | labels |
| --- | --- | --- | --- | --- |
| red | red_approach | 21.53 | 21.6 | TL_B4_W(1) red id=1010 map=True conf=0.84 |
| red | red_stop | 25.53 | 23.2 | TL_B4_W(1) red id=1010 map=True conf=0.88 |
| red | green_release | 27.53 | 27.5 | TL_B4_W(1) green id=1010 map=True conf=0.68 |
| red | green_exit | 29.03 | 29.0 | TL_B4_W(1) green id=1010 map=True conf=0.88 |
| green | red_approach | 13.03 | 12.8 | TL_B4_W(1) red id=1010 map=True conf=0.84; TL_B4_W red id=1010 map=True conf=0.81 |
| green | green_release | 13.53 | 13.5 | TL_B4_W(1) green id=1010 map=True conf=0.86 |
| green | green_exit | 15.03 | 15.0 | TL_B4_W(1) green id=1010 map=True conf=0.88 |

Red stop frame:

![B4 F1 red stop](b4-f1-red-01/red_stop_annotated.jpg)

Red approach frame:

![B4 F1 red approach](b4-f1-red-01/red_approach_annotated.jpg)

Green release frame:

![B4 F1 green release](b4-f1-red-01/green_release_annotated.jpg)

## 6. What was not changed

* group2_city_demo.wbt, group2_vision_navigation.wbt and
  traffic_light_positions.json are byte-identical to the driving candidate.
* No connector was added to the routing graph; the B4 F1 connector used here is
  the existing base graph G_B4:C00063.
* No timeout green, fixed green, direction exemption, map-colour fallback or
  moved stop line is used.
* The normal launcher strips CITY_TRAFFIC_LAYOUT, GROUP2_EXIT_SELECTION_CONFIG
  and the capture variables, so the production entry cannot inherit this probe.

The 22-run matrix was executed at 2f1a7b29024e10cc388a5b67e5fab29dfa74947d.
These two B4 runs were re-executed after the coverage/evidence commit
550c1d231b782bd35dbf1dcee2f4c3ccb0b7058f because that commit changes only the
coverage JSON and documentation, not a driving file. Every driving hash in the
B4 run records (controller, planner, matcher, config, world, model, criteria)
equals the corresponding 22-run record; hashes.json lists both sets.

## 7. Reproduction

    python examples/webots_demo/tools/make_b4_probe_config.py
    python examples/webots_demo/tools/prepare_exit_probe_worlds.py \
      --config examples/webots_demo/config/junction_exit_selection_b4_probe.json \
      --probe probe_G_B4_exit_straight_f1 \
      --manifest docs/issue49-evidence/20261106-b4-f1/probe-worlds/probe_worlds_manifest.json
    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario b4_f1_red_wait --run-id b4-f1-red-01 --output <dir> \
      --world examples/webots_demo/worlds/group2_exit_probe_probe_G_B4_exit_straight_f1.wbt \
      --criteria docs/issue49-evidence/20261106-b4-f1/b4_f1_criteria.json \
      --traffic-light-layout docs/issue49-evidence/20261106-b4-f1/probe-worlds/traffic_light_positions_probe_G_B4_exit_straight_f1.json \
      --exit-selection-config examples/webots_demo/config/junction_exit_selection_b4_probe.json \
      --capture-dir <capture> --capture-interval-s 0.5 --timeout-s 600

The green arrival scenario uses --scenario b4_f1_green_arrival.
