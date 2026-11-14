# Normal entry: B4 F1 integration and dynamic road limits

Status:

* the accepted B4 F1 secondary head is part of the **normal demo world** and is
  driven, matched and observed through the real controller and camera: **done**;
* the normal entry builds the real speed-sign channel, the confirmed road limit
  is a real recognition result, and it changes the planner's road-limit state:
  **done**;
* the recognised limit changing the **final target / actual speed**: **not
  achieved**. The vehicle's usable visual stopping length (15-19 m) permits at
  most 5.9-6.6 m/s, below the lowest supported sign limit (30 km/h = 8.33 m/s).
  The per-cycle trace names `vision_safety_cap` as the binding rule. This is
  reported, not hidden, and no safety threshold was relaxed to change it.

## 1. What changed

| item | value |
| --- | --- |
| normal world | `examples/webots_demo/worlds/group2_vision_navigation_b4.wbt` |
| world sha256 | `fb883c50bc45397aaa135982d7643d116435271c34e79f0a8b5341b07d64a084` |
| base world | `examples/webots_demo/worlds/group2_road_only_test.wbt` (unchanged) |
| head declaration | `examples/webots_demo/config/vision_navigation_signal_heads.json` |
| matcher layout | `examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions_vision_navigation.json` |
| layout sha256 | `50cfe6afe051d11f05b12bd4e7e660b90bdde47dfb91305ff69cf22ad08854bd` |
| layout inventory | 55 physical heads on 36 logical signals (production: 54 / 36) |
| production layout | `traffic_light_positions.json` unchanged (one TL_B4_W head) |
| old normal world | `group2_vision_navigation.wbt` unchanged, hash chain retained |

The derived world inserts exactly one node: a copy of
`DEF GRID_SIGNAL_TL_B4_W` at `(-172.038, 150.0, 0.158)`, node name
`traffic_light_TL_B4_W(1)`, with the same three LED names. Webots resolves the
copy as its own Solid; the city coordinator maps the suffixed device name back
to the configured LED (`canonical_led_name`), so one phase value drives both
heads. The matcher layout lists `TL_B4_W` as one site with a primary and a
secondary head. There is no second logical signal, schedule or timing source.

The B4 runs use a **pose variant of the formal world**
(`group2_exit_probe_probe_G_B4_exit_straight_f1.wbt`, sha256
`9a9f25605a4412a50488718d3a0d0cb44232e024d7465ba2ce7d1fe08a4630a6`): its meta
declares `group2_vision_navigation_b4.wbt` as the base world and changes only
the ego translation/rotation. The matcher layout is the normal world's.

## 2. B4 F1 in the formal world, two arrival phases

Both runs use the normal entry (objects + LiDAR + lights + signs, dynamic speed
profile), the production signal schedule, the real matcher and the normal
planner. No timed green, fixed green, direction exemption or map-truth colour.

| run | phase | first mapped red | line stop | green release | final |
| --- | --- | --- | --- | --- | --- |
| b4-formal-red-01 | red arrival | TL_B4_W and TL_B4_W(1), id 1010, 26.02 m, conf 0.767 / 0.649 | 22.54-27.52 s (4.98 s), x = -188.92, 496 red-latched frames, 2.82 m before the line | 27.50 s, `map_verified_same_signal_green`, id 1010, target 5.0 m/s | ARRIVED, x = -105.881, 49.29 s |
| b4-formal-green-01 | rolling green arrival | TL_B4_W and TL_B4_W(1), id 1010, 26.02 m | none (released while rolling at 0.5 m/s, x = -189.035) | 13.50 s, `map_verified_same_signal_green`, id 1010, target 5.0 m/s | ARRIVED, x = -105.881, 34.6 s |

At the red stop the new far-side head is the only signal in view:

![B4 F1 red stop](b4-formal-red-01/red_stop.jpg)

The rolling release frame:

![B4 F1 green release](b4-formal-red-01/green_release.jpg)

Details are in `b4-formal-red-01/b4_evidence.json` and
`b4-formal-green-01/b4_evidence.json`.

## 3. Speed-sign chain

`speed-north-01` (phase A) and `speed-north-02` (phase B) drive
`EXIT_G_V_C_4_5` from the fixed start. The real detector and GTSRB classifier
produced 50, 60 and 80 observations; the association step kept only those whose
range/bearing placed them in the route lane; the planner kept and updated the
confirmed limit.

| quantity | speed-north-01 | speed-north-02 |
| --- | --- | --- |
| confirmed limits, in order | 60, 50, then the 60/80 alternation | 60, 50, then the 60/80 alternation |
| observations | 50, 60, 80 | 50, 60, 80 |
| association on_current_lane / rejected | 2583 / 5117 | see `speed-north-02/speed_summary.json` |
| max planner target | 6.601 m/s | 6.587 m/s |
| max actual speed | 6.437 m/s (23 km/h) | 6.418 m/s (23 km/h) |
| time above 5 m/s | 47.17 s | 49.24 s |
| frames above the confirmed limit | 0 | 0 |
| final state | PARKED | PARKED |

The limit state now also *raises* on a confirmed higher sign: the 0.5 s raise
confirmation was previously reset by every reused camera frame (100 Hz control
loop, 10 Hz camera), so no raise could ever complete. That is fixed and unit
tested (`test_reused_frames_between_camera_frames_do_not_cancel_a_raise`).

The classifier flips between 60 and 80 on the same sign over seconds
(`limit_changes` in the summaries). This is a model-accuracy limitation, not a
planner oscillation: the target never follows those changes because the visual
cap binds.

## 4. Why the limit does not change the final speed

Every cycle records the confirmed limit and the target. On the open road the
confirmed limit is 13.889 m/s (50 km/h) while the final target is 5.9-6.6 m/s:

* usable visual length from the lane model: **15.3-18.5 m** (median 15.3 m);
* accepted stopping envelope: 1.5 m/s², 0.3 s delay, 2.0 m margin → **5.9-6.6 m/s**;
* lowest supported sign limit: 30 km/h = **8.33 m/s**.

A 50 km/h stop needs about 55-65 m of verified forward view; the camera/lane
model gives 25 m. Raising the envelope would be an unverified safety change and
would still not reach 50/60 km/h; reaching them needs a longer perception range
(camera/model work), which is outside this round.

Per-cycle binding reasons (speed-north-01): `junction_action` 5964,
`vision_safety_cap` 5233, `red_light_wait` 1620, `traffic_signal` 829,
`stopped` 753. The telemetry panel shows the confirmed limit, the current speed
and that reason.

## 5. Regression at the new world and speed profile

The B4, speed and STOP runs below bind candidate
`ab5552f67528e05833c2747bd731c31596c35efc`. The 22-run matrix was executed
slightly earlier at `1f203e20a810a7835c9a69d14ceab419dd680332`: the only
differences between that commit and the final candidate are the planner's
`getattr(perception, "is_fresh", True)` default (identical for every real
PerceptionResult) and the acceptance monitor's STOP verdict. Driving-file
hashes are in `hashes.json`; no run is relabelled.

22-run matrix (D1-D11 x two light phases), candidate
`1f203e20a810a7835c9a69d14ceab419dd680332`:

* 21 / 22 reached PARKED on the first attempt;
* `main11-dyn-d08-p1` failed with `merge_wait_timeout` at G_C2 (the merge gate
  held for 8 s on a LiDAR return in the sibling lane, then performed its bounded
  failure stop). This is a recorded failure, not relaxed;
* the same scenario was retried at candidate
  `bbeca32b65d4edb2dd551af0ea31d6ecafeaafd0` (the only change between the two
  candidates is the acceptance monitor's STOP verdict; every driving file hash
  is identical) and reached PARKED at 140.6 s
  (`main11-dyn-d08-p1-retry`).

All 22 first-attempt runs and the retry report `source_unchanged: true`, the
same candidate per set, and a distinct light phase in every p1/p2 pair.
The matrix analyzer's `all_22_*` flags therefore remain **false** for the
first-attempt set; the retry is evidence of a transient merge-gate hold, not a
silent pass.

STOP regression (`stop-speed-01`): STOP accepted at 24.27 s, late GO rejected
with `restart_requires_reset` at 26.36 s, verdict
"STOP latched and late GO refused" at 28.8 s, speed 0.

## 6. What is not claimed

* A recognised 50/60/80 sign does **not** raise the final target on this
  vehicle; the visual stopping envelope is lower than every supported limit.
* The speed-sign classifier is not stable between 60 and 80 on the same sign.
* The Robot Window was not re-driven this round; the web bridge and window code
  are unchanged, and the only UI-facing change is the two telemetry rows
  (confirmed road limit, binding reason). The 20261106 UI evidence still applies.
* No timed green, fixed green, direction exemption, map-truth colour or map
  speed value is used anywhere in this chain.

## 7. Reproduction

    python examples/webots_demo/tools/derive_vision_navigation_world.py
    python examples/webots_demo/tools/prepare_exit_probe_worlds.py \
      --config examples/webots_demo/config/junction_exit_selection_b4_probe.json \
      --probe probe_G_B4_exit_straight_f1 \
      --manifest docs/issue49-evidence/20261107-normal-speed/probe-worlds/probe_worlds_manifest.json \
      --layout-dir docs/issue49-evidence/20261107-normal-speed/probe-worlds
    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario b4_f1_red_wait --run-id b4-formal-red-01 --output <dir> \
      --world examples/webots_demo/worlds/group2_exit_probe_probe_G_B4_exit_straight_f1.wbt \
      --criteria docs/issue49-evidence/20261107-normal-speed/b4_f1_criteria.json \
      --traffic-light-layout examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions_vision_navigation.json \
      --exit-selection-config examples/webots_demo/config/junction_exit_selection_b4_probe.json \
      --capture-dir <dir>/frames --capture-interval-s 0.5
    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
      --scenario parking_speed_north --run-id speed-north-01 --output <dir> \
      --world examples/webots_demo/worlds/group2_vision_navigation_b4.wbt \
      --criteria examples/webots_demo/scenarios/vision_navigation_dynamic_speed.json
    python examples/webots_demo/tools/analyze_speed_limit_run.py <dir>
