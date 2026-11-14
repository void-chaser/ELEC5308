# Webots-only stopped traffic-light schedule fallback

This is an **opt-in, simulation-only** recovery mechanism for the Group 2 city demo. Do not use it for a real vehicle or to substantiate vision-only traffic-light performance.

## Enable

Set the following PowerShell variable **before launching Webots** (the controller inherits the parent environment):

```powershell
$env:GROUP2_SIM_TIMED_GREEN_FALLBACK = "1"
```

Close all existing Webots instances/controllers, then open `examples/webots_demo/worlds/group2_city_demo.wbt` or the opt-in `group2_city_fast_25ms.wbt`. Use the normal `navigation_guidance` controller arguments.

To turn the feature off, launch Webots after running:

```powershell
$env:GROUP2_SIM_TIMED_GREEN_FALLBACK = "0"
```

## Trigger

All of the following are required:

- The vehicle is already latched to the same map stop line (authenticated site ID or candidate ID).
- The vehicle is nearly stationary (at most 0.2 m/s) for at least 0.65 s.
- The ego is within 8 m of the stop line measured from the front bumper, and the existing red world anchor agrees within 3 m.
- Camera visibility is **not** a prerequisite: a stopped vehicle may still see a crossing signal or the wrong head. This opt-in feature uses the simulated controller schedule for an already latched, stopped ego vehicle.
- The Webots controller schedule, junction-specific phase offset, and simulation clock agree that the ego-facing approach is GREEN, it has been green for at least 0.3 s, and at least 2 s of GREEN remain.
- The current frame and mapped observations are fresh.

The signal coordinator uses a 14 s cycle: NS green 5 s, NS yellow 2 s, EW green 5 s, EW yellow 2 s. Junctions can have distinct offsets, read from `traffic_light_positions.json`. The fallback uses the same config and offsets, rather than starting a timer when the car stops. It does not preempt an upcoming green phase.

## Diagnostics

`[sim-timed-light]` prints the current stop condition and time until green.
`[sim-timed-light-release]` logs a fallback release.

Test with:

```powershell
python -m pytest tests/unit/test_webots_sim_timed_green_fallback.py -q
python -m pytest tests/unit/test_webots_traffic_light_map.py -q
python -m pytest tests/unit/test_webots_traffic_light_public_planner.py -q
python -m ruff check .
git diff --check
```

**Important:** A deterministic controller schedule is simulator knowledge. This fallback must not be used to claim camera-only autonomy or reviewer P1 cross-approach perception robustness. It can only be evaluated as a Webots-specific optional extension. Verify actual stop-line clearance, phase transitions, and vehicle motion in closed-loop runs before merging.
