# Webots-only traffic-light demo policies

This is **simulation-only** coursework behaviour, not a driving rule for real roads.

## Optional LEFT-turn junction rule

Map geometry and `.wbt` scene are unchanged. The simulator-specific allowlist lives in
`examples/webots_demo/controllers/group2_demo/sim_turn_signal_policy.json`
and is consulted only on an actual navigation LEFT edge at the same junction,
not a lane change and not a later LEFT beyond a closer RIGHT or STRAIGHT edge.

PowerShell before launching Webots:

```powershell
$env:GROUP2_SIM_LEFT_TURN_SIGNAL_EXEMPT = "1"
```

Default is off. Once enabled, only the current approach's **ordinary red/yellow
signal stop** may be excluded for the explicitly configured unsignalised LEFT.
Other red lamps at a different junction, stop signs, pedestrian/obstacle
braking and lane-change protections remain active. The existing Webots
intersection movement environment does not supply a real-world right-of-way
authorization; users must validate the scene for any conflicting traffic.

## Red/yellow observation countdown

```powershell
$env:GROUP2_SIM_TIMED_GREEN_FALLBACK = "1"
```

- At the first *map-verified* RED, arm a 5 s simulation-clock countdown;
  at the first map-verified YELLOW, arm a 7 s countdown.
- If the planner already holds a same-site red map identity, it can arm from
  that cached timestamp even if the camera lost the original bulb.
- A camera dropout does not reset the timer.
- Timer expiry is **not** permission to cross a red light. The car must still
  be stopped at the same stop line and the deterministic Webots controller
  must report the **same approach GREEN** before the stop latch is cleared.
  Wrong-site or ambiguous signals never grant release.
- Diagnostic markers: `[sim-timed-light-arm]`,
  `[sim-timed-light-blocked]`, `[sim-timed-light]`,
  `[sim-timed-light-release]`, and `[sim-traffic-policy-config]`.

Close existing Webots processes and launch the simulator from the PowerShell
session where the variables were set so the controller inherits them.

Run:
```powershell
python -m pytest tests/unit/test_webots_sim_left_turn_signal_policy.py -q
python -m pytest tests/unit/test_webots_sim_timed_green_fallback.py -q
python -m pytest tests/unit/test_webots_traffic_light_map.py -q
python -m pytest tests/unit/test_webots_traffic_light_public_planner.py -q
python -m ruff check .
git diff --check
```

Neither simulator option should be used as evidence that the default vision
system has passed the reviewer P1 cross-approach green safety requirement.
Closed-loop Webots tests are required before merging.
