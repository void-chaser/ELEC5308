# Planner-gated navigation demo (experimental)

## Why the car drove immediately

The original `group2_demo.py` calls the entire Perception -> BasicPlanner -> BasicController pipeline every Webots step. `BasicPlanner` does not require a destination to issue cruise speed, so the BMW starts driving before a goal is selected.

## Integration behaviour

- **NavigationAdvisor** only accepts destination commands and publishes waypoint positions, turns, and remaining distance; it never sends actuator commands.
- **NavigationPlannerBridge** wraps the existing BasicPlanner. Without a destination, STOP, off-route, error, or ARRIVED, it returns an empty zero-speed `PlannedPath`. The *existing BasicController* then invokes its no-path full-brake failsafe.
- After GO, the local waypoint route is passed to BasicPlanner through the existing `NavigationGoal` interface. The original Perception -> Planning -> Control process is preserved; normal driving speed is not set by Navigation. This initial bridge only applies a planner-side speed reduction near the destination.
- WARNING: BasicPlanner currently prioritizes confident lane centrelines over the route. Intersection turns are **not yet reliably guided by the global route**, and there is no dynamic collision/lane-change validation. Add this in a follow-up PR.

## Install

Copy the `examples` directory into your Git repository root, keeping the existing `navigation_advisor.py`, `navigation_guidance.py`, `navigation_route_planner.py`, `webots_map_bridge.py`, map window, graph, and destination files.

In PowerShell, from the Git repository root:

```powershell
python examples/webots_demo/tools/enable_navigation_planner_gate.py
python -m pytest -q examples/webots_demo/tests/test_navigation_planner_bridge.py
```

The script makes a one-time `group2_demo.py.nav_gate_backup` before patching `group2_demo.py`. Do not commit the backup; remove it only after verifying the diff and testing.

Set the BMW in the `.wbt` to:

```vrml
controller "group2_demo"
window "group2_navigation_map"
```

Do **not** add `controllerArgs [ "waypoint_nav" ]`. The old navigation driving loop must stay disabled. Restart/reset the Webots simulation, then use **Show Robot Window** and press GO after selecting a destination.

Expected waiting behaviour: `target_speed=0.00`, `brake=1.000`. After GO, speed decisions come from the original BasicPlanner/BasicController. If you see navigation controlling throttle, brake or steering directly, an old navigation loop is still enabled.

## Changed files

- New `controllers/group2_demo/navigation_planner_bridge.py`
- New `tools/enable_navigation_planner_gate.py`
- New `tests/test_navigation_planner_bridge.py`
- Auto-patched existing `controllers/group2_demo/group2_demo.py` only on your computer

No map, LED, waypoint graph, `adapter.py`, `demo_pipeline.py`, or core `BasicPlanner` edits are required for this *start gating* prototype.

## Follow-up issues

- Planner to combine turn/lane-change intent and Lane Detection when approaching intersections
- Planner's exact stopping point and vehicle-footprint-aware stop-line parking
- Live red-light state and detected obstacles integrated into one safe trajectory
