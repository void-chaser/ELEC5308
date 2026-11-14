# Navigation-to-Planner interface (instruction only)

This replaces the *concept* of `navigation_fusion.py`: navigation NEVER modifies the final `ControlCommand`, never drives the vehicle and never overrides speed or brake. **Do not run `enable_fused_navigation.py` from the previous experimental ZIP.**

## Supplied source files

- `controllers/group2_demo/navigation_guidance.py`: read-only `NavigationInstruction` and world→vehicle coordinates. No simulator APIs.
- `controllers/group2_demo/navigation_advisor.py`: existing Webots Robot Window + A* destination selection + emits `NavigationInstruction` every control step. No actuator APIs; does not call `driver.step()`.
- `controllers/group2_demo/navigation_route_planner.py`: A* helper extracted from old runtime; no vehicle control imports.
- `tests/test_navigation_guidance.py`: synthetic coordinate/frame check.

These files are **not yet installed into the running demo**, because integrating all metadata requires a change in the existing core Planner contract. This package deliberately does not change `BasicPlanner`, the BMW adapter or `.wbt`.

## Required planner integration

The repository currently defines `NavigationGoal(position=None, waypoints=())`, with local waypoints `(forward_m, left_m)`. `BasicPlanner.plan(state, perception, goal)` already accepts it, and `demo_pipeline.run_autonomy_step` already has a `goal` argument. Navigation can convert to this existing type via `instruction.to_navigation_goal()`.

However, **BasicPlanner currently ignores navigation waypoints when confident Lane Detection is available** (`_select_base_path` prefers detected lane centrelines). This must be changed *in the Planner*, not by blending final steering commands.

Suggested *conceptual* integrated loop (adapt actual source before enabling):

```python
while driver.step() != -1:
    state = adapter.read_vehicle_state()
    instruction = navigation_advisor.update(state)
    frame = adapter.read_frame()
    perception_result = perception.process(frame)
    # Change BasicPlanner to accept instruction and decide using the lane data.
    planned_path = planner.plan(state, perception_result, instruction)
    command = controller.compute(state, planned_path)
    adapter.apply_control(command)  # ONLY one place sends actuator commands
```

Do NOT pass a `NavigationInstruction` directly to **unmodified** `BasicPlanner.plan`: its current `goal` argument is typed as `NavigationGoal`, and it accesses `goal.position` / `goal.waypoints`. For compatibility, `goal=instruction.to_navigation_goal()` works but does **not** yet deliver proper navigation behavior in confident lanes or make the car stop when waiting/arriving.

### Contract to add to Planner (next PR / issue)

1. Accept `navigation_instruction: NavigationInstruction | None` (prefer in a shared core type module to avoid dependency on Webots examples).
2. Consume `local_path_m` and target `(forward_m, left_m)` along with `LaneResult.centreline` in one local trajectory decision. Prefer the lane centre on clear straight segments; use valid route geometry around scheduled turns/changes. Planner controls all steering *indirectly* through `PlannedPath`.
3. Planner decides `target_speed_mps` from perception and lane geometry, never by a speed command from navigation. Near final destination, it uses `distance_to_destination_m` and `destination_stop_required` to decelerate and stop in the designated box.
4. Treat `WAITING_FOR_DESTINATION`, `STOP_REQUESTED`, `OFF_ROUTE`, `ERROR`, `ARRIVED` as Planner-owned stop states. No navigation-to-Adapter actuation.
5. Keep `BasicController.compute(state, planned_path)` and `adapter.apply_control(command)` as the **only** final motor command path.

## Test

From repository root:

```powershell
python -m unittest discover -s examples/webots_demo/tests -p "test_navigation_guidance.py"
```

### Limitations

- The local geometry and maneuver calculation can be tested offline; the actual Webots Planner integration, safe intersection turning, collision avoidance and final-stop tolerance remain unverified.
- A* route generation lives in `navigation_route_planner.py`. Do not enable or call the old `navigation_runtime.run_navigation()`; it contains a separate actuation loop.
- `navigation_advisor.py` uses the Webots map bridge and writes planned routes. It does not repeatedly write `navigation_pose.json` (avoids the previous Windows rename error).
