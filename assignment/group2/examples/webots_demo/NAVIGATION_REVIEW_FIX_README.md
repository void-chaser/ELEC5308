# Webots Navigation — Review Fixes (P1 / P2)

This patch is for the **merged local `main` after resolving the two Git merge conflicts**, NOT for the old standalone `waypoint_nav` mode. It does not replace `group2_demo.py`, the original `BasicPlanner`, `BasicController`, or the city world. It keeps the new A2 perception pipeline intact.

## Updated files

- `controllers/group2_demo/navigation_route_planner.py` — restrict initial waypoint snapping to **5 m** so an accepted initial position cannot immediately fail the guidance layer's 5 m `OFF_ROUTE` check. A farther position is now rejected at route creation with an explicit error. No automatic off-route recovery is claimed.
- `controllers/group2_demo/navigation_advisor.py` — when Robot Window sends GO/STOP, the already-present file request is marked consumed; STOP wins within the same UI message batch. Only a **new request ID** from the file command channel may be processed later. Writing `current_route.json` is best-effort; saving failures produce warnings while the valid in-memory route and Robot Window route remain available.
- `controllers/group2_demo/navigation_planner_bridge.py` — supports both Webots direct-controller and package imports (does not directly control vehicle actuators).
- `controllers/group2_demo/navigation_route_planner.py` and `navigation_advisor.py` — also support package imports and direct Webots script imports.
- `tests/test_navigation_review_regressions.py` — new focused tests for start snap, STOP precedence, optional route saving, package imports, and navigation instruction-only contracts.
- `tools/check_navigation_opt_in.py` — read-only validation that City Demo enables navigation and other Webots worlds still run the original Planner.

## Critical opt-in requirement — already integrated manually into your local merge

In `group2_demo.py`, keep the **latest upstream** `build_a2_perception(...)`, `PerceptionRecorder`, all recent processing and telemetry logic. Only add/use navigation when `controllerArgs ["navigation_guidance"]` is supplied:

```python
navigation_enabled = "navigation_guidance" in sys.argv[1:]
# After adapter = WebotsAdapter(driver):
navigation_advisor = NavigationAdvisor(driver) if navigation_enabled else None
# After planner = BasicPlanner(...):
navigation_planner = NavigationPlannerBridge(planner) if navigation_enabled else planner
# At each main-loop iteration (before run_autonomy_step):
if navigation_advisor is not None:
    state_for_nav = adapter.read_vehicle_state()
    navigation_planner.set_instruction(navigation_advisor.update(state_for_nav))
# Pass navigation_planner (which is the original planner when disabled)
# into run_autonomy_step(...).
```

Do **not** leave behind `navigation_planner = NavigationPlannerBridge(planner)` without a condition. This would break the old demos by making them wait for a destination.

In `worlds/group2_city_demo.wbt` only, the BMW should contain:

```vrml
controller "group2_demo"
controllerArgs [ "navigation_guidance" ]
window "group2_navigation_map"
```

The other test worlds must not opt in. Never restore `controllerArgs ["waypoint_nav"]` — that is the old independent driver loop.

## Usage

1. Extract this ZIP **at your project root**; merge the included `examples/` folder.
2. Verify existing local opt-in integration:

   ```powershell
   python examples/webots_demo/tools/check_navigation_opt_in.py
   ```

3. Run regression and prior navigation tests:

   ```powershell
   python -m pytest -q examples/webots_demo/tests/test_navigation_review_regressions.py examples/webots_demo/tests/test_navigation_guidance.py examples/webots_demo/tests/test_navigation_planner_bridge.py
   ```

4. Compile and run lint (install developer dependencies if required):

   ```powershell
   python -m compileall -q examples/webots_demo/controllers/group2_demo
   python -m ruff check examples/webots_demo/controllers/group2_demo/navigation_advisor.py examples/webots_demo/controllers/group2_demo/navigation_guidance.py examples/webots_demo/controllers/group2_demo/navigation_route_planner.py examples/webots_demo/controllers/group2_demo/navigation_planner_bridge.py examples/webots_demo/tests/test_navigation_review_regressions.py
   ```

5. Inspect changes and ensure no unrelated files were overwritten:

   ```powershell
   git diff --stat
   git diff --check
   git status
   ```

6. Test City Demo in Webots (WAIT -> GO -> valid route -> STOP), then test `group2_demo.wbt`, `test_speed_limits.wbt`, and `test_traffic_lights.wbt` for unchanged normal operation.

## Remaining limitations / follow-ups

- This is a *conservative* start snap: starting farther than 5 m from a compatible route waypoint is now rejected **before** A* starts. A guided rejoin/initialization state would be a separate feature. Your previously shown City Demo BMW start `(-301.68, -148.2)` is approximately 1.68 m from a compatible graph waypoint and passes an offline sample.
- The file-command channel's order is determined by **new request IDs**, not a global timestamp. Robot Window events override file commands already on disk; later truly new commands may still be processed. For a globally ordered two-client protocol, add an explicit sequence/timestamp and one common arbiter later.
- `BasicPlanner` still prioritizes high-confidence detected lane centrelines over optional NavigationGoal route points; *navigation-guided intersection turns are a separate Planning task*.
- No automatic off-route recovery, reliable dynamic obstacle avoidance or verified accurate stop-line parking.
- `Ruff` and actual Webots GUI execution still need to be run in the target repository. This release was locally validated with Python/pytest and an offline route; no Webots GUI available here.

## Git and PR

Your local merge commit is already the combination of upstream main + your backed-up navigation history. Do **not** reset or re-merge. Apply this patch, run checks, commit the fixes, then push `origin/main`. If the existing PR is still open it should update automatically; if it is closed, check whether it can be reopened.
