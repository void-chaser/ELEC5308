# Assignment 2 — simulator adapter coordinate update

This archive is a **drop-in overlay** for the **repository root** of
`26-S2-Assignment2-Group2`. Unzip it into that root and allow overwriting
of the four existing adapter/test files. The `navigation/` files are new.

## What changes

- CARLA `VehicleState`: negate CARLA world `y`, yaw and yaw-rate when converting
  to the right-handed, counterclockwise-positive core convention.
- CARLA steering: the original sign conversion remains unchanged (core left
  positive, CARLA steer right positive).
- highway-env steering: use core steering without a sign reversal; positive
  highway-env steering increases heading and turns left.
- Add simulator-independent `world_to_vehicle()` and `vehicle_to_world()`.
- Update unit tests to match the corrected coordinate and steering contracts.

No changes are made to the Webots Adapter, world files, demos, perception,
planner or controller. Existing `SimulatorAdapter` method signatures remain
unchanged. This is **not** an integrated map-navigation implementation.

## Test from project root

```powershell
python -m pytest tests/unit/test_carla_adapter.py tests/unit/test_highway_env_adapter.py tests/unit/test_navigation_coordinates.py -q
python -m pytest tests/unit/test_interface_contracts.py tests/unit/test_webots_adapter.py -q
python -m pytest -q
```

### Source version / caution

This overlay was built against the accessible fork's `main` state at commit
`347030354d8efa124e1bdd0d34f79a6e1638c8e8` (2026-09-23), **not** an
independently verified October upstream state. If your local copy contains
newer changes to `src/group2_autonomy/adapters/carla/adapter.py`,
`src/group2_autonomy/adapters/highway_env/adapter.py`, or their two tests,
compare before replacing rather than deleting teammates' changes.

Tests have been run with fake core types and fake simulator objects, not against
an actual CARLA, highway-env or Webots executable; validate each live simulator
before submitting a PR.

## Data contract

- Core position: right-handed XY, metres.
- Heading/yaw-rate: radians, positive counterclockwise.
- Local path: `(forward_m, lateral_m)`, positive lateral left.
- Steering: `[-1, 1]`, positive left.
- Throttle/brake: `[0, 1]`.

`world_to_vehicle()` operates on already-normalised *core world* points.
When you implement a CARLA Road Graph / Map Loader, convert its waypoint world
positions by `carla_position_to_core()` before passing them to navigation.
The same numerical coordinates in two different simulators do not mean the
same geographical or map-relative point.

Current stepping distinction remains: Webots driver is stepped by its demo,
CARLA needs an external world tick, and highway-env advances during
`apply_control`. A later runtime/lifecycle integration should standardise
that without changing the stable 3-method SimulatorAdapter contract.
