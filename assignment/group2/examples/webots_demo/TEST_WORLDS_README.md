# Webots functional test worlds

Place these worlds directly in `examples/webots_demo/worlds/` (NOT `worlds/tests/`).
Webots expects the sibling `controllers/` folder relative to `worlds/`.

## Included worlds

| World | What it tests | Controller(s) |
| --- | --- | --- |
| `worlds/test_traffic_lights.wbt` | A four-way junction with red/yellow/green signals | Ego BMW: `group2_demo`; signals: `city_traffic_lights` |
| `worlds/test_speed_limits.wbt` | A seven-stage straight road with 30, 50, 60, 80, 60, 50, 30 km/h painted road markings | Ego BMW: `group2_demo` |

The extracted B3 test world uses `city_traffic_lights`, sharing its timing configuration
with the formal city world. A separate `test_traffic_lights` controller exists for
older test layouts, but it is not wired to this extracted B3 world.
The formal driving world `worlds/group2_city_demo.wbt` is not changed.

## Installation

1. Extract this ZIP **into the Assignment 2 repository root** (the directory containing `pyproject.toml`).
2. Merge the `examples/` folder; do not delete existing `controllers/group2_demo/`.
3. Open one of the two worlds above with Webots R2025a.
4. Check Webots **Tools > Preferences > General > Python command** points to the Python interpreter used to install the project and ML dependencies.
5. Reset and Run. `group2_demo` requires its existing Group 2 camera, perception models, and Python dependencies.

Both BMW ego vehicles start with `controller "group2_demo"` so functional vehicle tests can be run immediately **if** that existing controller is correctly installed.
For a signals-only visual check, change the traffic-test BMW to `controller "<none>"` in Webots; the `test_traffic_lights` Robot will still cycle independently.

The signal phases are **5 s green, 2 s yellow, 7 s red** per incoming axis,
without an all-red interval, for a 14 s cycle. Both axes remain mutually
exclusive: exactly 5 s red per axis cannot coexist with a 5 s green and
2 s yellow perpendicular phase without conflicting green/yellow traffic.
The extracted test world shares the
`controllers/city_traffic_lights/traffic_light_config.json` configuration;
the separate legacy test controller has the same 5/2/7 settings.

In the Webots demo, an opt-in elevated-lamp estimator projects the illuminated
bulb using its measured height (red 4.978 m, yellow 4.408 m, green 3.838 m)
and calibrated camera pose. It places a virtual stop reference 8 m before the
pole; the planner additionally keeps 1 m of bumper clearance from that
reference. This targets a stop before the B3 zebra crossings (their near
edges are 5.6 to 7.56 m before the poles). If the lamp is not confirmed or
its projection is invalid, it does not invent a stop distance. Live Webots
validation remains necessary to check YOLO detection range and deceleration.

Speed-stage metadata for evaluation is in `test_data/speed_limit_stages.json` (not required by Webots).
The four speed-decal PNGs match those used by the formal city world; their content is identical. No formal-city controller files are overwritten.

## Important limitations

- These worlds provide test **stimuli**. Actual traffic-light recognition, stopping, and speed-limit compliance depend on the team perception/planning/controller implementation, not just on the map.
- The printed road-speed limits and `Road.speedLimit` are reference data, not automatically forwarded into the perception pipeline.
- Files have been statically checked but **not executed inside Webots** here.
- If an earlier `worlds/tests/` or `worlds/controllers/` compatibility workaround was installed, remove only those old test-specific copies after checking the new root-level worlds. Do not delete `controllers/group2_demo/` or `controllers/city_traffic_lights/`.

### City traffic-light route and stop-line association

Navigation-enabled Webots city/test runs bind camera-confirmed traffic-light
colours to the **map head facing the ego's incoming road direction**, using
world pole coordinates, the measured roof-camera pose, and its image bbox.
An unmatched or ambiguous light (including a perpendicular road's RED or GREEN)
cannot create a red stop or release one. Confirmed same-map-site GREEN keeps a
stable signal ID across temporary YOLO tracking losses. No colour is fabricated
from the map or controller clock.

The city's authored markings (in `generate_grid_roads.py`) place the zebra
from 25.70 to 29.60 m outward from the junction centre, and the painted stop
stripe from 31.90 to 32.42 m. Traffic-condition distance is now measured to
the stripe's **outer edge** at 32.42 m, projected along the inbound driving
heading. The planner independently subtracts the BMW front overhang and
reserves a configurable buffer (3 m in the current Webots demo), so the car aims to stop with its front
before the painted stop line and before the zebra. Signal poles are *not*
reliable stopping references; the old pole-minus-8m geometry is retained only
for non-navigation demo variants.

Map data lives in `controllers/city_traffic_lights/traffic_light_positions.json`
and is valid for the committed city layout. A logical inbound approach is one
row with a stable `name_prefix` and map ID; its `position` is the primary
physical head and its `heads` array records every physical head (including
duplicated Webots nodes such as `TL_D2_W(1)`). The matcher projects each head
independently and binds all of them to the same logical signal. Do not append a
copied head as a new `signals` row: that would renumber the following IDs and
the city signal controller rejects duplicate configured LED names.

The checked-in layout is derived from the committed world. After a world-only
signal edit, regenerate and check it with:

```text
python examples/webots_demo/tools/extract_traffic_light_layout.py
python examples/webots_demo/tools/extract_traffic_light_layout.py --write
```

Do not reuse these associations on different world geometry without updating
the positions and road markings. Camera classification and Webots road-test
validation remain necessary.
