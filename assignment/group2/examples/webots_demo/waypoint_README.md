# Webots Waypoint Navigation Tools

This directory contains tools for generating, checking, and planning routes on the Group 2 Webots city map (`group2_city_demo.wbt`). The waypoint network is generated from Webots `Road` and `Crossroad` objects, so it can be regenerated after the world changes.

The waypoint tools provide an **offline navigation graph and an A* route-planning example**. They do not, by themselves, control the vehicle in Webots.

## Requirements

- Python 3.9 or later
- `matplotlib` for plotting (the waypoint generator and A* planner use only the Python standard library)

Run the following commands **from the repository root**:

```bash
python -m pip install matplotlib
```

## 1. Generate the waypoint map

Read the Webots world and generate a JSON graph containing lanes, lane directions, speed limits, road connections, and junction manoeuvres:

```bash
python examples/webots_demo/tools/generate_webots_waypoints.py examples/webots_demo/worlds/group2_city_demo.wbt -o examples/webots_demo/waypoints/group2_city_demo_waypoints.json
```

For denser sampling, for example:

```bash
python examples/webots_demo/tools/generate_webots_waypoints.py examples/webots_demo/worlds/group2_city_demo.wbt -o examples/webots_demo/waypoints/group2_city_demo_waypoints.json --spacing 3 --turn-spacing 2 --turn-speed 4.0
```

### Generator options

| Option | Default | Purpose |
| --- | --- | --- |
| `--spacing` | `5.0` | Distance between road waypoints, in metres. |
| `--turn-spacing` | `3.0` | Distance between sampled junction-turn waypoints, in metres. |
| `--traffic-side` | `right` | Lane-direction convention: `right` or `left`. |
| `--turn-speed` | `5.56` | Maximum planned speed through left/right turns, in m/s. |
| `--straight-junction-speed` | `8.33` | Maximum planned speed through junctions when travelling straight, in m/s. |
| `--turn-rules` | Not set | Optional JSON file overriding permitted junction movements. |
| `-o`, `--output` | World name + `_waypoints.json` | Output graph JSON path. |

The recommended `--spacing 3 --turn-spacing 2 --turn-speed 4.0` example is a **starting configuration**, not a validated vehicle-control setting. Smaller spacing produces more waypoints and a larger JSON file.

Road speed limits are read from `Road.speedLimit`. The junction speed values above are planning defaults, not necessarily legal speed limits. The map was originally generated using `--traffic-side right`; verify this against lane directions in the Webots world before changing it.

**Regenerate the JSON whenever the road geometry, lane count, junction connections, or speed limits change.** Generating the graph does not modify the `.wbt` world.

## 2. Plot and inspect the waypoint network

Plot the complete network:

```bash
python examples/webots_demo/tools/plot_waypoint_graph.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json --output waypoint_map.png
```

Zoom in on a junction (example: `J_0_0`):

```bash
python examples/webots_demo/tools/plot_waypoint_graph.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json --junction J_0_0 --radius 65 --output junction_map.png
```

| Option | Purpose |
| --- | --- |
| `--junction J_0_0` | Focus on a specific junction ID. |
| `--radius 65` | Map radius in metres around that junction. |
| `--route planned_route.json` | Overlay an A* route if one has been generated. |
| `--output filename.png` | Output image path. |

In the network view, blue lines represent lanes following a Road's waypoint direction; orange lines represent lanes travelling against it. Direction arrows appear in the junction view. Verify that waypoints follow lane centres and that headings match the intended travel direction.

## 3. Plan a route with A*

The planner reads the generated JSON and finds a connected route from a start waypoint to a destination waypoint. The route may contain normal lane-following edges, junction turns, and candidate lane changes.

Example: plan a right turn through `J_0_0` using known waypoint IDs:

```bash
python examples/webots_demo/tools/plan_waypoint_route.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json --start-id CUSTOM_R_0019:F0:00020 --goal-id CUSTOM_R_0063:B2:00010 -o planned_route.json
```

Alternatively, choose positions in Webots world coordinates (replace these example values with actual road positions):

```bash
python examples/webots_demo/tools/plan_waypoint_route.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json --start -80 0 --goal 0 -70 --start-heading 0 --goal-heading -90 -o planned_route.json
```

### Planner options

| Option | Purpose |
| --- | --- |
| `--start-id` / `--goal-id` | Exact waypoint IDs for the start and destination. |
| `--start X Y` / `--goal X Y` | Start and destination in Webots XY coordinates, in metres. |
| `--start-heading` / `--goal-heading` | Optional travel direction in degrees (`0` = east, `90` = north). |
| `-o`, `--output` | Path to the generated route JSON (default: `planned_route.json`). |

For coordinate-based planning, the planner snaps each position to a nearby compatible road waypoint. If a position is too far from the road or no connected route exists, planning may fail. Use a valid start/destination or an explicit waypoint ID in that case.

`planned_route.json` contains the start/goal waypoint IDs, the ordered route waypoints, the connecting edges, junction manoeuvres, and a rough travel-time estimate. The estimate is **not** a simulation of traffic or vehicle dynamics.

## 4. Plot the complete planned navigation route

Display the entire map with the chosen A* route highlighted:

```bash
python examples/webots_demo/tools/plot_navigation_route.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json planned_route.json --annotate-turns --output navigation_route.png
```

To zoom the image to the area around the planned route:

```bash
python examples/webots_demo/tools/plot_navigation_route.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json planned_route.json --crop --margin 40 --output navigation_route_crop.png
```

| Option | Purpose |
| --- | --- |
| `--annotate-turns` | Show junction manoeuvre labels (left/right/straight). |
| `--crop` | Zoom to the route area rather than the whole map. |
| `--margin 40` | Extra margin, in metres, when using `--crop`. |
| `--output filename.png` | Output image path. |

The overview uses a red line for the planned route, a green marker for the start, a blue marker for the destination, small arrows for travel direction, and black markers for junction transitions. This is a **visual check**, not evidence that the vehicle can follow the route safely.

## 5. Regenerate the map chain after a world edit

The five city assets form one chain, and every lane-change permission is derived from it:

```
group2_city_demo.wbt
  -> group2_city_demo.lane_change_policy.json   (source_world_sha256)
  -> group2_city_demo_waypoints.json            (lane_change_map, lane_boundaries)
  -> group2_city_navigation_waypoints.json      (lane_change_map, lane_boundaries)
  -> issue22_city_matrix.json                   (scene.world/policy/waypoint_graph sha256)
```

If you edit the world, regenerate the chain in this order and from the repository root:

```bash
# 1. world (stage 1 and stage 2) plus the lane-change policy
python examples/webots_demo/tools/generate_grid_roads.py

# 2. demo waypoint graph
python examples/webots_demo/tools/generate_webots_waypoints.py examples/webots_demo/worlds/group2_city_demo.wbt -o examples/webots_demo/waypoints/group2_city_demo_waypoints.json --spacing 3 --turn-spacing 2 --traffic-side left

# 3. navigation graph: merge the destination connectors of the previous navigation graph
python examples/webots_demo/tools/merge_navigation_destinations.py examples/webots_demo/waypoints/group2_city_demo_waypoints.json examples/webots_demo/waypoints/group2_city_navigation_waypoints.json -o examples/webots_demo/waypoints/group2_city_navigation_waypoints.json

# 4. issue #22 scenario matrix (rewritten in place from the current graph)
python examples/webots_demo/tools/generate_issue22_city_matrix.py

# 5. verify the whole chain, read-only
python examples/webots_demo/tools/check_lane_change_map.py

# 6. tests
python -m pytest examples/webots_demo/tests -q
```

Step 3 needs the previous navigation graph as its destination template, and step 4 reads the current matrix, so both regenerate in place rather than from nothing. On unchanged geometry both are fixed points: running them twice changes nothing.

### What is reproducible, and what is not

| Asset | Reproducible from the generator? |
| --- | --- |
| `group2_city_demo.lane_change_policy.json` | **Yes, byte for byte** (`json.dumps(indent=2)` + newline, converted to CRLF). |
| `group2_city_demo_waypoints.json` | **Yes, byte for byte** with the command in step 2. |
| `group2_city_navigation_waypoints.json` | **Yes, byte for byte** with the command in step 3. |
| `issue22_city_matrix.json` | **Yes**, as a fixed point of step 4 on the current assets. |
| `group2_city_demo.wbt` | **No.** Only the mesh layers are guaranteed identical. |

The world file differs from generator output in three ways: an extra blank line 2, `coulombFriction` written over several lines instead of `[ 8 ]`, and a different `Viewpoint` block (the committed world uses the `A-E / 1-5 road overview` viewpoint, the generator emits a first-person road view). The mesh `Shape` nodes themselves, `GRID_ASPHALT` through `GRID_CONCRETE_BOTTOM`, are identical, which is what `check_lane_change_map.py` verifies.

### Three things to know before saving the world

1. **Saving the world once in Webots changes its bytes and therefore its sha256.** Every lane-change permission then fails closed: the policy no longer matches the world, `validated_graph_map` returns `world_hash_mismatch`, and `graph_with_safe_lane_changes` keeps zero change edges. This is the designed behaviour, not a bug. Regenerate the chain (step 1 onwards) after any save you intend to keep.
2. **The world cannot currently be rebuilt byte-for-byte from the generator.** `check_lane_change_map.py` therefore compares the mesh layer, not the file. Do not "fix" a world by regenerating it and committing the result: that would change the Viewpoint and the formatting for no functional gain.
3. **The hashes depend on CRLF line endings** (`.gitattributes`). The generator writes with the platform newline, so on Windows it produces the committed CRLF bytes; regenerating on a platform that writes LF changes every hash in the chain and denies every lane change. Keep the line-ending policy as it is unless you regenerate and re-verify the entire chain.

### Open maintainer decisions (not implemented)

These two were identified while auditing the chain and are left to the maintainers:

- **Align the generator `Viewpoint` with the committed world.** This would shrink the world diff, but it would still not make the world byte-reproducible, so the mesh-layer comparison would stay necessary.
- **Hash the world after normalising to LF.** This would make the chain platform-independent instead of CRLF-dependent, but it changes the hash scheme, so every asset, both graphs and the matrix would have to be regenerated and every downstream hash re-verified in one change.

## Waypoint graph format

The generated `group2_city_demo_waypoints.json` contains:

| JSON key | Description |
| --- | --- |
| `roads` | Road geometry, junction references, lane counts, and speed limits. |
| `junctions` | Junction positions and linked roads. |
| `lanes` | Individual directed lanes with associated waypoint IDs and neighbouring lanes. |
| `waypoints` | Positions, headings, speed limits, waypoint types, and predecessor/successor information. |
| `edges` | Directed connections for following lanes, lane changes, and junction movements. |

A lane ID such as `CUSTOM_R_0019:F0` uses `F` for the Road's forward waypoint direction and `B` for the reverse direction. Lane index `0` is the rightmost lane in that travel direction.

Waypoint properties include `kind` (`straight` or `curve`), `type` (which can also describe junction turns), `heading_rad`, `speed_mps`, and `maneuver`. Connection types include `follow`, `change_left`, `change_right`, `left`, `right`, and `straight`.

## Junction turns and lane changes

The generator uses `Road.startJunction`, `Road.endJunction`, and `Crossroad.connectedRoadIDs` to identify connected roads.

- **Straight:** Connects corresponding lanes from an incoming road to an outgoing road.
- **Right turn:** Generates curved candidate paths from the rightmost incoming lane to multiple outgoing lanes where applicable.
- **Left turn:** By default connects the leftmost incoming lane to the leftmost outgoing lane.
- **U-turn:** Not generated by default.
- **Lane change:** Candidate directed links are provided between neighbouring lanes in the same travel direction.

Junction-turn waypoints are sampled along cubic Bézier curves. These routes are **geometric candidates**, not guaranteed legally permitted or collision-free paths. In particular, a candidate right turn into multiple exit lanes must still be checked against turn restrictions, road markings, traffic signals, and surrounding traffic.

To override an automatically generated junction movement, an optional rules JSON can be provided:

```json
{
  "rules": [
    {
      "junction": "J_0_0",
      "from_road": "CUSTOM_R_0019",
      "to_road": "CUSTOM_R_0063",
      "from_lane": 0,
      "to_lane": 3,
      "maneuver": "right",
      "allow": false
    }
  ]
}
```

Then run the generator with `--turn-rules examples/webots_demo/waypoints/turn_rules.json`. Rules can match only selected fields; the last matching rule takes precedence.

## Known limitations

- Only road networks represented using compatible Webots `Road`/`Crossroad` PROTO objects are parsed automatically. Custom roads drawn only with `Shape`/`IndexedFaceSet` are not handled as lanes.
- Parking spaces are not automatically converted into driving lanes.
- Parent transforms around nested Road nodes are not fully resolved.
- Nonzero `splineSubdivision` is rejected to avoid creating incorrect waypoint geometry.
- Lane-level turn permissions, solid road markings, obstacles, live traffic lights, and surrounding vehicles are **not** enforced by the offline graph.
- A* selects a path through candidate edges; it does **not** perform safe lane-change decisions, collision checking, smooth vehicle control, or live re-planning.
- The generated route is not currently wired into the team's running Webots Planner/Controller. Its control integration must be developed and tested separately.

## Recommended checks before navigation integration

1. Generate the graph without errors after each map edit.
2. Inspect lane centres and travel direction in the full waypoint map.
3. Inspect junction geometry and right/left/straight connections.
4. Test A* routes across several junctions and check any lane changes.
5. Compare the plotted route to the actual Webots road layout before enabling vehicle tracking.
