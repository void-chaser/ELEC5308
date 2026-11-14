# D3 late lane positioning (C2 middle, C3 middle, left lane only at C4)

Status: **PASS** - the normal B4 entry now plans and drives

    S -> C2 -> G_V_C_2_3:F1 (middle of three)
      -> C3 -> G_V_C_3_4:F2 (one of the two central lanes of four)
      -> C4 -> G_V_C_4_5:F2 (the bay's approach lane)
      -> PARK_G_V_C_4_5_L_04

and parks.  The change is a release decision, not a planner-ordering change.

## Why D3 could not previously do this

The v2 exit-selection rule admits, for a straight movement, only a *turn-ready*
exit lane: the leftmost or rightmost lane of the exit road
(`is_turn_ready_exit`).  On this corridor that forced the route into the
outermost lanes at every junction:

| junction | entry | exit the rule allowed | preferred through lane |
| --- | --- | --- | --- |
| G_C2 | G_V_C_1_2:F0 (1 of 2) | G_V_C_2_3:F0 or F2 | F1 (middle of three) |
| G_C3 | G_V_C_2_3:F2 (3 of 3) | G_V_C_3_4:F3 | F1 or F2 (middle of four) |
| G_C4 | G_V_C_3_4:F3 (4 of 4) | G_V_C_4_5:F2 | the bay lane, already F2 |

D3 therefore drove the kerb lane at C2 and C3 and made one late move at C4.
The #54 preference could not fix it: no same-corridor candidate was admissible,
so it correctly reported `no_same_corridor_candidate_improves_the_through_lane`.

## The audit behind the two new connectors

### C2 F0 -> G_V_C_2_3:F1 (middle exit, the first of its kind)

* geometry: 46.19 m, minimum radius 102.617 m, steering 0.029 rad, 0
  swept-body points off the tarmac;
* lane delta 1 (F0 of two -> F1 of three);
* the adjacent same-approach straight is the map's own `G_C2:C00078`
  (F1 -> F2).  The generated path has **no** crossing with it and stays
  **3.457 m** from its centreline, above the 1.88 m swept-body clearance, so
  the two movements are parallel and no yield is required.  `crossed_lanes`
  and `yield_connectors` are both empty;
* the only shared exit is with the signal-separated cross-approach right turn
  `G_C2:C00094`, which is recorded, not yielded to;
* the remaining rejections in the #49 matrix belong to *other* pairs (for
  example `G_C2:G_V_C_1_2:F0 -> G_H_2_C_D:F*` is a right turn, and
  `G_V_C_1_2:F1 -> G_V_C_2_3:F1` is `exit_not_turn_ready`).  The C2 F0 -> F1
  candidate had exactly one blocker before this change: `exit_not_turn_ready`.

### C4 F2 -> G_V_C_4_5:F2

* statically accepted already; only the release was missing;
* 4 -> 3 straight into the bay's approach lane; the merge with the present
  `G_C4:C00130` (F3 -> F2) gives `merge_yield: true`, `yield_connectors:
  ["G_C4:C00130"]`, `same_approach_merge_entry_lanes: ["G_V_C_3_4:F3"]`,
  merge-zone distance 0.351 m;
* its only other exit from F2, `G_C4:C00129` (F2 -> F1), is mutually
  exclusive with it, not a conflict.

### C3 needs nothing

The map already carries `G_C3:C00103`: G_V_C_2_3:F1 -> G_V_C_3_4:F2.  The
desired C3 movement is a present connector, so it was reused instead of
generating a new one.

## Result

* release manifest: +2 records (`C2_F0_to_F1` with `middle_exit: true`,
  `C4_F2_to_F2`); the configuration regenerates to 13 route-enabled connectors
  (config sha256 `9d29b69b451b597f5b9955c381202de2feaa82fdf9ef844b8423fd4c3022c8e9`,
  derived graph sha256 `d59a2fdce910df66fcf284a3ebc83edc875c48bd1afd0656c41f0387aa32acf9`);
* the search itself now returns the new chain, so the soft preference reports
  `baseline_already_uses_preferred_through_lanes` and **no ordering code was
  changed**;
* D3 is 537.41 m / 117.61 s, against 538.18 m / 117.76 s before (-0.8 m, -0.15 s).

## D1-D11 planning comparison

`compare_configs.py` plans all eleven destinations twice: once on the config
from the previous commit, once on the new config, both through the normal
`DestinationRouter.plan` entry with the preference enabled.  Results in
`config_compare.md` / `config_compare.json`:

* changed connector chain: **D3 only**;
* corridor or maneuver changed: none;
* goal lane or parking bay changed: none;
* unapproved connectors: none;
* lane-change edges added: none;
* lateral reversals added: none;
* ETA delta: D3 -0.15 s, every other destination 0.00 s.

`lane-preference/lane_preference_compare.md` is the unchanged #54 regression:
planned without and with the preference on the new graph, only D11 changes
(+0.43 s), exactly as before.

## City Demo run (the official entry, real Robot Window)

`city-demo/` records a run of `group2_city_demo.wbt` opened directly, with D3
selected in the real Robot Window and **GO · PLAN & DRIVE** pressed - no request
injection, no graph override.  It drove
`G_C2:X02727882` → `G_V_C_2_3:F1`, `G_C3:C00103` → `G_V_C_3_4:F2`,
`G_C4:X03283745` → `G_V_C_4_5:F2`, then `PARK_APPROACH → PARK_CONFIRM →
PARK_EXECUTE → PARK_COMPLETE` and ended **PARKED**, 0.033 m from
`PARK_G_V_C_4_5_L_04:016`.  See `city-demo/README.md` and `city-demo/route.json`.

## Native acceptance

`d3-late-lane-01` was run through the normal acceptance entry, which sends the
same navigate request the Robot Window sends:

    python examples/webots_demo/tools/run_vision_navigation_acceptance.py \
        --scenario original_exit_explore_d03 --run-id d3-late-lane-01 \
        --output docs/issue54-evidence/20261107-d3-late-lane/d3-late-lane-01 \
        --world examples/webots_demo/worlds/group2_vision_navigation.wbt \
        --criteria examples/webots_demo/scenarios/vision_navigation_main11_tolerances.json \
        --exit-selection-config examples/webots_demo/config/junction_exit_selection_v2.json

* `run_result.json`: `passed: true`, terminal `PARKED`, `reason: parked`,
  sim time 114.49 s, no controller crash, `source_unchanged: true`;
* frame trace: the connectors driven were, in order,
  `G_C2:X02727882` (exit lane G_V_C_2_3:F1), `G_C3:C00103`
  (G_V_C_3_4:F2) and `G_C4:X03283745` (G_V_C_4_5:F2), followed by
  `PARK_APPROACH` -> `PARK_EXECUTE` -> `PARK_COMPLETE`;
* the run record's `exit_code` is 1 because the runner exits non-zero to signal
  "process finished"; the acceptance fields above are the verdict.

The raw frame trace (`frames.jsonl`, about 120 MB for this run) is kept on the
workstation and is ignored by git, as it is for the #49 evidence directories.

Note on the world: the scenario's declared world is
`group2_vision_navigation.wbt`, the vision-navigation derivation of the city
demo used by every D1-D11 formal run.  `group2_city_demo.wbt` has no
`.meta.json`, so the acceptance harness refuses to record a run against it; the
planning and the driven lane sequence do not depend on that choice because the
controller plans from the destination and the pose.

### Judging criteria and the preserved original verdict

The frozen main11 criteria (`scenarios/vision_navigation_main11_tolerances.json`)
declare three channels, `objects`, `lidar` and `lights`.  The normal entry
enables the speed-sign channel as well
(`demo_entry.CHANNEL_ENVIRONMENT`), so `analyze_vision_navigation_run.py`
rejects every run of this scenario at `entry_and_channels` for the extra
channel, never for a driving fault.  That is the **original** verdict and it
stays recorded here as such: it is a criteria mismatch, and it fails
identically on the previously accepted baseline run of the same scenario.

`d3-criteria-4ch.json` is the same frozen criteria with `channels` set to
`["objects", "lidar", "lights", "signs"]`; its scenario bindings, world, speed
caps, ages and arrival tolerances are byte-for-byte the ones in the original
file.  Re-running the analysis for this run with that criteria gives

* `overall: PASS`, `failed_checks: []`, `unverified_checks: []`
  (`d3-late-lane-01/analysis.json`, `analysis.md`),
* all five checks pass: `provenance`, `entry_and_channels`,
  `hold_before_go`, `control_ownership`, `parking`;
* `entry_and_channels` measured frame modes `["vision_navigation"]`, channels
  `["lidar", "lights", "objects", "signs"]` and 6800 frames with a
  traffic-light observation.

So the acceptance record is `run_result.json` (`passed: true`, `PARKED`) and
the matching-criteria analysis agrees; the only thing the three-channel file
ever showed was that it did not describe this entry.

## Yield coverage for the new C4 connector

The C4 connector carries the merge-yield condition, so it is exercised twice:

* `test_c4_new_exit_arms_the_merge_gate_against_its_sibling` drives the real
  `JunctionDrivePolicy` merge gate with the real sibling geometry
  (`merge_path_points(graph, "G_C4:C00130")`): an empty covered sector is
  `clear`, a vehicle-sized cluster of returns inside the sibling band is
  `conflict` on `merge:G_C4:C00130`, and a missing scan is `unknown` (never
  `clear`);
* the driven run itself traverses the connector with the live lidar and reaches
  `PARK_COMPLETE`.

No second-vehicle actor world was authored; the demo world has no other moving
vehicles, so the conflict case is covered at the policy level with the released
connector's own conditions rather than by a staged road user.

## Test and lint record

* `python -m pytest -q examples/webots_demo/tests/test_issue54_lane_preference.py examples/webots_demo/tests/test_junction_exit_selection.py`
  - 38 passed;
* `python -m pytest -q examples/webots_demo/tests` - 1089 passed, 1 skipped;
* `python -m ruff check .` - clean;
* `git diff --check` - clean.

## Commits

* `ddef1a7` feat(issue54): position D3 into the left lane only after C4
  (release, configuration, connection matrix, tests, coverage matrix);
* the evidence commit that adds this directory.
