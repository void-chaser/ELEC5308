# Issue #22 round 2 — phase A diagnosis (T1, T2, T3)

- Baseline: branch `fix/issue22-clearance-validation`, HEAD `8710244` (includes the archived node-3 review).
- No Webots run and no business-code change in this phase; scripts live beside this file.

## A1 — T2 root cause: the world never declares the removed PROTO as IMPORTABLE

### 1. Does `Node.exportString()` include the DEF?

Yes. `WbVrmlNodeUtilities::exportNodeToString()` writes the node with a `.wbt` writer
(https://github.com/cyberbotics/webots/blob/R2025a/src/webots/vrml/WbVrmlNodeUtilities.cpp#L480-L485).
`WbNode::write()` writes `writer << fullName()` (line 981), and `fullName()` returns
`\"DEF \" + mDefName + \" \" + modelName()` when a DEF exists (lines 352-357):
https://github.com/cyberbotics/webots/blob/R2025a/src/webots/vrml/WbNode.cpp#L352-L357 and #L981.
The reference manual says the string can be fed to the import functions to duplicate the node
(https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/supervisor.md#L695-L697).
So the exported `DEF GRID_PARKED_001 ToyotaPriusSimple { … }` string is not the problem.

### 2. What does `importMFNodeFromString` require?

For a Supervisor import, every PROTO in the string must be declared in the **IMPORTABLE EXTERNPROTO**
list, not merely as a normal `EXTERNPROTO`:

- `WbNodeOperations::importNode` lines 139-151 call
  `WbProtoManager::isImportableExternProtoDeclared(protoName)` for `mFromSupervisor`; on failure they log
  "In order to import the PROTO '%1', first it must be declared in the IMPORTABLE EXTERNPROTO list."
  and return `FAILURE`:
  https://github.com/cyberbotics/webots/blob/R2025a/src/webots/nodes/utils/WbNodeOperations.cpp#L139-L151
- `isImportableExternProtoDeclared` requires `isImportable()` (lines 902-909):
  https://github.com/cyberbotics/webots/blob/R2025a/src/webots/vrml/WbProtoManager.cpp#L902-L909
- The flag is set only for `IMPORTABLE EXTERNPROTO` declarations (WbProtoManager.cpp:83, 416); the R2022b
  migration guide says every PROTO spawned by a Supervisor must be declared that way:
  https://github.com/cyberbotics/webots/wiki/How-to-adapt-your-world-or-PROTO-to-Webots-R2022b

`group2_city_demo.wbt` declared `ToyotaPriusSimple` with a plain `EXTERNPROTO` (line 5), so
`importMFNodeFromString(-1, export)` fails with exactly that message, and the runtime ignored the failure
and still wrote `fault_recovered`. The re-imported node never appears, matching T2's evidence
(`missing_actor_ids=["GRID_PARKED_001"]`, 57 scene actors, no unregistered id).

### 3. Why did `webots_stdout/stderr.log` not show the error?

The runner redirects the **Webots process** streams into those files (`run_issue22_scenario.py:1279-1284`) and
passes Webots' own `--stdout --stderr` flags. Both files were empty, so the `WbLog::error` message did not reach the
captured streams (it is a GUI-console log in this batch configuration). The Python API makes it silent anyway:
`Field.importMFNodeFromString` calls `wb_supervisor_field_import_mf_node_from_string` and returns nothing
(`lib/controller/python/controller/field.py:232-233`). The only reliable Python-side signal is `getFromDef`
after the import.

### 4. Comparison with the paths that work

`insert_unregistered_vehicle` and the `physics_solid_*` setup import a **plain Solid** string built by
`_physics_solid_export` (`lane_change_scenario_runtime.py:58-70`); it contains `DEF … Solid { … }` and needs no
PROTO declaration. The removed actor is a PROTO instance (`ToyotaPriusSimple`), so it hits the
importable-EXTERNPROTO rule.

### Fix for B2

1. Declare `IMPORTABLE EXTERNPROTO` for `ToyotaPriusSimple` in the world (world SHA changes; matrix scene hash
   is regenerated).
2. Capture the original `exportString()`, translation and `getTypeName()` before removal; after the import verify
   `getFromDef` is not `None`, the type matches and the translation matches within 1e-6.
3. On any mismatch write `fault_recovery_failed` and call `simulationQuit(2)`; never write `fault_recovered`.
4. Apply the same check to the `insert_unregistered_vehicle` removal: after `remove()`, `getFromDef` must be `None`.

## A2 — T1 replay over the real round-1 F run

Script `replay_dynamic_trigger.py` (output `dynamic_trigger_replay.json`) replays the predicate over
`docs/issue22-evidence/issue22-r1-20261023-c/dynamic_rear_ttc_F_left/`:

| predicate | accepts inside gap [30,31] | first accept |
|---|---|---|
| legacy (0.5 s window only) | **0 / 10** | — |
| proposed (window + 1 period, oldest age >= window, gaps <= 2 periods) | **10 / 10** | t = **0.98 s**, gap **30.637 m**, oldest sample age 0.55 s |

The production `LaneChangeScenarioRuntime._actor_speed_stable` after B1 matches the proposed predicate on all
10 ticks (`production_accepts = 10`, `mismatches = []`).

Negative controls (all rejected by the proposed predicate): `speed_out_of_tolerance`, `two_samples`,
`hole_0.2s`, `oldest_age_0.30s`.

## A3 — T3 geometry and timeline

The new `publisher_pause_before_edge_execution_F` uses the deny geometry (`open_lane_F_left` template, ego 3 m
before the edge at y = −82.4571) with:

- request at **2.0 s**;
- `pause_publisher` from **1.8 s** for **0.6 s** (to 2.4 s);
- stop condition `completion_feedback_and_lane_stable`; limits `{60, 420}`.

Timeline (`pause_before_timeline.json`):

- last packet before the pause: **1.79 s**;
- first gate: **2.01 s**; packet age **0.22 s** > 0.15 s → `truth_snapshot_stale_or_future`;
- recovery at **2.40 s**; first packet after recovery **2.41 s**; first acceptance lower bound **2.41 s**;
- expected: deny from 2.01 s, accept ~2.41–2.45 s, then complete the lane change.

Verifier compatibility: `_fault_oracle` sets `requires_active_path = False` for a `simulation_time` start
condition, so it only requires started/recovered, the stale branch inside [1.8, 2.4], fresh packets after
recovery, and (trivially) path/resume; the total verdict for `outcome=recover` does not require the old
`faults_recovered_fresh_packets` stop condition. No verifier change is needed.

## Expected B commits

1. `fix(webots)`: stability window at motion cadence (T1) + unit tests.
2. `fix(webots)`: IMPORTABLE EXTERNPROTO + verified recovery (T2) + fake-Supervisor tests.
3. `test(issue22)`: rebuild the pre-execution pause case (T3) + generator tests + regenerated matrix.
