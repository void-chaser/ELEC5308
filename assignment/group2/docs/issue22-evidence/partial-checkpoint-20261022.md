# Issue #22 partial checkpoint (2026-10-22)

This checkpoint preserves a reviewable subset of the existing dirty workspace. It does not complete or close Issue #22. Much of the implementation and historical evidence predates this checkpoint; the commit records it without attributing all of it to this work session.

## Scope captured

- The Webots Supervisor truth publisher inventories supported city vehicles through bounded, explicit scene-container traversal, compares the live inventory with the declared registry, and emits timestamped actor poses/velocities with session and sequence metadata and fail-closed coverage state.
- The accompanying Supervisor-shaped inventory tests cover PROTO inheritance, nested containers, duplicate nodes, missing DEFs, unsupported vehicle-like nodes, and coverage reconciliation.
- This is simulation-only world truth. It is not reusable camera/LiDAR road perception.

## Status by evidence class

- **Implemented in this checkpoint:** publisher snapshot and live actor-inventory logic, with its focused tests.
- **Tested:** `python -m pytest examples/webots_demo/tests/test_lane_change_scene_inventory.py -q` (result recorded at commit time).
- **Real city verified:** S1 publisher/Receiver sub-metric only: 1,076 publisher packets and 875 correlated observations across 8.74 simulation seconds, with packet age about 0.01 s, in `runs/city-after-startup-fixes-full-20261022-a`. The overall run timed out and is FAIL; this is not an overall PASS.
- **Still required for original Issue #22 acceptance:** validate F/B actor attribution and gap signs in a real scene; real clear-lane authorization with independent gap measurement; physically moving registered rear actor with velocity/position-derivative agreement, `gap > 15 m`, positive closing speed, `TTC < 3 s`, and final rear-TTC denial; real blocked-front and coverage/packet failure branches (missing actor, stale/missing packet, incomplete/conflicting coverage), including expiry and recovery. Existing open-lane and dynamic-rear attempts either stopped on a later safety issue or exited before controller handshakes. No unmeasured scenario is counted as passed.
- **Not part of this checkpoint's acceptance:** complete physical lane-change execution. The observed stop at about 15 s with `vehicle_or_lane_direction_incompatible` and fresh coverage is retained as a follow-up for parent task #20 / lane-change execution integration. Revisit it within #22 only if evidence shows it compromises clearance, lane attribution, or gate trust.

## Evidence references and limits

- `runs/city-after-startup-fixes-full-20261022-a/`: communication sub-metric described above; full run timed out.
- `runs/city-lane-completion-long-20261022-a/`: reached 25.74 simulation seconds; lane change accepted at 10.03 s but later stopped. Not a completed maneuver and not a clearance acceptance pass.
- `runs/c1-open-lane-after-gate-reset-20261022-a/` and `runs/c2-dynamic-rear-ttc-20261022-a/`: Webots exited with `0xC0000022` in about 0.066 s before controller handshakes; runtime evidence is NOT RUN.
- `runs/round6-targeted-regressions-20261022-a/`: two-file regression run, 56 passed. This is not a rerun of the historical 172-test set or a city behavior result.

## Reproduction

Run the focused publisher inventory test from the repository root:

```powershell
python -m pytest examples/webots_demo/tests/test_lane_change_scene_inventory.py -q
```

The raw city run directories remain local for inspection. No ZIPs, model weights, Webots cache, pytest temporary directories, or machine-specific `runtime.ini` files are included in this checkpoint. The acceptance report and machine summary must continue to state that Issue #22 is not ready to close until the remaining original-scope real clearance and failure-coverage cases are evidenced.

AI-assisted contribution: Yes. The implementation was reviewed and the focused check was run; the contributor remains responsible for the submitted changes.
