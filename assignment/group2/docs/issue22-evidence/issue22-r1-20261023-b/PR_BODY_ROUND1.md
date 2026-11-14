## Issue #22 — target-lane clearance validation, round 1 (phase B complete; Tier A pending)

Refs #22 #20 #31

### Status matrix summary

| Item | Status after this PR |
|---|---|
| W1 truth/fault channel | Implementation exists; healthy path has real evidence; fault path has never run in the city scene — Tier A |
| W2 actor ownership + gap signs (F/B) | Code + unit tests + offline geometry agree; B-direction real run pending Tier A |
| W3 moving rear actor + closing/TTC | **Fixed here**: v=12 m/s, trigger [30,31] m, 42 m start, F/left + new B/right; Tier A pending |
| W4 truth vs perception separation | Satisfied: `src/` has no Webots/Supervisor import and no truth tag |
| W5 fail-closed on missing/stale coverage | Mechanism satisfied; city-scene fault-path evidence pending Tier A |
| A1 five behaviours in real Webots | 2/5 have real evidence (clear lane, blocked front, F only); Tier A covers the rest |
| A2 gate decisions carry raw observation time | Mechanism + F-direction evidence; B-direction pending |
| A3 no authorization on synthetic/unverified evidence | Mechanism satisfied; Tier A runs will be re-scanned |

### Changes

1. `85195f9` **fix(webots): publish the measured actor velocity in the truth packet**
   `tick()` now only measures and logs; the packet is built from that same measured sample;
   `runtime.after_publish()` issues `setVelocity` after the emit loop. Previously the packet
   carried the 15.000 m/s command while physics measured about 14.70 m/s, so
   `_actor_motion_oracle` (1e-4 tolerance) rejected every sample after the first.
   Parked/stationary actors still never receive a command. 3 fake-Supervisor tests,
   including the negative control that restores the old order.
2. `43293ac` **test(issue22): make the dynamic-rear and adjacent cases physically reachable**
   - `dynamic_rear_ttc_F_left`: v 15→12 m/s, gap window [19.5,21]→[30,31] m, start 42 m;
     `dynamic_rear_ttc_B_right` added with the same parameters;
   - `adjacent_lane_actor_*`: parked 20 m behind the ego in the source lane, real bumper gap
     15.6225 m (ego rear overhang 0.8775 m + Prius front overhang 3.50 m);
   - budgets: deny {10 s, 120 s}, complete {60 s, 420 s}, fault {30 s, 240 s};
   - generator tests: TTC-window reachability, lane projection at least 2 m from both ends,
     real bumper gap, generated JSON equals the committed file.
3. `48e41be` **docs(issue22): apply the node-1 review corrections**
   R3 (#31 (C) is a wall-clock failure: 180.487 s > 180 s, `timed_out`, exit 1), R5 (real
   PROTO extents; corridor centre distance 26.2211 m), R6 (W5/A3 wording), R7 (baseline log
   UTF-8 without BOM, number→script→output index, four unreferenced one-off scripts removed).
4. This PR body.

### Tests

- `python .pytest-workaround/run_pytest.py -q -p no:cacheprovider` → **1076 passed**
  (baseline at `e3225bc`: 1069 passed; +7 = 3 truth-order + 4 generator/geometry)
- `python -m ruff check --no-cache .` → All checks passed
- Safety thresholds unchanged: 15 m gap, 3 s TTC, 0.15 s truth age, 12° heading
- `verifier`, `observation`, `gate`, `src/` unchanged

### Tier A (phase C, next round)

| # | case | result |
|---|---|---|
| 1 | `dynamic_rear_ttc_F_left` (fixed) | pending |
| 2 | `front_and_rear_far_F_left` | pending |
| 3 | `front_and_rear_far_B_right` | pending |
| 4 | `front_gap_below_15_B_right` | pending |
| 5 | `rear_gap_below_15_F_right` | pending |
| 6 | `dynamic_rear_ttc_B_right` (new) | pending |
| 7 | `remove_registered_actor_during_execution_B_left` | pending |
| 8 | `publisher_pause_before_edge_execution_F` | pending |
| 9 | `publisher_pause_during_execution_B_left` | pending |

### Evidence

- `docs/issue22-evidence/issue22-r1-20261023-a/` — `STATUS_MATRIX.md`, `ANALYSIS_A.md`,
  phase-A probes + captured outputs, `unsafe_authorization_scan.json` (24 runs, 0 unsafe).
- `docs/issue22-evidence/issue22-r1-20261023-b/` — `R1_BEFORE_AFTER.md`,
  `generator_geometry.json`, `r1_fake_scenario_table.json`, `full_pytest.log`,
  `full_pytest_exit.txt`, `commands.log`.

This PR stays draft until Tier A has run.
