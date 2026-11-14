# Issue #31 — Phase 0: verification of the items the issue treats as settled

Read-only phase. No source file was modified to produce this document.
Branch at the time of the run: `fix/issue31-range-channel-followups`, cut from
`upstream/main` = `5a901d1` (see §0).

Interpreter: `C:\\Users\\ziyan\\miniconda3\\envs\\elec5308\\python.exe` (Python 3.12.14),
`PYTHONPATH=src`, run from the repository root.

## 0. Baseline note (deviation from the task text)

The task states the baseline is `upstream/main` = `1be8e2e` (after PR #36). By the time
this work started, `upstream/main` had advanced two merge commits further:

| commit | title |
|---|---|
| `1be8e2e` | Merge pull request #36 from void-chaser/fix/issue24-target-lane-observation-contract |
| `1abb2b3` | Merge pull request #13 from Tianyu-Lin1/feat/evidence-based-scorecard |
| `5a901d1` | Merge pull request #14 from Tianyu-Lin1/assignment2/target-lane-gaps |

`1be8e2e` is still an ancestor of `5a901d1` (`git merge-base --is-ancestor 1be8e2e 5a901d1`
exits 0), so the two extra merges only add files. §1 of the task mandates
`git switch -c fix/issue31-range-channel-followups upstream/main`, so the branch is cut from
the current `upstream/main` (`5a901d1`), not from the now-outdated SHA.

What the two extra merges touch (`git diff 1be8e2e 5a901d1 --stat`, 17 files, +1940/-15):
scoring (`src/group2_autonomy/scoring.py`, `scripts/score_autonomy.py`, `docs/scoring*.md`),
target-lane gaps (`src/group2_autonomy/perception/target_lane_gaps.py`) and their tests.
Only **one** file overlaps the Issue #31 write scope: `group2_demo.py` (+28 lines, additive —
score artefact writing). No file named in the Issue #31 change set is otherwise touched.

## 1. Item 1a — adjacent actor waits behind the ego, in the source lane, 15.6225 m bumper gap

**Claim:** the adjacent-case actor sits 20 m behind the ego, in the source lane, as a
`parked_proto`, with a bumper-to-bumper gap of 15.6225 m (>= 9.4 m).

Code: `examples/webots_demo/tools/generate_issue22_city_matrix.py`
- `ADJACENT_REAR_OFFSET_M = 20.0` (line 48)
- `bumper_gap_behind_ego_m(centre_gap_m) = centre_gap_m - EGO_REAR_OVERHANG_M - PRIUS_FRONT_OVERHANG_M`
  (lines 51-53) with `EGO_REAR_OVERHANG_M = 0.8775` and `PRIUS_FRONT_OVERHANG_M = 3.50`
  (lines 44, 47), i.e. `20.0 - 0.8775 - 3.50 = 15.6225` m
- placement `"position": position(-ADJACENT_REAR_OFFSET_M, 0.0)` with
  `"control_mode": "parked_proto"` (lines 184-185); the actor is generated per
  direction x side, so there are 4 adjacent cases.

Test: `examples/webots_demo/tests/test_issue22_scenario_harness.py::test_adjacent_actor_waits_behind_the_source_lane_outside_the_stop_band`
(lines 132-160) asserts, for all four `adjacent_lane_actor_*` cases:
`actor["control_mode"] == "parked_proto"`; the signed projection onto the lane tangent is
`-20.0` (i.e. behind the ego); `gap == 15.6225`; `gap > 5.0 + 1.0`; `gap >= 9.4`; the actor
projects onto the source-lane polyline with lateral < 1e-3 and is >= 2 m inside both lane ends;
and `checked == 4` (all four cases were seen).

Verdict: **resolved**. Reproduced by the test run in §5.

## 2. Item 1b — per-class case budgets

**Claim:** budgets are set by case class: deny `{10 s, 120 s}`, complete `{60 s, 420 s}`,
fault `{30 s, 240 s}`.

Code: `examples/webots_demo/tools/generate_issue22_city_matrix.py` lines 23-25:
```python
DENY_LIMITS = {"simulation_time_s": 10.0, "wall_time_s": 120.0}
COMPLETE_LIMITS = {"simulation_time_s": 60.0, "wall_time_s": 420.0}
FAULT_LIMITS = {"simulation_time_s": 30.0, "wall_time_s": 240.0}
```

Test: `test_case_budgets_match_the_measured_class` (lines 163-174) walks every case of the
committed matrix and asserts the class mapping: the `publisher_pause_before_edge_execution_F`
fault case must keep `COMPLETE_LIMITS` (it has to run until the lane change completes), any
other case with `faults` gets `FAULT_LIMITS`, `expected.outcome == "deny"` gets `DENY_LIMITS`,
everything else gets `COMPLETE_LIMITS`.

Verdict: **resolved**. Reproduced by the test run in §5.

## 3. Item 2 — the completion row is labelled `completed`

**Claim:** the trace writes the completion handshake row as `final_gate_result = "completed"`,
and `wait_before_boundary` no longer samples completion rows.

Controller: `examples/webots_demo/controllers/group2_demo/group2_demo.py`
- `GATE_RESULTS = ("accepted", "completed", "denied", "maintained", "not_requested")`
  (line 243) — the closed value set; `"completed"` is the round-4 addition.
- `COMPLETION_HANDSHAKE_REASON = "change_completed_progress_feedback_pending"` (line 238);
  the classifier returns `"completed"` only for that reason **and** a matching
  `completed_lane_change_identity` (lines 270-291, `return "completed"` at line 291).
- the row is written with `"final_gate_result": gate_result` (line 401).

Analyzer: `examples/webots_demo/tools/analyze_lane_change_trace.py` lines 1509-1515 —
the `wait_before_boundary` / `held_before_boundary` / `no_boundary_crossing_before_authorization`
assertions sample **only** `row.get("final_gate_result") == "denied"`, with the comment that
the completion handshake row is labelled `completed` and therefore not counted, while a row
with a missing or mismatched identity stays `denied` and is counted.

Test: `tests/unit/test_issue29_completion_label.py` (in the run of §5).

Verdict: **resolved**.

## 4. Item (C) — root cause is the wall-clock budget, not packet correlation

**Claim:** the #22 verifier failure of the `no_permission_runtime_deny` run is a wall-clock
timeout; the budget fix is the same one as item 1b.

Evidence: `docs/issue29-evidence/issue29-round4-20261023-d1/phase4-issue21-deny/webots/process.json`
```json
"wall_time_s": 180.45081877708435,
"wall_time_limit_s": 180.0,
"timed_out": true,
"exit_code": 1
```
`verify_issue22_scenario.py:1021-1022` turns that into `status = FAIL` when the runtime did
start:
```python
if not process or process.get("exit_code") != 0 or process.get("timed_out"):
    status = "BLOCKED" if not runtime_started else "FAIL"
```
The budget repair is the per-class `DENY_LIMITS` / `COMPLETE_LIMITS` / `FAULT_LIMITS` of §2
(deny 120 s, complete 420 s, fault 240 s); the verifier's decision code is unchanged.

Verdict: **resolved as diagnosed** (the numbers quoted in the issue for the round-4 run match
the file above: 180.451 s, `timed_out=true`, exit 1). This phase only confirms the attribution;
no run was repeated.

## 5. Commands and verbatim output

### 5.1 The two test modules named by the task

```
$ $env:PYTHONPATH='src'; python -m pytest examples/webots_demo/tests/test_issue22_scenario_harness.py tests/unit/test_issue29_completion_label.py -q
.............................................                            [100%]
45 passed in 9.88s
```

### 5.2 Matrix regeneration is byte-identical

The generator writes `examples/webots_demo/scenarios/issue22_city_matrix.json` in place, so the
check is regenerate -> `git diff --exit-code` -> restore:

```
$ $env:PYTHONPATH='src'; python examples/webots_demo/tools/generate_issue22_city_matrix.py
wrote 37 scenarios: 4 open, 24 traffic, 2 dynamic TTC, 7 fault
GEN_EXIT=0

$ git diff --stat -- examples/webots_demo/scenarios/issue22_city_matrix.json
(no output)
$ git diff --exit-code -- examples/webots_demo/scenarios/issue22_city_matrix.json
DIFF_EXIT=0
$ git diff --numstat -- examples/webots_demo/scenarios/issue22_city_matrix.json
(no output)
$ git restore -- examples/webots_demo/scenarios/issue22_city_matrix.json
$ git status --porcelain -- examples/webots_demo/scenarios/issue22_city_matrix.json
(clean)
```

`git status` briefly reported the file as modified before the restore. That is CRLF stat noise
from `core.autocrlf=true` on this host, not a content change: `git diff`, `git diff --raw` and
`git diff --numstat` were all empty (`DIFF_EXIT=0`), and the file is clean after the restore.

## 6. Summary

| item | fact checked | verdict |
|---|---|---|
| 1a | actor 20 m behind, source lane, `parked_proto`, gap 15.6225 m >= 9.4 m | resolved |
| 1b | deny 10/120, complete 60/420, fault 30/240, by case class | resolved |
| 2 | completion row labelled `completed`; `wait_before_boundary` samples only `denied` | resolved |
| (C) | root cause is the 180 s wall clock; fix is the per-class budget | resolved as diagnosed |

The scenario matrix regenerates with zero diff. Nothing in this phase changed a source file.
