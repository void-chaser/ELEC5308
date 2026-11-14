# Verification — issue 31 round 2

Base: `upstream/main` at `7163ab4180c73076bb58ce2cde283799f953a868` (PR #37 merge).
Branch: `fix/issue31-remaining-items`. Environment: conda `elec5308`, Python
3.12.14, `PYTHONPATH=src`, ruff 0.16.9, pytest 9.1.1, mkdocs 1.6.1.

## Commands (final, after the review round)

| Command | Exit code | Summary line |
|---|---:|---|
| `python -m ruff check .` | 0 | `All checks passed!` |
| `python -m pytest -q` | 0 | `2324 passed in 52.24s` |
| `python -m mkdocs build --strict` | 0 | `INFO - Documentation built in 5.08 seconds` |

## Pass count

| Stage | Passing tests |
|---|---:|
| Phase 0 baseline | 2262 |
| First delivery | 2317 |
| After the review round (R2 fix + 7 navigation tests) | 2324 |

`2324 = 2262 + 63 new - 1`: the new test files add 28
(`test_issue31_envelope_extended_path.py`), 23
(`test_issue31_traffic_stop_reference.py`), 5
(`test_issue31_straight_approach_geometry.py`) and 7
(`examples/webots_demo/tests/test_navigation_local_path_behind_ego.py`) tests,
and one parametrised case was removed from `test_issue31_overlap_reason.py`
because item (A) deliberately changes its answer.

## Protected regression files

```
git diff --quiet upstream/main -- tests/unit/test_issue29_range_fusion_hardening.py tests/unit/test_basic_planner.py
exit code 0
```

Both files are byte-identical to `upstream/main`.

## Changed files

```
 docs/known-limitations/range-and-camera-channels.md
 docs/issue31-evidence/issue31-r2-20261024-a1/*        (evidence)
 examples/webots_demo/controllers/group2_demo/navigation_guidance.py
 examples/webots_demo/tests/test_navigation_local_path_behind_ego.py
 src/group2_autonomy/core/types.py                     (docstrings)
 src/group2_autonomy/perception/pipeline.py            (one argument)
 src/group2_autonomy/perception/traffic_sign_distance.py
 src/group2_autonomy/planning/basic_planner.py
 tests/unit/test_issue31_envelope_extended_path.py
 tests/unit/test_issue31_traffic_stop_reference.py
 tests/unit/test_issue31_straight_approach_geometry.py
 tests/unit/test_issue31_overlap_reason.py             (3 cases updated)
```

`src/group2_autonomy/perception/pipeline.py` is the one file outside the list in
the original task: it is where `TrafficSignDistanceEstimator` is constructed, so
passing `camera_forward_offset_m` from `camera_info` (which the demo already
publishes as `CAMERA_FORWARD_OFFSET_M`) needs one constructor argument there.
No rule, branch or threshold changed in that file.

`examples/webots_demo/controllers/group2_demo/navigation_guidance.py` is the R2
fix: the local path starts at the first route point ahead of the ego. Regression
tests are the new file next to it; the gate, the bridge and
`to_navigation_goal` are untouched.

## Webots evidence

| Run | Directory | Result |
|---|---|---|
| (B) first run | `phase2-straight-8mps-run/` | A1/A3/A4 FAIL, A2 PASS; root cause in `PHASE2_RESULT.md` |
| (B) second run | `phase2-straight-8mps-run-r2/` | A1/A2/A3 PASS, A4 FAIL; `PHASE2_RESULT_R2.md` |
| issue 21 `normal_F_left` | `smoke-normal_F_left/` | runner exit 0, assertions PASS, analyzer PASS |
| issue 22 deny `front_gap_below_15_F_left` | `smoke-deny-front-gap/` | verifier PASS, gate branch unchanged |

Only the small summaries are committed; the traces (19-25 MB each) stay on disk,
untracked.
