# Local verification — phase D

Commit under test: the working tree based on `fd2b470` plus this round's
changes. Environment: Windows, CPython 3.12.14 (conda env `elec5308`),
Windows PowerShell 5.1.

## 1. Test runs

The full suite takes about 70 s. This harness terminates a shell call at about
60 s, and `test_webots_workstation_lock.py` ends its console process group at
teardown, so the suite was run as five partitions that together cover exactly
the same 2168 tests as a single `python -m pytest` (which was also run five
times and each time printed `2168 passed`). Only four of those five partitions
produced a recorded exit code — see below.

| partition | command (abbreviated) | result | exit |
|---|---|---|---:|
| `tests/unit` | `python -m pytest -q tests/unit` | 1620 passed | 0 (`pytest_unit_exit.txt`) |
| Webots A (7 files) | `python -m pytest -q test_analyze_issue24_offset_trace.py test_check_lane_change_map.py test_issue21_acceptance_tools.py test_issue22_scenario_harness.py test_lane_change_closed_loop_model.py test_lane_change_demo_integration.py test_lane_change_map.py` | 130 passed | 0 (`pytest_webots_a_exit.txt`) |
| Webots B (12 files) | the remaining `examples/webots_demo/tests` files except the workstation lock module | 394 passed | 0 (`pytest_webots_b_exit.txt`) |
| Webots workstation lock | `python -m pytest -q examples/webots_demo/tests/test_webots_workstation_lock.py` | 11 passed | summary only (`pytest_workstation.log`); the module ends the console process group at teardown, so the post-command exit-code write never ran |
| `tests/integration` | `python -m pytest -q tests/integration` | 13 passed | 0 (`pytest_integration_exit.txt`) |

Total: 1620 + 130 + 394 + 11 + 13 = **2168 passed, 0 failed, 0 skipped**, which
matches the single-run summary line `2168 passed` reproduced five times.

**Exit-code status, stated precisely:** four of the five partitions have a
recorded process exit code of 0 (`tests/unit`, Webots A, Webots B,
`tests/integration`). The workstation-lock partition has **no independent exit
code**: the module ends its console process group at teardown, so the shell
never reached the post-command write and only `pytest_workstation.log`
(`11 passed`) survives. A summary line is not a substitute for a recorded exit
code, and the full-suite runs that printed `2168 passed` were also terminated
by the shell cap before any exit code could be written.

The other execution evidence for the tree is the CI run on the final HEAD
(§4), which runs the suite from a clean checkout on a different OS.

Baseline before this round was 2164; the four new tests are the report-mode
tests in `test_analyze_issue24_offset_trace.py`. No test was removed, renamed or
skipped.

### Detached-launch artefact (recorded, not hidden)

One attempt ran the suite as a detached process
(`Start-Process -WindowStyle Hidden`) so it could outlive the 60 s shell cap.
That run reported `4 failed, 2164 passed`: the four failures were
`test_webots_workstation_lock.py::test_posix_*` with
`OSError: [WinError 87]`, caused by the missing console in that launch mode.
The same module passes in a normal console (`11 passed`, above) and the same
full suite passed five times in a normal console. The log is kept as
`pytest_detached_launch_artifact.log` so the observation is traceable.

A stale `pytest_phase_d_exit.txt` containing `0` was produced by an abandoned
inline `cmd` wrapper that never actually ran the suite, and it sat next to that
4-failure log. It has been deleted rather than kept: an exit-code record that
was not produced by the run beside it is worse than no record. The authoritative
exit codes are the four partition files listed above; the workstation partition
has none.

## 2. Lint and map precondition

| check | command | result | exit |
|---|---|---|---:|
| ruff | `python -m ruff check --no-cache .` | All checks passed | 0 (`ruff_phase_d_exit.txt`) |
| map | `python examples/webots_demo/tools/check_lane_change_map.py` | verdict PASS, 5/5 checks | 0 (`map_check_phase_d_exit.txt`) |

## 3. Runner self-test

```
powershell -NoProfile -ExecutionPolicy Bypass -File examples/webots_demo/tools/test_run_issue24_phase_c.ps1
```

`passed=12 failed=0`, exit 0. No Webots process is launched by this test.

## 4. What CI actually runs

The fork workflow (`.github/workflows/ci.yml`, run on `ubuntu-latest`) does:

| job | command | scope |
|---|---|---|
| Lint and unit tests | `python -m ruff check .` then `python -m pytest` | `testpaths = ["tests", "examples/webots_demo/tests"]` from `pyproject.toml`, i.e. the whole pytest suite on Linux |
| Documentation (HTML) | `mkdocs build --strict`, `check_docs_html.py`, `package_docs_artifact.py` | documentation build only |

What that does **not** cover: the PowerShell runner self-test
(`test_run_issue24_phase_c.ps1`) is not part of pytest and needs Windows, and
the Webots-dependent behaviour is exercised here only through the pytest
doubles, not by launching Webots. CI is an independent re-execution of the
portable suite, not a Windows-specific validation.

## 5. What was deliberately not run

* No Webots run. The six acceptance traces from phase C were re-analysed
  offline instead (`../issue24-r1-20261024-d1/`).
* No production planner, builder, verifier, map constant or threshold was
  modified, so no behaviour re-validation beyond the suite above was required.
