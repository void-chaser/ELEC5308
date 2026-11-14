# D2 — the phase-C runner: mode selection and exit-code propagation

Reviewed issue: #24. Supersedes the phase-C helper
`docs/issue24-evidence/issue24-r1-20261024-c1/run_c1_case.ps1`.

## 1. What was wrong with the phase-C helper

The file is 30 lines and is kept **byte-identical** in this round as a historical
artifact. Its defects:

| line | code | consequence |
|---:|---|---|
| 25 | `analyze_issue24_offset_trace.py $out --output ...` | no `--convergence-mode`; the analyzer default is `required` |
| 30 | `exit 0` | the wrapper always succeeds, even when the runner, verifier or analyzer failed |
| 12-17 | records `$LASTEXITCODE` only for the check-only step before exiting | the other steps are recorded after the fact but the process still exits 0 |
| 19-26 | every step runs regardless of the previous step's result | a failed Webots run is still "verified" and "analysed" on stale or absent input |
| — | no case/mode validation | any case name is accepted; no way to say "this case uses report mode" |

Consequence for phase C: the analyzer's real exit code reached
`<case>.codes.json` but never reached the caller, and the **final** analysis was
produced by a hand-run command in report mode for case 6, which the committed
helper cannot reproduce. That is the root cause of the "final result disagrees
with the recorded exit code" finding in the review.

## 2. The replacement entry point

`examples/webots_demo/tools/run_issue24_phase_c.ps1`

It is tracked, parameterised, and runs the same six steps in the same order:

```
preflight-map -> preflight-worktree -> preflight-check-only -> webots-run -> verifier -> analyzer
```

Contract:

1. **Case and mode are validated before anything runs.** Unknown case -> exit 2.
2. **The mode is fixed by the case's acceptance class**, not by the caller.
   `-ConvergenceMode auto` (default) resolves the table; an explicit value that
   disagrees is rejected with exit 2, so report mode can never be used to skip
   convergence on an open-lane run.
3. **Every external command's `$LASTEXITCODE` is captured immediately** by
   `Invoke-External` and stored under its own step name.
4. **Dependencies stop on failure.** A failed step marks every dependent step
   `not_run`; the script never pretends the verifier or analyzer had valid
   input after the Webots runner failed.
5. **The process exit code is the first failing step's real exit code.** A
   caller can no longer see 0 for a failed run.
6. **Evidence is never overwritten.** An existing run directory, check
   directory, receipt or codes file aborts with exit 3 before any command runs.
7. Two receipts are written: `<case>.receipt.json` (full, per-step status and
   exit code, resolved mode, HEAD) and `<case>.codes.json` (the flat phase-C
   keys, plus `convergenceMode` and `status`, so old and new records can be
   compared field by field).

Mode table (the acceptance class, from the node-2 prompt):

| case | required mode | why |
|---|---|---|
| `open_lane_F_right` | `required` | open-lane acceptance is analyzer 1–5 PASS |
| `open_lane_F_left` | `required` | same |
| `open_lane_B_left` | `required` | same |
| `open_lane_B_right` | `required` | same |
| `publisher_pause_before_edge_execution_F` | `required` | the manoeuvre resumes and completes, so convergence must hold |
| `publisher_pause_during_execution_B_left` | `report` | interrupted mid-manoeuvre; acceptance is analyzer checks 3 and 5, and the convergence FAIL must stay visible |

The worktree guard is `git diff --quiet HEAD -- src examples/webots_demo/controllers`
rather than the whole `examples` tree. The guarded paths are the code that can
change the trace or the verdict; the analyzer's own identity is pinned
separately (git blob plus file sha256 in the D1 receipts), so a dirty
`examples/webots_demo/tests` tree does not block a run and cannot silently
change what was measured.

## 3. Tests

`examples/webots_demo/tools/test_run_issue24_phase_c.ps1` — 12 scenarios, no
Webots, no Pester. Each scenario spawns a fresh PowerShell process for the
runner with a stub `python` (`.cmd`) and a stub `git` that return controlled
exit codes, then asserts the outer exit code, the recorded per-step status and
exit code, and the arguments that reached the analyzer.

```
powershell -NoProfile -ExecutionPolicy Bypass -File examples/webots_demo/tools/test_run_issue24_phase_c.ps1
```

```
PASS  all steps succeed -> outer exit 0
PASS  open-lane case refuses report mode
PASS  case 6 resolves to report mode and passes it to the analyzer
PASS  case 6 refuses required mode
PASS  unknown case is rejected
PASS  map preflight failure stops every later step
PASS  worktree guard failure stops every later step
PASS  check-only failure stops the run
PASS  Webots runner failure stops verifier and analyzer
PASS  verifier failure stops the analyzer
PASS  analyzer failure propagates its own exit code
PASS  existing evidence is never overwritten

passed=12 failed=0
```

The "case 6 resolves to report mode" scenario does not only check the receipt:
the stub appends every invocation's argv to a file, and the test asserts that
the analyzer was invoked with `--convergence-mode report`.

Supporting pytest coverage for the analyzer's mode contract (runs on Linux CI)
is in `examples/webots_demo/tests/test_analyze_issue24_offset_trace.py`:

* `test_report_mode_exempts_only_convergence` — report mode turns a convergence
  FAIL into overall PASS while the FAIL stays in the JSON, and checks 1/3/4/5
  still have to pass;
* `test_report_mode_does_not_exempt_a_failing_freshness_check` — a failing
  check 3 still fails the run in report mode;
* `test_cli_convergence_mode_report_returns_zero_and_records_the_failed_check`
  — the CLI exit code and the JSON agree;
* `test_cli_rejects_an_unknown_convergence_mode` — argparse rejects a mode that
  is not `required`/`report` (exit 2, fail closed).

## 4. Limits

* No Webots run was performed in this phase (correctly, per the round's rules).
  The replacement runner has not been exercised against a live Webots
  instance; it is the same command sequence phase C used, with the mode
  parameter added, and the six phase-C traces were re-analysed offline instead.
* The self-test is PowerShell and runs only where the runner runs (Windows).
  The GitHub CI job is `ubuntu-latest`, so this self-test is not part of CI.
  The pytest additions above are.
* The historical `run_c1_case.ps1` remains in the tree unchanged; nothing
  downstream should use it.
