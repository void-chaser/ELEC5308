# D1 — six-case offline re-analysis receipts

Run id: `issue24-r1-20261024-d1`
Reviewed commit: `fd2b4707c720b715dd39cc4c920d18f369ab5551`
Branch: `fix/issue24-target-lane-observation-contract`

This directory answers one question: **can the committed analyzer reproduce the
committed phase-C analysis from the committed traces, and if so, why do the
phase-C `*.codes.json` exit codes disagree with the phase-C JSON results?**

Nothing here launches Webots. Every case is re-analysed from the
`ego_trace.jsonl` that produced the phase-C result.

## 1. What was run

| item | value |
|---|---|
| analyzer | `examples/webots_demo/tools/analyze_issue24_offset_trace.py` |
| analyzer git blob at `fd2b470` | `2963ce9b816cf098c7a5234e9d5e4af0dcaa857a` |
| analyzer file sha256 | `804983a02b4fb3b9785dba4ae6cbd6b780a0fafc1e40f4241bc130c522531268` |
| waypoint graph sha256 | `7b30c051bc7aead484e741be5290dad1425af638e2b4698fe738492f594518a0` |
| interpreter | CPython 3.12.14 (conda env `elec5308`) |
| driver | `reanalyze_d1.py` (this directory) |
| raw result | `d1_summary.json`, one `<case>.receipt.json` per case |

Each receipt records the analyzer version, the exact argv, UTC start/finish,
the **analyzer process exit code**, every check status, the sha256 of the trace
and the graph, and the sha256 of the JSON it wrote.

## 2. Results

All six runs exit 0 and are byte-identical to the phase-C committed JSON
(not merely numerically equal: the output files have the same sha256).

| case | convergence mode | exit | 1 offset | 2 convergence | 3 freshness | 4 clearance | 5 null | overall |
|---|---|---:|---|---|---|---|---|---|
| `open_lane_F_right` | required | 0 | PASS | PASS | PASS | PASS | PASS | PASS |
| `open_lane_F_left` | required | 0 | PASS | PASS | PASS | PASS | PASS | PASS |
| `open_lane_B_left` | required | 0 | PASS | PASS | PASS | PASS | PASS | PASS |
| `open_lane_B_right` | required | 0 | PASS | PASS | PASS | PASS | PASS | PASS |
| `publisher_pause_before_edge_execution_F` | required | 0 | PASS | PASS | PASS | PASS | PASS | PASS |
| `publisher_pause_during_execution_B_left` | report | 0 | PASS | **FAIL** | PASS | PASS | PASS | PASS |

Mode rationale (recorded per receipt):

* the four open-lane cases are the acceptance target for "offset converges",
  so convergence is required;
* `publisher_pause_before_edge_execution_F` resumes and **completes** the
  manoeuvre, so convergence is required and passes;
* `publisher_pause_during_execution_B_left` is interrupted mid-manoeuvre. The
  phase-C acceptance target for that case is analyzer checks **3 and 5**, not
  convergence, so the case runs in report mode. The convergence FAIL is kept in
  the JSON; report mode only stops it gating the overall result. This is **not**
  a claim that the run converged.

Input traces (sha256, full values in the receipts):

| case | `ego_trace.jsonl` sha256 |
|---|---|
| `open_lane_F_right` | `f3fba3358548ac1a10a28a8ab0ef9a8dee49288b90a457cf8045b01bff9b58a7` |
| `open_lane_F_left` | `7e0bbbb99beb3bba8eb630b4e73e3a20bee1eb650bb62d1e9b065bd8ae089fd3` |
| `open_lane_B_left` | `397205fd01e902ce5e0416c22182e26c343a4aceb50c49fb5f657d5787226521` |
| `open_lane_B_right` | `5e0373bccfe05d43794e9b97d219daa2f677e09aff17e58dfbd505249a0a52d6` |
| `publisher_pause_before_edge_execution_F` | `13ae339b60c12b4655340ad33dadf9ba8cf26e2e24cdb8df138fa113cf19ed1f` |
| `publisher_pause_during_execution_B_left` | `9654ce2351e9221e6f75476daffd002a99ab5cd6a0da3ca59fa8c43bd1e73c3e` |

## 3. Why the phase-C exit codes disagree with the phase-C JSON

Phase C wrote `<case>.codes.json` at run time from the analyzer's
`$LASTEXITCODE`. Three cases recorded `analyzer: 1` while their committed JSON
says `overall: PASS`. That is not a contradiction: the record and the result
belong to **different analyzer versions**, and the phase-C commit did not say so.

`explain_phase_c_exit_codes.py` materialises the analyzer source of each
phase-C commit with `git show <commit>:<path>` and re-runs it against the same
trace. Result: `mismatches = 0` for all six cases.

| case | analyzer version at run time | recorded | replayed | failing check in that version |
|---|---|---:|---:|---|
| `open_lane_F_right` | `dbc8e20` (before the wrapper script existed) | *no file* | 0 | — |
| `open_lane_F_left` | `dbc8e20` | 1 | 1 | `execution_convergence` FAIL (zero crossing was mandatory) |
| `open_lane_B_left` | `f39057c` | 0 | 0 | — |
| `open_lane_B_right` | `f39057c` | 0 | 0 | — |
| `publisher_pause_before_edge_execution_F` | `f39057c` | 1 | 1 | `null_semantics` FAIL (post-projection denials were still treated as errors) |
| `publisher_pause_during_execution_B_left` | `d16725c` | 1 | 1 | `execution_convergence` FAIL (report mode did not exist yet) |

Timeline (local time, from the commit dates and the file modification times):

| time | event |
|---|---|
| 01:49 | `dbc8e20` adds the analyzer |
| 01:54 | `open_lane_F_right` run finishes (no wrapper script yet -> no codes file) |
| 01:55 | `run_c1_case.ps1` is written |
| 01:57:35 | `open_lane_F_left.codes.json` -> `analyzer: 1` |
| 01:58 | `f39057c` relaxes the mandatory zero crossing |
| 02:00:58 / 02:03:29 | `open_lane_B_left` / `open_lane_B_right` -> `analyzer: 0` |
| 02:05:20 | `publisher_pause_before_edge_execution_F` -> `analyzer: 1` |
| 02:06 | `d16725c` scopes the null check to pre-projection denials |
| 02:07:58 | `publisher_pause_during_execution_B_left` -> `analyzer: 1` |
| 02:09 | `c824e11` removes the duplicated `crossed_zero` key |
| 02:11:44 | phase-C evidence commit `5c0d641` |

So the three `analyzer: 1` records are **correct for the analyzer that ran**.
They were never re-recorded after the analyzer changed.

## 4. Log provenance — what was overwritten

The committed `*.log` files in the phase-C directory all carry the same file
modification time, **02:11:32**, which is after the analyzer fixes and after
every run. Their content and provenance differ:

* `<case>.log` (Webots runner transcript) still contains the original run: the
  embedded `started_at_utc` values (14:55:42Z, 15:00:44Z, ...) match the trace
  modification times of each case. The file was rewritten at 02:11:32, but the
  content is the original run record.
* `<case>.analyzer.log` was regenerated at 02:11:32 by the **fixed** analyzer.
  It shows `overall: PASS` for every case, including `open_lane_F_left` and
  `publisher_pause_before_edge_execution_F`, whose run-time analyzer exited 1.
  **The original failing analyzer output was not preserved.**
* `<case>.verify.log` and `<case>-check.log` are likewise 02:11:32
  regenerations of the verifier and check-only output.

The `*.codes.json` files are the only run-time record of the analyzer exit
codes, and `open_lane_F_right` never got one. That gap cannot be recovered; the
D1 receipt for that case is the replacement, and it is a fresh measurement at
`fd2b470`, not the historical exit code.

Provenance summary: the phase-C `*.codes.json` files belong to run
`issue24-r1-20261024-c1`; the JSON results in that directory belong to the same
run's traces but to a later analyzer version, and the log files were regenerated
during evidence assembly.

## 5. What this does not establish

* Re-analysis proves the analyzer reproduces its own verdict on these traces.
  It does **not** prove the production planner fails closed; see
  `../issue24-r1-20261024-d/D5_FAIL_CLOSED_MATRIX.md`.
* Case 6's `overall: PASS` in report mode says checks 1 and 3–5 pass. It says
  nothing about arrival; the plan did not complete (see
  `../issue24-r1-20261024-d/D4_CASE6_PROGRESS.md`).
* The traces are 10–20 MB of untracked raw evidence. Re-running these receipts
  requires those files to still exist locally; the sha256 values in the receipts
  are the check that they are the same inputs.
