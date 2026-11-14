# Phase D — issue #24 / PR #36 evidence closure review

Start of round: `fd2b4707c720b715dd39cc4c920d18f369ab5551` (branch
`fix/issue24-target-lane-observation-contract`, fork `origin`).

This directory holds the phase-D re-check. Offline only: no Webots run was
performed, no production planner, builder, verifier or threshold was changed.

| file | what it answers |
|---|---|
| `../issue24-r1-20261024-d1/D1_SUMMARY.md` | can the committed analyzer reproduce the phase-C results, and why do the old exit codes disagree? |
| `D2_PHASE_C_RUNNER.md` | the run script no longer returns 0 unconditionally and selects the right analysis mode |
| `D3_CASE5_NULL_SEMANTICS.md` | case 5: original "all null" is not met literally; pre/post-projection semantics accepted by the phase-E planning review |
| `D4_CASE6_PROGRESS.md` | case 6: "0 planner progress" is not measurable; corrected claim, recovery vs completion |
| `D5_FAIL_CLOSED_MATRIX.md` | twelve contract conditions mapped to real assertions; the analyzer is not a safety oracle |

Reproduction scripts in this directory:

* `case5_null_semantics.py` -> `case5_null_semantics.json`
* `case6_hold_progress.py` -> `case6_hold_progress.json`

## Status of the five review findings

| # | finding | status | where |
|---|---|---|---|
| 1 | final analysis disagrees with the recorded exit codes | **resolved (explained and reproduced)** | D1 |
| 2 | the run script cannot reproduce the final mode and always exits 0 | **resolved (new tracked entry + 12 stub tests + 4 pytest)** | D2 |
| 3 | case 5's null semantics need explicit disposal | **accepted by the phase-E planning review (E-A)**; literal "all null" still unmet | D3 |
| 4 | "0 planner progress" unsupported; case 6 recovery not shown complete | **narrowed to what is measured; no extra run proposed** | D4 |
| 5 | analyzer PASS used beyond its coverage | **narrowed (evidence map; three conclusions rewritten)** | D5 |

## What must not be claimed

* That all six analyzer PASS results prove fail-closed behaviour. They do not.
* That case 6 completed. It did not, and completion was never required.
* That the case-5 literal "all null" condition was met. It was not; the
  pre/post-projection semantic adjustment was accepted instead, and that
  acceptance is not a maintainer merge approval.
* That the original failing analyzer output is still on disk. It is not.

## Decisions taken in phase E

1. **Case 5 (E-A): accepted.** Post-projection denials may keep a real finite
   offset; a finite offset is not validity and never authorises a change. The
   literal "all null" condition remains unmet and is not retroactively satisfied.
2. **Case 6 (E-B): no completion requirement.** "Recovery then completion" is
   not added to the acceptance, so no further Webots run is proposed.
3. **Analyzer coverage (E-C): not a closure precondition.** TTC and identity
   stay marked "not covered" in D5; the production checks and unit tests carry
   those properties. An analyzer PASS is not a safety proof either.

Sensor/state sampling freshness is **not** claimed: the controller compares the
state clock with itself, so `MAX_STATE_SKEW_S` cannot fire in the field. The
boundary and the follow-up candidates are recorded on #20:
https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/issues/20#issuecomment-6378768665

Remaining authority: converting PR #36 to ready and merging or closing #24 rest
with the planner / maintainer.
