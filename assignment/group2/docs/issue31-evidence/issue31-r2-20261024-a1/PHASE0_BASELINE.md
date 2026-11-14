# Phase 0 baseline — issue 31 remaining items (round 2)

Date: 2026-10-24 (Australia/Sydney)

## Start point

| Item | Value |
|---|---|
| Base branch | `upstream/main` |
| Start SHA | `7163ab4180c73076bb58ce2cde283799f953a868` (merge commit of PR #37) |
| Working branch | `fix/issue31-remaining-items` |
| Upstream main CI for the start SHA | run [`40067523156`](https://github.com/USYD-ELEC5308/26-S2-Assignment2-Group2/actions/runs/40067523156) — **success** |
| PR #37 head | `874a84a4ff515f101d098780399a56b9fdb118ea` (ancestor of `upstream/main`) |

PR #37 was merged with a merge commit (not squash, not rebase). The fork branch was
kept. Issue 31 was re-opened after the merge: the merge closed it because the second
AI Journal commit `2a1b434` embedded the planning prompt verbatim, and that prompt
contains a closing keyword followed by the issue number. A comment recording why was
added to issue 31 and the issue is OPEN again.

## Environment

| Item | Value |
|---|---|
| Python | 3.12.14 (conda env `elec5308`) |
| ruff | 0.16.9 |
| pytest | 9.1.1 |
| `PYTHONPATH` | `src` |

## Baseline commands and results

```
python -m ruff check .
All checks passed!
exit code 0

python -m pytest -q
2262 passed in 52.51s
exit code 0
```

Baseline pass count: **2262**. Every later run must be at least this number plus the
new tests added by this round.

## Goals of this round

| Item | Goal |
|---|---|
| (A) | The obstacle envelope must only act on detections that project onto the planned path **or its tangent extension**; a detection laterally outside the extended corridor is not an overlap. |
| (B) | Prove on a straight road that the range/camera channel alone can approach a stationary object at 8 m/s and stop with a bumper gap >= 2.0 m, with `curvature_mps` >= 8 throughout the approach. |
| 5 | Every traffic stop distance must be compared as a front-bumper gap: the reference point of each producer is measured, documented, and normalised. |

## Stop conditions for this round

1. Any phase M check fails, or the upstream main CI fails.
2. No straight road segment satisfies the phase 2 selection rule.
3. The phase 2 Webots run fails or one of A1-A4 fails (evidence kept, analysed first).
4. The phase 3 review contradicts the planning notes in a way that changes the design.
5. The phase 3 change would alter an existing Webots scenario's stop assertion.
6. A change to `tests/unit/test_issue29_range_fusion_hardening.py` or
   `tests/unit/test_basic_planner.py` is needed.
7. The diff leaves the file list allowed by the acceptance criteria.
