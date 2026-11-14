# Linux CI failure on PR #35 (diagnosis only, not fixed)

run-id: issue23-closeout-20261023-a
pull request: #35 (internal branch, head b7b8b32)
run: 39941216444, event pull_request, 2026-10-23T10:44:25Z
raw log: ci_failed_run_39941216444.log

## Result

| job | conclusion |
|---|---|
| Lint and unit tests | FAILURE at step "Run Ruff"; step "Run unit and Webots demo tests" was skipped |
| Documentation (HTML) | SUCCESS |

The failure is lint only. No test ran on Linux, so Linux test results are
still unverified.

## The five findings

| rule | location | meaning |
|---|---|---|
| F401 | examples/webots_demo/tests/test_check_lane_change_map.py:14:8 | pytest imported but unused |
| RUF100 | examples/webots_demo/tests/test_check_lane_change_map.py:20:42 | unused noqa directive (E402 is not enabled) |
| EXE001 | examples/webots_demo/tools/check_lane_change_map.py:1:1 | shebang present but file is not executable |
| RUF059 | examples/webots_demo/tools/check_lane_change_map.py:226:13 | unpacked variable top_row is never used |
| UP017 | examples/webots_demo/tools/check_lane_change_map.py:292:39 | use datetime.UTC instead of timezone.utc |

## Local reproduction

The exact CI command reproduces four of the five:

    python -m ruff check .
    examples\webots_demo\tests\test_check_lane_change_map.py:14:8: F401
    examples\webots_demo\tests\test_check_lane_change_map.py:20:42: RUF100
    examples\webots_demo\tools\check_lane_change_map.py:226:13: RUF059
    examples\webots_demo\tools\check_lane_change_map.py:292:39: UP017
    Found 4 errors.

Local ruff is 0.16.8. EXE001 is the one difference, and it is expected: a
Windows checkout has no executable bit, so ruff does not report a shebang
without one here. On the Linux runner the same file is checked out
non-executable with a shebang, which EXE001 flags.

## Root cause

The last local lint run in this work happened in round 1, before
check_lane_change_map.py and test_check_lane_change_map.py existed, and it was
never repeated. The "ruff clean" line in the round-1 report and in the round-2
close-out therefore described a tree that did not contain those two files.

| when | what |
|---|---|
| round 1, phase 3 | ruff check --no-cache . -> All checks passed |
| round 1, phase 4 | checker and checker tests added afterwards |
| round 2, round 3 up to the PR | no further lint run |
| CI on b7b8b32 | 5 findings |

This is a reporting error, not a code regression: those two files were never
linted, rather than linted and later broken. Both earlier reports overstated
the lint result, and the stale claim is the reason the failure was not caught
before the PR was opened.

## What the failure does not say

- No unit test failed; the test step never started.
- No chained asset changed, and the failure is unrelated to the world, the
  policy, the graphs or the matrix.
- The documentation job passed, so the new Markdown does not break the strict
  documentation build.

## Minimal fix, deliberately not applied

Authorisation is required before touching any code, including these:

1. remove the unused pytest import from test_check_lane_change_map.py;
2. remove the unused noqa directive on the same line group;
3. remove the shebang from check_lane_change_map.py (it is invoked as
   python path, so the shebang earns nothing; the alternative is a mode change
   to 100755, which does not survive Windows checkouts cleanly);
4. rename top_row to _top_row, or include it in the report detail;
5. import UTC and call datetime.now(UTC).

None of these touches product logic, a threshold or a chained asset, and none
changes behaviour. They are still code edits, so they are not applied here.

## Status

BLOCKED: waiting for authorisation to apply the five lint fixes. The PR stays
red on this commit, and the evidence commit that adds this file is kept local
so the PR is not pushed again before the decision.
