# CI state for PR #34 (blocked, maintainer decision needed)

run-id: issue23-closeout-20261023-a
checked: 2026-10-23, PR #34, head fd465aa
raw probe: ci_probe.txt

## Finding

No GitHub Actions workflow run exists for this pull request, and none is
waiting for approval. This is not a red build: nothing was scheduled at all.

| probe | result |
|---|---|
| gh pr checks 34 | "no checks reported on the 'fix/issue23-lane-boundary-policy' branch" (exit 1) |
| gh run list --branch fix/issue23-lane-boundary-policy | empty |
| actions/runs?head_sha=fd465aa... total_count | 0 |
| commits/fd465aa.../check-runs total_count | 0 |
| runs with status=action_required | 0 |
| runs with status=waiting | 0 |
| PR #34 statusCheckRollup | [] (empty), mergeStateStatus CLEAN, mergeable MERGEABLE |
| PR #33 statusCheckRollup (another cross-repository PR) | [] (empty) |

The CI workflow itself is present and active (.github/workflows/ci.yml, id
377168665), and its triggers are unchanged: push to main, pull_request to
main, workflow_dispatch.

## Why this looks like a repository-level policy, not a branch problem

- The workflow has no path filter, so a changed-path mismatch cannot explain
  an empty run list.
- A fork PR that is awaiting approval would normally appear as a run with
  status action_required or waiting. Both counts are zero, and
  gh pr view reports an empty rollup rather than a pending run.
- PR #33 is also cross-repository and has the same empty rollup, so this is
  not specific to this branch.
- Fork PRs did get pull_request runs earlier the same day: PR #32
  (fix/issue22-clearance-validation, also cross-repository) has successful
  pull_request runs at 2026-10-22T23:49, 2026-10-23T01:30, 01:51, 02:54 and
  03:25 UTC. The most recent run in the repository is a push run on main at
  03:27 UTC. Nothing has been scheduled since.

So fork PR workflows ran for this repository earlier today and are not running
now.

## What was not done, deliberately

- The branch was not pushed to the upstream repository. The brief forbids
  choosing that option unilaterally.
- ci.yml was not modified: adding pull_request_target, a path filter or any
  other trigger is a product change and outside this close-out.
- No workflow run was fabricated or approximated; the PR is not described as
  green anywhere.

## Decision requested from the maintainer

Either of these unblocks the acceptance criterion "lint, tests and docs jobs
all success":

1. Re-enable or approve fork pull-request workflows for the repository, then
   re-run the checks for PR #34 (and PR #33, which is in the same state). This
   is the option that keeps the fork-based workflow intact.
2. Push fix/issue23-lane-boundary-policy to the upstream repository under the
   same name and open the PR from the upstream branch. The internal PR then
   receives pull_request runs directly. workflow_dispatch is not an alternative
   on its own, because it can only run a workflow for a branch that exists in
   the upstream repository.

## What CI should show when it runs

Verified locally on this head. CI pins Python 3.11; the local interpreter is
3.12.14, and pyproject sets ruff target-version py311, so the lint gate is the
same one:

| job | local equivalent | result |
|---|---|---|
| Lint and unit tests / ruff | python -m ruff check . | clean |
| Lint and unit tests / pytest | python -m pytest (testpaths covers tests/ and examples/webots_demo/tests/) | 1344 passed |

Platform independence of the two checks that depend on file bytes:

- policy_rebuild_is_byte_identical: the checker converts the generated text to
  CRLF explicitly before comparing, so it does not depend on the host newline.
  .gitattributes pins eol=crlf for the world and the policy, so a Linux
  checkout receives the same bytes the digests were taken from.
- world_mesh_matches_generator: both sides are parsed from text with universal
  newlines, so the comparison is newline-agnostic.

The two new test files were written to avoid platform-specific assumptions:
they compare parsed geometry and bytes, never a rendered path or a host path.

## Status (round 2, superseded by the correction below)

BLOCKED on the decision above. Everything else in the close-out that does not
depend on CI is complete; the merge waits for both this decision and the
maintainer's merge authorisation.

## 更正 / Correction (round 3, 2026-10-23)

The analysis above reached the right operational conclusion - no CI ran for
PR #34 - but attributed it to the wrong cause, and one supporting claim was
false. This section is appended rather than substituted so the mistake stays
readable. Raw output: ci_attribution.txt.

### What was wrong

The section above compared PR #34 with PR #32 and said #32 was also
cross-repository. It is not. The isCrossRepository flag is False for #32, #30
and #17: those pull requests are opened from branches inside
USYD-ELEC5308/26-S2-Assignment2-Group2 (fix/issue22-clearance-validation,
fix/issue29-lane-change-obstacle-stop, fix/ci-ruff-after-pr15). Only #28, #33
and #34 are cross-repository.

| PR | isCrossRepository | head branch |
|---|---|---|
| 17 | False | fix/ci-ruff-after-pr15 |
| 28 | True | ci/include-webots-example-tests |
| 30 | False | fix/issue29-lane-change-obstacle-stop |
| 32 | False | fix/issue22-clearance-validation |
| 33 | True | navigation-integration-pr |
| 34 | True | fix/issue23-lane-boundary-policy |

### What the run history actually shows

Over the 40 most recent workflow runs: 22 pull_request, 12 push, 5 dynamic and
1 workflow_dispatch - and **40 of 40 have
head_repository = USYD-ELEC5308/26-S2-Assignment2-Group2**. A separate query
over all 22 pull_request runs returns exactly one distinct head repository,
the upstream one. No run in this repository has ever been triggered by a fork
head.

Fork pull requests have therefore never received a pull_request run here:

- #28 (fork) obtained CI through a workflow_dispatch run on an upstream
  branch: run 39753979290, branch ci/include-webots-example-tests,
  head 53dab6fe9bb4addfa600ce5fd117eea0b8464405, 2026-10-22T09:15:14Z,
  conclusion success;
- #33 (fork) and #34 (fork) have empty rollups.

### Corrected conclusion

This is not "a policy that changed today". Fork pull requests do not
auto-run CI in this repository, and they never did. The runs that "worked
earlier the same day", including every PR #32 run, were internal-branch runs
all along.

The earlier statement that "workflow_dispatch is not enough" is corrected too.
workflow_dispatch can run the workflow on any branch that exists in the
upstream repository, and #28's CI was produced exactly that way. What does not
work is dispatching a branch that exists only in a fork. Pushing this branch to
the upstream repository - the maintainer's option 2 - makes both a
pull_request run and a manual dispatch available, which is why the close-out
now proceeds that way.

