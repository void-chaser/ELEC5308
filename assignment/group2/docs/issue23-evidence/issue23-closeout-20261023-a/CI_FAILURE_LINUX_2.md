# Linux test failure on PR #35, run 39943094766 (diagnosis only, not fixed)

run-id: issue23-closeout-20261023-a
pull request: #35, head 9639c0e
run: 39943094766, event pull_request, 2026-10-23T11:00:50Z
raw log: ci_failed_run_39943094766.log

## Result

| step / job | conclusion |
|---|---|
| Lint and unit tests / Run Ruff | SUCCESS - the round-3 lint fix worked |
| Lint and unit tests / Run unit and Webots demo tests | FAILURE - executed, 1341 passed, 3 failed |
| Documentation (HTML) | SUCCESS |

The three failures are all in examples/webots_demo/tests/test_check_lane_change_map.py:

- test_checked_in_chain_passes
- test_main_returns_zero_on_the_checked_in_chain
- test_full_report_fails_when_one_link_is_tampered, whose last assertion expects the
  matrix check to still PASS while an unrelated file is tampered.

All three reduce to one fact: matrix_scene_hashes_match_files returns FAIL on
Linux.

## Root cause

issue22_city_matrix.json records a sha256 for three scene files. Only two of
them are pinned to CRLF in .gitattributes.

| file | eol pinned | declared in the matrix | CRLF hash | LF hash |
|---|---|---|---|---|
| worlds/group2_city_demo.wbt | yes, eol=crlf | aa689ec1... | aa689ec1... | 6baf5cda... |
| worlds/group2_city_demo.lane_change_policy.json | yes, eol=crlf | 6e39ee15... | 6e39ee15... | a4b1cb13... |
| waypoints/group2_city_navigation_waypoints.json | **no** | 7b30c051... | 7b30c051... | 87644630... |

On a Linux runner the first two are still checked out as CRLF and match. The
navigation graph is checked out with LF, so its sha256 is 87644630... and the
recorded 7b30c051... cannot match.

## Local reproduction of the Linux condition

The three scene files were copied into a scratch root, the navigation graph was
written with LF endings, and checker.check_matrix was called on that root:

    status FAIL, reason matrix_scene_hash_mismatch
    top_level_scene_ok False, 37 case failures
    per-field detail of the first case:
        world          ok=True
        policy         ok=True
        waypoint_graph ok=False   declared 7b30c051...  actual 87644630...

So exactly one field fails, and only because of the newline convention.

## Why this surfaced only now

This is the first Linux execution of these tests. Fork pull requests never ran
CI, and the internal pull request only ran it for the first time in the previous
round, where Ruff failed before pytest started. The matrix check is doing its
job: it reports that one recorded hash is only valid on a CRLF checkout.

## Impact

- The acceptance criterion "CI green" is not met.
- Only the matrix check is affected. check_graph_metadata passes on Linux because
  it compares the policy and world hashes and the recorded metadata fields, not
  the graph file's own bytes. The demo graph is not hashed by the matrix at all.
- Nothing in the lane-change policy itself is invalid: the 152 crossings, the
  mesh evidence and the policy rebuild are all still verified.

## Options, none of them implemented

1. Pin the two waypoint JSON files to CRLF in .gitattributes. Smallest change
   that keeps every recorded hash valid and makes the chain platform
   independent; it touches .gitattributes, which the #23 brief froze, and it
   changes the checkout convention for every clone.
2. Normalise line endings inside check_lane_change_map before hashing the graph.
   Leaves .gitattributes alone, but weakens what the check means and leaves the
   matrix hash CRLF-specific for any other consumer.
3. Record LF-normalised hashes in the matrix. That is a hash-scheme change: the
   matrix, both graphs and the #22 evidence would have to be regenerated and
   re-verified together.
4. Record both hashes per scene file. Explicit, but adds fields to an asset that
   #22 depends on.

Advisory only: option 1 is the smallest change that keeps every recorded hash
valid without weakening the check, because the recorded hashes were taken from
CRLF checkouts in the first place.

## Status

BLOCKED. No code, test, threshold or asset was changed. The commit that adds
this file is kept local so the branch is not pushed again before a decision.
