# Simulated Linux / LF checkout of the hash chain

run-id: issue23-closeout-20261023-a
commit under test: b570f05 (fix(ci): pin CRLF for every hash-chained city asset)
date: 2026-10-23

## Why

The previous Linux run (39943094766) failed in matrix_scene_hashes_match_files
because .gitattributes pinned only the world and the policy to CRLF. The
navigation waypoint graph was checked out with LF on the runner, so its
sha256 became 87644630... instead of the recorded 7b30c051... .

This simulation reproduces that checkout condition on this machine and shows
that the pins fix it without touching any recorded hash or any asset content.

## Method

    git clone --no-checkout --no-local <workspace> D:\Projects\issue23-scratch\linuxsim2
    cd linuxsim2
    git config core.autocrlf false
    git config core.eol lf
    git checkout -f b570f05

Resulting configuration and state:

    core.autocrlf = false
    core.eol      = lf
    git status --porcelain -> 0 entries (the pinned checkout is what git expects)

## Hash of every hash-chained asset

| asset | expected | observed | bytes |
|---|---|---|---|
| worlds/group2_city_demo.wbt | aa689ec1... | aa689ec1... | 3218164 |
| worlds/group2_city_demo.lane_change_policy.json | 6e39ee15... | 6e39ee15... | 157420 |
| waypoints/group2_city_demo_waypoints.json | c1b9cbfc... | c1b9cbfc... | 10082483 |
| waypoints/group2_city_navigation_waypoints.json | 7b30c051... | 7b30c051... | 11487501 |

All four match the digests recorded in the policy, the graphs and the matrix.

## Checker

    python examples/webots_demo/tools/check_lane_change_map.py

    exit code: 0
    {"checks": 5, "passed": 5, "failed": 0, "verdict": "PASS"}
    world_sha256_matches_policy:PASS
    policy_rebuild_is_byte_identical:PASS
    graph_metadata_matches_policy:PASS
    matrix_scene_hashes_match_files:PASS
    world_mesh_matches_generator:PASS

The fourth check is the one that failed on the runner before the pins.

## Tests

    python -m pytest -q examples/webots_demo/tests/test_check_lane_change_map.py

    12 passed in 5.76s
    exit code: 0

Twelve, not eleven: the new CRLF pin test is included and it passes in this
checkout because git check-attr reads the pins back as crlf.

## Cleanup

The temporary clone was deleted after the run.

## Status

PASS. The chain is now platform independent with respect to line endings, and
the recorded digests were not changed.
