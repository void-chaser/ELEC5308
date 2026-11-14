# Review 51 close-out: red-light release and the six item-5 worlds

Status: local targeted close-out for review items 1 and 2. The branch is pushed
to the personal fork only; upstream is not pushed, PR #51 is not merged and
Issue #49 is not closed.

| item | value |
| --- | --- |
| start commit | `32aca75` (AI Journal empty commit, unchanged) |
| red-light release commit | `c6bb04d` |
| item-5 world commit | `bd1e97f` |
| passed-line relatch commit | `d8440e6` |
| default-planner matcher test | `33dd404` |
| final evidence commit | this commit (see the branch head) |
| Webots | R2025a, `D:\Apps\Webots\msys64\mingw64\bin\webots.exe` |
| interpreter | `C:/Users/ziyan/miniforge3/envs/elec5308/python.exe` (3.12.16) |
| CI-equivalent interpreters | `_ci-py311-20261106` (3.11.18, CPU torch) and `_ci-docs-20261106` (3.12.16) |

The workspace's untracked user scratch, the existing `runs/`, `.tmp_*`,
`.review40/`, `.review41/` and all earlier evidence were left untouched.

## 1. Red-light release contract

The planner keeps three separate facts:

| fact | source | meaning |
| --- | --- | --- |
| vehicle reference point | `VehicleState.position` | rear axle; all traffic distances and the planned path use this origin |
| front extent | `BasicPlanner.front_overhang_m` | the BmwX5 front bumper offset; a stop distance is converted to a bumper gap exactly once |
| observed red distance | `TrafficCondition.distance_m` | forward ground distance from the rear axle to the map stop line when the producer is map-verified |
| cached world anchor | `_red_light_world_position` | distance-derived point at `position + bumper_gap * heading`; an estimate, not a survey of the painted line |
| map stop line | `TrafficCondition.signal_stop_line_position_m` | the current approach site's painted stop-line world point, supplied only with a map-verified identity |
| remaining | `(anchor - position) . heading` | front-bumper gap to the cached anchor |
| map remaining | `(map_line - position) . heading - front_overhang_m` | front-bumper gap to the real painted line |
| identity | `signal_track_id` + `signal_map_verified` | the logical map site seen by the lamp matcher; it does **not** prove the cached anchor is on that site's line |
| approach | site `heading` / `arm` in the checked-in layout | the inbound direction that owns the stop line |

The accepted release paths are:

1. **Trusted same-signal green** (the issue #47 rules, unchanged): the same
   logical signal and a fresh, verified green, including a sibling physical
   head of that logical signal.
2. **Verified map geometry**: the front bumper passes the map stop line that is
   bound to the same verified identity. The line is bound only when all of the
   following hold:
   * the observation is `signal_map_verified`;
   * it carries `signal_stop_line_position_m`;
   * that point projects within the existing 0.5 m reobservation tolerance of
     the cached anchor distance.

An estimated-anchor passage **never** releases a red. If the anchor is behind
the vehicle but no usable map line is bound, the red stays latched and
`last_red_light_hold` records `estimated_anchor_past_line_without_verified_map_identity`,
`verified_identity_without_map_stop_line` or `map_stop_line_not_passed`.
A new red/yellow observation whose verified map line is already behind the
front bumper does not start a restriction; it is recorded as
`map_stop_line_already_passed` with the map gap and observed distance. This
suppression requires the producer's own distance to agree with the line within
0.5 m; unverified or mismatched tuples still latch conservatively.

### Why this cannot release before the real line

* The release compares a fixed world point (the map stop line), not the cached
  distance estimate. Before the front bumper passes that point,
  `map_remaining >= -0.05 m` and no geometric release is possible.
* The line is only bound with a verified identity, and only when it agrees with
  the observation's own distance; a stale or foreign line is not used.
* The same-signal green path is unchanged and still requires the issue #47
  identity checks.
* Other stop constraints (STOP sign, pedestrian crossing, no-entry) are applied
  after the red cap, so a red release cannot override them.

### Why the old deadlock does not return

* A genuine red is still released by a same-signal green before the line, so a
  stopped vehicle is not held after the light turns green.
* If a verified red is carried across its real line, the map line becomes
  negative and the front bumper passage releases it.
* If the car is already past a line when a new red/yellow observation arrives,
  that observation cannot create a new restriction; this is the D6
  `G_B2` case found in the first targeted run (below).
* An unverified anchor still holds conservatively; it can be released by a
  same-signal green, never by guessing that the car passed the line.

### Default-mode impact

The shared `BasicPlanner` default (`road_only_vision=False`, the legacy city
entry) receives the same map line from the same Webots matcher. It no longer
releases on an unverified anchor; it releases on the verified map line or a
same-signal green. This is a narrowing of the old behaviour, not a new
unverified permission. The default planner is covered by
`test_default_planner_releases_on_the_real_matcher_stop_line` (real matcher,
real site, default `BasicPlanner`) plus the mode-parametrised synthetic tests.

A separate default-city `navigation_guidance` Webots drive was **not** run.
The default planner/matcher logic is covered by the real-matcher test, but the
legacy city drive itself remains unverified at the Webots level.

## 2. Red-light regression tests

New file: `tests/unit/test_issue49_red_light_release_contract.py`.

It covers, with real `_speed_from_traffic_conditions` calls:

* default and `road_only_vision=True` planners;
* a verified identity binding the real map line;
* front bumper 0.20 m before, exactly on, 0.10 m past and clearly past the line;
* an estimated anchor behind the car while the real line is 20 m ahead;
* an unverified anchor, a verified identity without geometry, a mismatched
  distance/line tuple and a lateral line;
* a new junction not inheriting the previous junction's line;
* a passed line not re-latching after a green release;
* same-signal green release; foreign green and unverified/far green not
  releasing; a STOP sign still holding after the red release.

The matcher tests add:

* `test_a_map_verified_red_carries_the_sites_stop_line` in
  `tests/unit/test_issue47_multi_head_signals.py`;
* `test_default_planner_releases_on_the_real_matcher_stop_line` in the same
  file.

Focused result on the final clean candidate:
`215 passed` in `red-light-focused-tests.log`. Full suite: `3290 passed`
in `ci-job-a-pytest.log`.

## 3. Targeted Webots verification

All runs used the real model, the normal controller entry, real lamp control,
and the frozen criteria; no timed-green fallback, left-turn exemption, fault
injection or `ALLOW_PLAN_ONLY` was used. Raw `frames.jsonl` files were
analysed and removed to keep this directory small; their sizes and SHA-256 are
in `raw-frames-removed.txt`. The compact per-cycle events and stop windows are
in `d6-red-summary.json`, `d6-r1-failure-summary.json`,
`d8-red-summary.json` and `light-red-summary.json`.

### D6 first attempt (`bd1e97f`) - found the second deadlock path

`webots-d6-p1` is the intermediate candidate before the passed-line
suppression. The route stopped at `G_B2:C00020` inside `JUNCTION_TRAVERSE`
and timed out after 20 s (`traverse_timeout`, `t_last=229.59`).

At `t=203.50` the approach signal 1003 was released by a verified green at
`cached_remaining=19.77 m`; the car entered the junction. At `t=208.30` the
same map-verified site appeared as yellow with the stop line already
`-3.27 m` from the front bumper. The observation was latched, but the line
was not bound (the anchor was clamped at 0 and the line did not pass the 0.5 m
consistency check), so the hold reason was
`verified_identity_without_map_stop_line`. The car stopped 1.58 m past the
anchor and waited until the traverse timeout. This is the concrete D6 deadlock
the review warned about; it is why `d8440e6` suppresses a *new* latch whose
verified line is already behind the bumper.

### D6 final (`d8440e6`) - parked

| item | value |
| --- | --- |
| scenario | `original_exit_d06_p1` (D6, `EXIT_G_H_2_A_B`) |
| result | PARKED / PARK_COMPLETE, `t_last=245.60`, 24,560 records |
| red stops | 3, all map-verified, front bumper 2.82-2.83 m before the line |
| releases | all `map_verified_same_signal_green` (66.5 s, 101.5 s, 140.5 s) |
| passed-line observation | `t=208.30`, signal 1003 yellow, map line -3.27 m, `map_stop_line_already_passed`, no new latch |
| false release before line | 0 |
| geometric releases | 0 (all normal approaches ended on green) |
| final | no `traverse_timeout`, no crash, `source_unchanged=true` |

Representative stop: `t=62.08`, signal 1016, rear axle at `(-1.924, -38.948)`,
heading `1.5706`, map line `(0.0, -32.42)`, map gap `2.82-2.83 m`; green
release at `t=66.50` with `cached_remaining=2.82 m`.

### D8 final (`d8440e6`) - parked

| item | value |
| --- | --- |
| scenario | `original_exit_d08_p1` (D8, `EXIT_G_H_3_A_B`) |
| result | PARKED / PARK_COMPLETE, `t_last=287.97`, 28,797 records |
| red stops | 5, all map-verified, front bumper 1.69-2.83 m before the line |
| releases | all `map_verified_same_signal_green` |
| passed-line observations | `t=208.30-208.90`, signal 1003 yellow, map line -0.80 to -3.63 m, all `map_stop_line_already_passed` |
| false release before line | 0 |
| geometric releases | 0 |
| final | no `traverse_timeout`, no crash, `source_unchanged=true` |

Representative stop: `t=240.34`, signal 1004, rear axle at
`(-155.063, -37.918)`, heading `1.5942`, map line `(-150.0, -32.42)`,
map gap `1.69-1.70 m`; green release at `t=248.50`.

### Normal red stop / wait / green (`33dd404`)

`webots-light-straight-r2` is the item-5 `light_straight` scene
(`group2_junction_f0.wbt`, `junction_test`, `j-straight`, real
`item5_traffic_straight_red.json` schedule).

| item | value |
| --- | --- |
| red stop | `t=26.11-34.50`, signal 1012, map line `(0.0, -182.42)`, front bumper 2.81-2.82 m before the line |
| release | `t=34.50`, `map_verified_same_signal_green`, `cached_remaining=2.81 m` |
| false release before line | 0 |
| result | route-end rest held at `t=64.29`, `source_unchanged=true`, no crash |

The red was held for the full red phase at a positive map gap and only the
real green released it. This is the requested normal stop/wait/recover check.

The map-line geometric release path was not exercised by these three Webots
routes (all approaches ended on green). It is covered by the unit contract
tests, including the just-past / clearly-past cases, and remains the only
geometric release available to a latched red.

## 4. The six item-5 worlds

Problem: the derivation inserted scene blocks with bare LF into a CRLF base.
The checked-in files were mixed (6 or 19 bare LF lines), the Git blobs were LF,
and the meta digests described bytes no checkout could reproduce.

Chosen contract:

* `derive_integration_world.py` writes every inserted line with the base
  file's terminator; the controller-argument replacement keeps the base
  terminator.
* The six derived worlds are all-CRLF and are pinned in `.gitattributes`.
* Each meta records the new byte digest, the LF-normalised text digest, the
  previous mixed-byte digest, the exact previous bare-LF line numbers and the
  migration note.
* The six Git blobs are unchanged: the scene text is identical and only the
  checkout representation changed.
* The historical `item5_worlds_manifest.json` is preserved unchanged. It
  records the mixed bytes the accepted runs actually used. The current
  contract is in `item5_worlds_manifest_v2.json`.

The old/new digests and line lists are in `world-hashes.md` and
`world-hashes.json`. For every world, converting exactly the listed lines
back to LF reproduces the previous digest, and LF-normalising current and
previous bytes gives identical text. The parent-child difference is only the
declared obstacle/Supervisor block (and, for the junction worlds, the declared
mode argument); the bases are unchanged.

## 5. Unified world-meta integrity check

`examples/webots_demo/tools/check_world_metas.py` enumerates every
`examples/webots_demo/worlds/*.meta.json` record. It classifies the declared
schemas, checks the derived file and its parent, the byte/text/previous
digests, the CRLF contract and, for `integration_world/v1`, re-runs the
generator. It fails on an unknown schema, a missing file, a missing required
field or any mismatch. The one legacy schema that stores only 16-hex prefixes
is reported explicitly as `prefix_digest_record`; it is not silently skipped.

Results:

* pre-fix clean checkout `32aca75`: 12 records, 6 passed, 6 failed - all six
  item-5 worlds failed with `derived_world_sha256 mismatch`
  (`world-meta-check-prefix.log`);
* post-fix clean checkout `33dd404`: 12/12 PASS
  (`world-meta-check-postfix.log`);
* the per-record classification is in `world-meta-checklist.md`.

## 6. Local CI-equivalent checks

Job A (Python 3.11.18, CPU torch 2.15.0, clean shared clone of `33dd404`):

| step | result |
| --- | --- |
| `python -m ruff check .` | PASS, no findings |
| `python -m pytest` | PASS, 3290 passed, 0 failed, 0 skipped |

Job B (Python 3.12.16, `_ci-docs-20261106`):

| step | result |
| --- | --- |
| `pip check` | PASS |
| `examples/docs/planning_control.py` | PASS |
| `scripts/generate_api_docs.py` | PASS |
| `mkdocs build --strict` | PASS |
| `scripts/check_docs_html.py` | PASS, 0 failed checks |
| `scripts/package_docs_artifact.py` | PASS, 44 HTML pages |

`git diff --check` was run on the candidate. These are Windows local
equivalents, not the GitHub Ubuntu jobs. The remote Ubuntu CI was not run in
this round; no remote pass is claimed.

## 7. History and unverified items

* The 22 formal runs at `f30067e` and all earlier acceptance/run records,
  manifests, criteria and summaries are unchanged. Their world digest
  `05b3f60b...` is text-identical to the current `df93987e...`; the
  difference is only the one argument-line CRLF. The item-5 runs used the old
  mixed bytes; `item5_worlds_manifest.json` keeps those digests.
* The AI Journal remains the empty commit `32aca75`; no tracked JSON file was
  restored.
* Not verified: a separate legacy default-city `navigation_guidance` Webots
  drive; a Webots run that exercises the map-line geometric release rather
  than a green release; and the GitHub Ubuntu CI itself. The first is covered
  by the real-matcher/default-planner test, the second by the unit contract
  tests.

## 8. Final git state

The branch is `feat/issue49-vision-road-foundation`. The code/world/test
commits are `c6bb04d`, `bd1e97f`, `d8440e6` and `33dd404`; the evidence
commit is the branch head after this file. The branch is pushed to
`origin/feat/issue49-vision-road-foundation` (personal fork) by a normal
fast-forward, with no force-push, reset or history rewrite. Upstream is not
pushed, PR #51 is not merged and Issue #49 is not closed.
