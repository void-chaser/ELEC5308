# Issue #49: final local review (audit correction, Robot Window, local CI)

Status: local close-out review. The work was committed locally and **not pushed**;
no remote PR or issue was touched.

| item | value |
| --- | --- |
| branch | feat/issue49-vision-road-foundation |
| HEAD at the start of the review | 18851c3455b61be23ba77c866c639bb79fd93d48 |
| local commits after the review | 3394c28, 9ef675d, a80e38b, plus the follow-up documentation commits (see git log) |
| previous formal driving candidate | f30067e |
| workspace | clean of tracked changes after the commits; user scratch content untouched |
| PR / Issue | not updated, not merged, not closed |
| AI Journal | Empty commit titled `AI Journal: Issue #49 Road Perception and Navigation`; JSON id `d5937c35-ad05-4d45-bbcc-d1de5f5fc0cc` |

The first sections describe the review as it was carried out at 18851c3; the
world-hash section and the CI results were added when the contract was fixed and
the jobs were re-run on successive candidates. The latest independently archived
Job A verification binds the code candidate ae56b0f; see
[the final verification record](verification-ae56b0f/verification.json) and
[its snapshot manifest](verification-ae56b0f/snapshot_manifest.json).
The older logs and snapshot manifest remain unchanged historical evidence.

## 1. What changed, and whether it affects driving

Changes delivered across the local review and hash-fix commits:

* examples/webots_demo/tools/audit_junction_connections.py - the audit
  vocabulary and classification (section 2). It is an offline reporting tool: it
  is not imported by the controller, the router or the planner.
* examples/webots_demo/tests/test_junction_connection_audit.py - new tests for
  the classification.
* docs/issue49-route-graph-design.md - corrected wording for the audit and the
  cost estimate.
* examples/webots_demo/tools/derive_integration_world.py - keeps the base file's
  line ending on the rewritten controller-argument line.
* examples/webots_demo/worlds/group2_vision_navigation.wbt and its meta - the
  world is regenerated (05b3f60b to df93987e) and the meta gains the normalised
  text digest and the previous digest.
* The two child worlds and their metas - the scene edits were written with bare
  LF terminators, so the recorded digests could not be reproduced from a
  checkout. They are now all-CRLF (city_start 3d87bf4a to ebcca523,
  parking_blocked 98702e10 to 9d471c67), pinned, and checked against their
  parent.
* .gitattributes - pins the base, the vision world and both child worlds to CRLF.
* examples/webots_demo/tests/test_vision_navigation_wiring.py and
  test_check_lane_change_map.py - generator, reproduction, migration and pin
  tests.
* AI Journal for this work - written from the supplied session archives and
  ChatGPT review export. At the user's request the JSON was moved from
  docs/ai-journal/2026-11-06-issue49-route-graph-and-local-ci.json into the
  message body of an empty `AI Journal:` commit. Earlier snapshot manifests
  retain the historical file path and digest; they are not rewritten.
* docs/issue49-evidence/20261106-final-local-review/ - this report and its
  artefacts.

Not changed: the navigation graph (same sha256), the route policy, the cost
model, the controller, the world scene text, the criteria and the coverage matrix.
**Driving behaviour is unchanged**, and the 22 formal runs at f30067e remain
valid.

## 2. How the audit inconsistency was removed

v1 measured a minimum centreline distance after trimming 8 m from the connector
ends, and treated it as a conflict for absent candidates only. The same function
applied to the graph's own connectors returns 0.351 m for
G_C4:C00128 / G_C4:C00129 - two connectors that merge into the same exit lane and
are kept. The same number was quoted as the C2 conflict basis.

v2:

* present connectors and absent candidates go through one relation() function;
* the vocabulary is explicit: merge (shared exit), mutually_exclusive (shared
  entry), controlled_crossing (different approaches cross inside the signalised
  junction), conflict (same approach: the path crosses an adjacent lane's
  centreline before the mouth, or crosses the other path away from the
  endpoints), none;
* min_clearance_m became min_centerline_distance_m and is documented as an
  indicator, not a body clearance. No candidate is classified by distance alone;
* a lane change inside the junction is evidenced by crossing an adjacent lane's
  centreline; the lane-index delta is a label only.

Present connectors: 372 merge pairs, 2254 controlled crossings, 480 mutually
exclusive pairs, 2570 none, **0 conflict pairs**. No existing connector crosses an
adjacent lane's centreline.

Absent candidates (232): 0 geometry failures, 91 potential conflicts, 141
excluded only by a project rule, 0 undetermined by geometry, 0 without objection.
The C2 candidate is one of the 91: 7.0 m measured lateral offset, crossing
G_V_C_1_2:F1 23.26 m before the exit, with exactly one conflicting through
movement (G_C2:C00078).

## 3. Corrected conclusions and what remains unproven

Retained facts: the graph was not modified; D10 is 23.2 m shorter; the other ten
routes are unchanged; the 22 runs are still valid.

Corrected:

* "all 232 candidates are rejected" mixed four different reasons. The audit now
  separates geometry failure, potential conflict, project-rule exclusion and
  undetermined;
* "there is no missing legal connection" is **withdrawn**. 141 candidates are
  excluded only by the project lane rule; whether any of them is legal and
  executable on a real road is undetermined, and the report says so;
* the C2 rejection no longer rests on a distance number that the graph itself
  violates on an existing pair. It rests on the measured adjacent-lane crossing;
* the timing comparison now uses explicit definitions. The route estimate is
  5.6-9.8% below the measured moving time (median -7.7% phase A, -6.8% phase B),
  not "within about 15%" of the mission clock. The estimate includes the authored
  parking-lane traversal at 1.6 m/s and excludes the pre-GO wait, signal waits and
  the parking phase.

See CORRECTION_route_audit.md, connection_audit_v2.md and time_analysis.md.

## 4. Robot Window sessions

Two independent sessions with the normal entry, the real Robot Window and the
real request handler. No request file, no ALLOW_PLAN_ONLY, no fault injection,
no disabled obstacle/light channels. The controls were operated through Windows
UI Automation on the real window (the same controls a mouse click reaches),
because raw synthetic clicks were unreliable under display scaling; the page,
the WebSocket link and the controller handler are the real ones. The launcher keeps the normal environment
and adds only Webots' own --mode=realtime (without it the GUI opens paused at
t=0 and the controller never starts).

### Session A - ui-d10-01 (D10, the changed route)

| step | observed |
| --- | --- |
| start | fixed S, map shows the 11 exits |
| selection | D10 EXIT_G_H_4_A_B in the window's destination menu |
| GO | accepted (ui-1), state DRIVING, route drawn |
| route | C2 right, D2 left, D3 left, C3 straight, B3 right, B4 left |
| end | PARKED / PARK_COMPLETE at (-236.526, 134.248) in PARK_G_H_4_A_B_R_04 |

Screenshots: 01-main-11-map.png, 02-d10-selected.png, 03-d10-go-route.png,
04-d10-parked.png. Frames: 46,429, t_last 464.29 s.

### Session B - ui-stop-01 (STOP during the drive, then a late GO)

| request | time | result |
| --- | --- | --- |
| ui-1 navigate | 32.8 s | accepted |
| ui-2 stop | 73.04 s | accepted, reason operator_stop, STOPPED |
| ui-3 navigate | 81.37 s | **refused**, reason restart_requires_reset |

After the STOP the car stayed at 0 m/s (max speed over the last 100 frames 0.0)
and the repeated GO did not restart it. Screenshots: 01-d10-go-accepted.png,
02-stop-during-drive.png, 03-late-go-refused.png.

## 5. Local CI per .github/workflows/ci.yml

The latest Job A input and hashes are recorded in
[verification-ae56b0f/snapshot_manifest.json](verification-ae56b0f/snapshot_manifest.json).
Its full output is in [job_a.log](verification-ae56b0f/job_a.log).
It reports **3216 passed, 38 skipped, 0 failed**, with Ruff reporting no findings.
The tables immediately below retain the preceding parent-only verification
(3210 tests); they do not claim to verify the later child-world changes.
The raw workspace run is recorded separately.

### Previous Job A - parent-only repair (Python 3.11, CPU PyTorch)

| step | command | result |
| --- | --- | --- |
| python | 3.11.18 | PASS |
| torch CPU | torch 2.15.0+cpu, torch.version.cuda is None | PASS |
| dependencies | torch, torchvision, pytest, ruff, ultralytics, deep-sort-realtime, opencv, highway-env ([dev,ml,highway] set) | PASS |
| Ruff | python -m ruff check . (ruff 0.17.4) | **PASS** (0 findings) |
| pytest | python -m pytest | **PASS** 3210 passed, 38 skipped, 0 failed |

The world-hash failure from the previous review is fixed (see WORLD_HASH_FIX.md):
the derivation tool no longer drops the carriage return on the controller-
argument line, the world was regenerated (05b3f60b to df93987e), the base and the
derived worlds are pinned to CRLF in .gitattributes, and the meta records both
the byte digest and a normalised-text digest. On this clean snapshot the derived
world equals the generator output and the previous digest is reconstructed
exactly by dropping one carriage return. The four new tests are collected and
pass (3210 total, up from 3206).

### Previous Job B - Documentation (HTML, Python 3.12)

| step | result |
| --- | --- |
| requirements-docs.txt install | PASS |
| pip install --no-deps -e . | PASS |
| pip check | PASS |
| python examples/docs/planning_control.py | PASS |
| python scripts/generate_api_docs.py | PASS |
| python -m mkdocs build --strict | PASS |
| python scripts/check_docs_html.py | PASS (0 failed checks) |
| python scripts/package_docs_artifact.py | PASS (44 HTML pages) |

The generated site is at docs/_build/html (75 files, 44 HTML pages) inside the
snapshot; it was not uploaded anywhere. The latest documentation build, HTML
check and packaging output are separately archived in
[verification-ae56b0f/docs_checks.log](verification-ae56b0f/docs_checks.log).
That recheck uses the existing isolated documentation environment and does not
claim a fresh dependency installation.

### Environment difference

Both jobs run on ubuntu-latest in CI; this review ran on Windows 11
(10.0.26300). Python 3.11.18 and 3.12.16 match the requested minor versions and
the PyTorch build is CPU-only, but the OS difference is not reproduced: no WSL or
container is installed on this machine. Any OS-specific behaviour is therefore
**unverified**, not PASS.

### Raw workspace run (for the record)

python -m ruff check . in the actual working tree fails with 767 findings, all in
untracked user content (runs/ 690, .review40 7, .review41 30, .tmp_*.py 40).
Those files were left untouched and the ignore list was not widened; the snapshot
isolates the deliverable input. The raw log is ci_ruff_as_is.log.

## 6. Environment

| item | value |
| --- | --- |
| OS | Microsoft Windows 11 Pro 10.0.26300 |
| job A Python | 3.11.18 (conda-forge, MSC v.1944 64-bit) |
| job A torch | 2.15.0+cpu, CUDA None |
| job A ruff / pytest | 0.17.4 / 9.2.0 |
| job A extras | ultralytics 8.4.203, deep-sort-realtime 1.3.2, opencv-python 5.0.0.93, highway-env 1.12.1 |
| job B Python | 3.12.16 (conda-forge) |
| job B docs | mkdocs 1.6.1, mkdocstrings 1.0.7, mkdocstrings-python 2.0.9, pymdown-extensions 12.3 |
| Webots used for UI | R2025a at D:\Apps\Webots |

The CI environments were created as isolated conda prefixes
(_ci-py311-20261106, _ci-docs-20261106) outside the repository. The GPU
environment used by Webots (miniforge3\envs\elec5308) was not modified.

## 7. Test counts, exit codes, logs

| run | count | exit |
| --- | --- | --- |
| latest job A ruff check . (ae56b0f inputs) | 0 findings | 0 |
| latest job A pytest (ae56b0f inputs) | 3216 passed, 38 skipped, 0 failed | 0 |
| previous job A pytest (parent-only repair) | 3210 passed, 38 skipped, 0 failed | 0 |
| previous job B all steps | 8/8 steps | 0 |
| audit unit tests (workspace) | 8 passed | 0 |

The preceding logs are stored as UTF-8 text:
ci_job_a.log, ci_job_b.log, ci_ruff_as_is.log. Latest verification artifacts are
stored separately under verification-ae56b0f/; earlier logs are not overwritten.

## 8. Snapshot vs workspace

The earlier CI input was D:\Projects\ELEC5308_Assignment2\_ci-snapshot-20261106, built
from HEAD 18851c3 by shallow clone plus the working-tree overlay:
docs/issue49-route-graph-design.md,
examples/webots_demo/tools/audit_junction_connections.py, and the new
test_junction_connection_audit.py plus the three evidence scripts. The overlay
file list and hashes are archived as ci_snapshot_manifest.json.

That manifest describes the earlier overlay, not ae56b0f. Six entries differ
from the later candidate; their old hashes are intentionally preserved. The
latest manifest records ae56b0f's full Git tree, all executable/configuration
inputs checked against their committed blobs, world byte hashes, the existing
snapshot's actual input hashes and the documentation-only overlay. Snapshot
input verification is performed before and after the latest checks.

The workspace is **not** claimed clean: source_clean is not asserted anywhere in
this round's records, and the UI manifests record the workspace as dirty.

## 9. Remaining issues and close-out status

* The world-hash contract is fixed for the parent and both child worlds; both
  local jobs pass on the final snapshot. Historical run records keep their old
  world digests because they describe what was actually run; they are not
  rewritten.
* The audit's real-world legality question stays undetermined.
* No connector was added or removed; no route changed.
* Local close-out: audit corrected, UI sessions completed, world hash contract
  fixed, both CI jobs green on the final snapshot, AI Journal written from the
  supplied transcripts.

## 10. Final git state

* Local commits on top of 18851c3, starting at 3394c28; the branch is ahead of
  origin by those commits and nothing was pushed.
* AI disclosure: the earlier commits of this review (3394c28 through c9aeff8)
  omitted the required AI-assistance statement. This omission is recorded, not
  excused as a later requirement; history is not amended or rewritten. The
  child-world commit ae56b0f explicitly declares AI assistance.
* Historical tracked modifications before the local commits:
  docs/issue49-route-graph-design.md,
  examples/webots_demo/tools/audit_junction_connections.py,
  examples/webots_demo/tools/derive_integration_world.py,
  examples/webots_demo/tests/test_vision_navigation_wiring.py,
  examples/webots_demo/tests/test_check_lane_change_map.py, .gitattributes,
  examples/webots_demo/worlds/group2_vision_navigation.wbt and three meta files.
* Historical new files, subsequently committed, under
  docs/issue49-evidence/20261106-final-local-review/:
  this README, CORRECTION_route_audit.md, connection_audit_v2.json/md,
  time_analysis.json/md, ui_manifest.json, the two UI session directories, the
  build scripts, and the CI logs.
