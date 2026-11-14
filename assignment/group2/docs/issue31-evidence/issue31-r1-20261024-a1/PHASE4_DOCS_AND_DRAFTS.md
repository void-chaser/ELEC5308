# Issue #31 — Phase 4: documentation and follow-up drafts

Documentation only. No behaviour changed in this phase.

## 1. Files written

| file | contents |
|---|---|
| `docs/known-limitations/range-and-camera-channels.md` | the standing limitations of the camera channel (item 3), the range channel (item 4) and the stop line / stop sign semantics (item 5), each number with the evidence file and section that produced it |
| `NEW_ISSUE_envelope_on_path_only.md` | (A): apply the envelope only to obstacles that are actually on the path. Depends on the `overlap_reason` / `fail_closed_overlap_count` fields phase 2 added |
| `NEW_ISSUE_straight_high_speed_approach.md` | (B): a straight 8 m/s approach scenario, with the 30.5 degree map kink that blocks the current ones |
| `NEW_ISSUE_stop_line_semantics.md` | item 5: the two distance conventions, with option A / option B and their consequences |
| `ISSUE31_COMMENT.md` | the per-item status comment: already resolved / fixed by this PR / recorded only / moved to a new issue |
| `PR_BODY.md` | the pull request description (`Refs #31`, not `Closes`) |

None of the three new-issue drafts was opened. They are text files for the
maintainer to publish.

## 2. Every number in the limitations page, and where it comes from

| claim | evidence |
|---|---|
| ~1.13 m lateral compression for a 4.5 m car seen along its side | `docs/issue29-evidence/issue29-rootcause-20261022-a1/ROOT_CAUSE.md` section 0 (line 32), section 3 (line 136) |
| range bias +1.73 to +2.98 m, median +1.94 m, 120 cycles t = 2.05-3.30 s | `docs/issue29-evidence/issue29-round3-20261023-c1/ROUND3_ANALYSIS.md` section 1.2 (lines 53-65) |
| `distance_m` saturates at 7.373 m; the visible floor is 5.59 m | `ROOT_CAUSE.md` section 5 (lines 168, 202-204); `docs/issue29-evidence/issue29-round2-20261022-b1/ROUND2_ANALYSIS.md` section 1 (lines 91-93) |
| YOLO loss from t = 3.35 s, last detection t = 3.64 s at a 0.993 m gap | `ROUND3_ANALYSIS.md` section 1.2 (lines 67-78) |
| lidar single layer at 0.7888 m; cabin box 0.11 m shorter / 0.15 m narrower; MKZ / Range Rover tops 9 mm / 6 mm above the plane | `ROUND3_ANALYSIS.md` section 5.4 item 1; `docs/issue29-evidence/issue29-round3-20261023-c1/FOLLOWUP_ISSUE.md` section 4 |
| 8 in-corridor unattributable cycles at t = 3.80-3.90 s (braking pitch) | `ROUND3_ANALYSIS.md` section 5.4 item 2; `FOLLOWUP_ISSUE.md` section 4 |
| extrinsics oracle median nearest-point error 0.043 m, no pitch compensation | `FOLLOWUP_ISSUE.md` section 4; `ROUND3_ANALYSIS.md` section 2.4 |
| stop line / stop sign still distance-to-line, mixed with a bumper-clearance stop band | `ROUND3_ANALYSIS.md` section 5.4 item 5; `FOLLOWUP_ISSUE.md` section 5; `basic_planner.py::_speed_from_traffic_conditions` |
| 30.5 degree kink over 3.5 m lateral in 5.94 m, `G_V_B_2_3:F0:00016 -> F1:00018` | `docs/issue29-evidence/issue29-round4-20261023-d1/ROUND4_ANALYSIS.md` section 2 (line 54) |
| 8 m/s case peaks at 5.75-5.78 m/s at a ~12 m gap, 1.79 m/s at 6 m, 1.0-1.1 m/s before stopping; 1915/3000 cycles at `curvature_mps = 1.0` | `ROUND4_ANALYSIS.md` section 5.2, section 6 |

## 3. `mkdocs.yml` was deliberately not changed

`mkdocs.yml` sets `docs_dir: docs/guide`, `strict: true`, and its nav lists only
`docs/guide` content (a pure API / usage site). `docs/known-limitations/` is
therefore outside the published site, exactly like `docs/issue29-evidence/`.
Adding the page to `nav` without moving it under `docs/guide` would fail the
strict build, and moving it would contradict the path the task specified.

The build was still run to prove this branch does not break it:

```
$ .venv-docs/Scripts/python.exe -m mkdocs build --strict
INFO    -  Cleaning site directory
INFO    -  Building documentation to directory: ...\docs\_build\html
INFO    -  Documentation built in 1.09 seconds
MKDOCS_EXIT=0
```

If the maintainer wants the limitations page published, the change is either
`docs_dir: docs` (plus nav entries for everything else) or moving this page into
`docs/guide/`; both are outside the scope of this issue.
